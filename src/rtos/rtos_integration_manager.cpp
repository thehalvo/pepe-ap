#include "rtos_integration.h"
#include "autopilot_rtos_scheduler.h"
#include "ap_types.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <memory>

namespace ap {

RTOSIntegrationManager& RTOSIntegrationManager::getInstance() {
    static RTOSIntegrationManager instance;
    return instance;
}

RTOSIntegrationManager::~RTOSIntegrationManager() = default;

RTOSIntegrationManager& getRTOSIntegrationManager() {
    return RTOSIntegrationManager::getInstance();
}

AutopilotRTOSConfig RTOSIntegrationManager::getDefaultConfig() {
    AutopilotRTOSConfig config{};
    config.cpu_clock_hz = 200000000;
    config.tick_rate_hz = 1000;
    config.total_heap_size = 1048576;
    config.stack_overflow_protection = 128;
    config.idle_task_stack_size = 512;
    config.timer_task_stack_size = 1024;
    config.timer_queue_length = 10;
    config.system_stack_size = 2048;
    config.use_static_allocation = true;
    config.use_preemption = true;
    config.use_time_slicing = false;
    config.use_idle_hook = true;
    config.use_tick_hook = true;
    config.use_stats_formatting_functions = true;
    config.use_trace_facility = true;
    config.use_runtime_stats = true;
    return config;
}

bool RTOSIntegrationManager::initialize(const AutopilotRTOSConfig& config) {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (running_) {
        AP_LOG_ERROR(Subsystem::RTOS,
                     "Cannot initialize RTOS while its scheduler is running");
        return false;
    }
    if (initialized_) {
        return true;
    }
    if (config.tick_rate_hz == 0 || config.total_heap_size == 0) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS configuration has invalid timing or memory limits");
        return false;
    }

    RTOSFactoryInterface& factory = getRTOSFactory();
    std::unique_ptr<RTOSSystemInterface> candidate(factory.createRTOS(config));
    if (!candidate) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to create RTOS instance");
        return false;
    }
    if (!candidate->initialize()) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize RTOS instance");
        return false;
    }

    rtos_ = std::move(candidate);
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    if (!scheduler.initialize(rtos_.get()) || !scheduler.configureTasks() ||
        !initializeInterTaskCommunication() || !initializeTimePartitioning() ||
        !initializePerformanceMonitoring()) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "RTOS runtime initialization failed");
        rtos_.reset();
        initialized_ = false;
        scheduler.initialize(nullptr);
        return false;
    }

    initialized_ = true;
    AP_LOG_INFO(Subsystem::RTOS,
                "RTOS runtime initialized with deterministic task configuration");
    return true;
}

bool RTOSIntegrationManager::start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (!initialized_ || !rtos_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot start RTOS before initialization");
        return false;
    }
    if (running_) {
        return true;
    }

    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    if (!scheduler.createRTOSTasks()) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to create deterministic RTOS tasks");
        return false;
    }
    if (!rtos_->startScheduler()) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to start RTOS scheduler");
        scheduler.stopTasks();
        return false;
    }

    running_ = true;
    AP_LOG_INFO(Subsystem::RTOS, "RTOS scheduler started");
    return true;
}

bool RTOSIntegrationManager::stop() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (!initialized_ || !rtos_) {
        return true;
    }

    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.stopTasks();
    const bool stopped = !running_ || rtos_->stopScheduler();
    running_ = false;
    if (!stopped) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS scheduler did not stop cleanly");
        return false;
    }

    AP_LOG_INFO(Subsystem::RTOS, "RTOS scheduler stopped");
    return true;
}

bool RTOSIntegrationManager::isInitialized() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return initialized_;
}

bool RTOSIntegrationManager::isRunning() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return running_;
}

RTOSSystemInterface* RTOSIntegrationManager::getRTOSInterface() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return rtos_.get();
}

std::string RTOSIntegrationManager::getStatusInfo() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (!rtos_) {
        return "RTOS not initialized";
    }

    std::string info = "RTOS: " + rtos_->getRTOSName() + " " +
                       rtos_->getRTOSVersion() + "\n";
    RTOSMemoryInterface* memory_interface = rtos_->getMemoryInterface();
    if (memory_interface) {
        const uint32_t total_heap = memory_interface->getHeapSize();
        const uint32_t free_heap = memory_interface->getFreeHeapSize();
        const uint32_t min_free_heap = memory_interface->getMinimumFreeHeapSize();
        const uint32_t free_percent = total_heap == 0 ? 0 : free_heap * 100 / total_heap;
        info += "Memory: " + std::to_string(free_heap) + " / " +
                std::to_string(total_heap) + " bytes free (" +
                std::to_string(free_percent) + "%), Min free: " +
                std::to_string(min_free_heap) + " bytes\n";
    }
    info += running_ ? "Scheduler: running\n" : "Scheduler: stopped\n";
    return info;
}

bool RTOSIntegrationManager::initializeInterTaskCommunication() {
    if (!rtos_) {
        return false;
    }
    RTOSQueueInterface* queue_interface = rtos_->getQueueInterface();
    RTOSSemaphoreInterface* semaphore_interface = rtos_->getSemaphoreInterface();
    RTOSMutexInterface* mutex_interface = rtos_->getMutexInterface();
    if (!queue_interface || !semaphore_interface || !mutex_interface) {
        AP_LOG_ERROR(Subsystem::RTOS,
                     "RTOS communication interfaces are unavailable");
        return false;
    }

    return queue_interface->createQueue("sensor_data_queue", sizeof(SensorData), 10) &&
           queue_interface->createQueue("control_command_queue", sizeof(ControlCommands), 10) &&
           queue_interface->createQueue("mode_change_queue", sizeof(AutopilotMode), 5) &&
           semaphore_interface->createBinarySemaphore("sensor_update_semaphore", 0) &&
           semaphore_interface->createBinarySemaphore("control_law_semaphore", 0) &&
           mutex_interface->createMutex("sensor_data_mutex") &&
           mutex_interface->createMutex("control_command_mutex");
}

bool RTOSIntegrationManager::initializeTimePartitioning() {
    return rtos_ && rtos_->getTimeInterface() && rtos_->getTaskInterface();
}

bool RTOSIntegrationManager::initializePerformanceMonitoring() {
    return rtos_ && rtos_->getMemoryInterface() && rtos_->getTaskInterface();
}

} // namespace ap
