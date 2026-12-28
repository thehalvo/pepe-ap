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
    return initialize(config, getRTOSFactory());
}

bool RTOSIntegrationManager::initialize(const AutopilotRTOSConfig& config,
                                        RTOSFactoryInterface& factory) {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (state_ != State::STOPPED || in_scheduler_start_) {
        AP_LOG_ERROR(Subsystem::RTOS,
                     "Cannot initialize RTOS while its scheduler is running");
        return false;
    }
    if (rtos_) {
        return require_partitioning_ == config.require_partitioning;
    }
    if (config.tick_rate_hz == 0 || config.total_heap_size == 0) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS configuration has invalid timing or memory limits");
        return false;
    }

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
    if (!scheduler.initialize(rtos_.get(), config.require_partitioning) ||
        !scheduler.configureTasks() ||
        !initializeInterTaskCommunication() || !initializeTimePartitioning() ||
        !initializePerformanceMonitoring()) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "RTOS runtime initialization failed");
        rtos_.reset();
        scheduler.initialize(nullptr);
        return false;
    }

    require_partitioning_ = config.require_partitioning;
    AP_LOG_INFO(Subsystem::RTOS,
                "RTOS runtime initialized with deterministic task configuration");
    return true;
}

bool RTOSIntegrationManager::start() {
    std::unique_lock<std::mutex> lock(lifecycle_mutex_);
    if (!rtos_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot start RTOS before initialization");
        return false;
    }
    if (state_ == State::RUNNING) {
        return true;
    }
    if (state_ != State::STOPPED || in_scheduler_start_) {
        return false;
    }

    // Initialization never replaces a published instance. Keep scheduler calls
    // and task cleanup outside the mutex used by callbacks to obtain services.
    auto* const rtos = rtos_.get();
    auto& scheduler = getAutopilotRTOSScheduler();
    state_ = State::PREPARING;
    lock.unlock();
    bool created = false;
    try {
        created = scheduler.createRTOSTasks();
    } catch (const std::exception& error) {
        AP_LOG_ERROR(Subsystem::RTOS, std::string("RTOS task creation failed: ") + error.what());
    }

    if (created) {
        lock.lock();
        state_ = State::RUNNING;
        in_scheduler_start_ = true;
        lock.unlock();
        bool started = false;
        try {
            started = rtos->startScheduler();
        } catch (const std::exception& error) {
            AP_LOG_ERROR(Subsystem::RTOS, std::string("RTOS start failed: ") + error.what());
        }
        lock.lock();
        in_scheduler_start_ = false;
        // A concurrent stop owns cleanup, including when the kernel returns late.
        if (state_ != State::RUNNING || started) {
            return started;
        }
        state_ = State::PREPARING;
        lock.unlock();
    }

    scheduler.stopTasks();
    lock.lock();
    state_ = State::STOPPED;
    AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to start RTOS tasks and scheduler");
    return false;
}

bool RTOSIntegrationManager::stop() {
    std::unique_lock<std::mutex> lock(lifecycle_mutex_);
    if (state_ == State::STOPPED) {
        return true;
    }
    if (state_ == State::PREPARING || state_ == State::STOPPING) {
        return false;
    }
    auto* const rtos = rtos_.get();
    state_ = State::STOPPING;
    lock.unlock();

    bool stopped = false;
    try {
        getAutopilotRTOSScheduler().stopTasks();
        stopped = rtos->stopScheduler();
    } catch (const std::exception& error) {
        AP_LOG_ERROR(Subsystem::RTOS, std::string("RTOS stop failed: ") + error.what());
    }
    lock.lock();
    state_ = stopped ? State::STOPPED : State::STOP_FAILED;
    if (!stopped) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS scheduler did not stop cleanly");
    }
    return stopped;
}

bool RTOSIntegrationManager::isInitialized() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return rtos_ != nullptr;
}

bool RTOSIntegrationManager::isRunning() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return state_ == State::RUNNING || state_ == State::STOPPING || state_ == State::STOP_FAILED;
}

RTOSSystemInterface* RTOSIntegrationManager::getRTOSInterface() const {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return rtos_.get();
}

std::string RTOSIntegrationManager::getStatusInfo() const {
    std::unique_lock<std::mutex> lock(lifecycle_mutex_);
    auto* const rtos = rtos_.get();
    const State state = state_;
    lock.unlock();
    if (!rtos) {
        return "RTOS not initialized";
    }

    std::string info = "RTOS: " + rtos->getRTOSName() + " " +
                       rtos->getRTOSVersion() + "\n";
    RTOSMemoryInterface* memory_interface = rtos->getMemoryInterface();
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
    switch (state) {
        case State::STOPPED: info += "Scheduler: stopped\n"; break;
        case State::PREPARING: info += "Scheduler: preparing\n"; break;
        case State::RUNNING: info += "Scheduler: running\n"; break;
        case State::STOPPING: info += "Scheduler: stopping\n"; break;
        case State::STOP_FAILED: info += "Scheduler: stop failed\n"; break;
    }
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
