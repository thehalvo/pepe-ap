#include "rtos_integration_specification.h"
#include "autopilot_rtos_scheduler.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <memory>
#include <vector>
#include <unordered_map>
#include <string>
#include <functional>
#include <stdexcept>

namespace ap {

// Forward declaration
AutopilotRTOSScheduler& getAutopilotRTOSScheduler();
RTOSFactoryInterface& getRTOSFactory();

/**
 * @brief RTOS Integration Manager
 * 
 * This class manages the integration of the RTOS with the autopilot system.
 */
class RTOSIntegrationManager {
public:
    /**
     * @brief Get the RTOSIntegrationManager instance
     * 
     * @return RTOSIntegrationManager& The RTOSIntegrationManager instance
     */
    static RTOSIntegrationManager& getInstance() {
        static RTOSIntegrationManager instance;
        return instance;
    }

    /**
     * @brief Initialize the RTOS integration
     * 
     * @param config RTOS configuration
     * @return bool True if RTOS integration was initialized successfully
     */
    bool initialize(const AutopilotRTOSConfig& config) {
        AP_LOG_INFO(Subsystem::RTOS, "Initializing RTOS integration");
        
        // Create the RTOS instance
        RTOSFactoryInterface& factory = getRTOSFactory();
        rtos_ = factory.createRTOS(config);
        
        if (!rtos_) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to create RTOS instance");
            return false;
        }
        
        // Initialize the RTOS
        if (!rtos_->initialize()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize RTOS");
            return false;
        }
        
        // Initialize the scheduler
        AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
        if (!scheduler.initialize(rtos_)) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize scheduler");
            return false;
        }
        
        // Configure tasks
        if (!scheduler.configureTasks()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to configure tasks");
            return false;
        }
        
        // Initialize inter-task communication
        if (!initializeInterTaskCommunication()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize inter-task communication");
            return false;
        }
        
        // Initialize time partitioning
        if (!initializeTimePartitioning()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize time partitioning");
            return false;
        }
        
        // Initialize performance monitoring
        if (!initializePerformanceMonitoring()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to initialize performance monitoring");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "RTOS integration initialized successfully");
        
        return true;
    }

    /**
     * @brief Start the RTOS
     * 
     * @return bool True if RTOS was started successfully
     */
    bool start() {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot start RTOS - not initialized");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Starting RTOS");
        
        // Create tasks in the RTOS
        AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
        if (!scheduler.createRTOSTasks()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to create RTOS tasks");
            return false;
        }
        
        // Start the RTOS scheduler
        if (!rtos_->startScheduler()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to start RTOS scheduler");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "RTOS started successfully");
        
        return true;
    }

    /**
     * @brief Stop the RTOS
     * 
     * @return bool True if RTOS was stopped successfully
     */
    bool stop() {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot stop RTOS - not initialized");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Stopping RTOS");
        
        // Stop the RTOS scheduler
        if (!rtos_->stopScheduler()) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Failed to stop RTOS scheduler");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "RTOS stopped successfully");
        
        return true;
    }

    /**
     * @brief Get the RTOS system interface
     * 
     * @return RTOSSystemInterface* RTOS system interface
     */
    RTOSSystemInterface* getRTOSInterface() const {
        return rtos_;
    }
    
    /**
     * @brief Get the default RTOS configuration for the autopilot system
     * 
     * @return AutopilotRTOSConfig Default RTOS configuration
     */
    static AutopilotRTOSConfig getDefaultConfig() {
        AutopilotRTOSConfig config;
        
        // Set default configuration values
        config.cpu_clock_hz = 200000000;  // 200 MHz
        config.tick_rate_hz = 1000;       // 1000 Hz (1 ms resolution)
        config.total_heap_size = 1048576; // 1 MB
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
    
    /**
     * @brief Get RTOS status information
     * 
     * @return std::string RTOS status information
     */
    std::string getStatusInfo() const {
        if (!rtos_) {
            return "RTOS not initialized";
        }
        
        std::string info;
        info += "RTOS: " + rtos_->getRTOSName() + " " + rtos_->getRTOSVersion() + "\n";
        
        // Get memory information
        RTOSMemoryInterface* memory_interface = rtos_->getMemoryInterface();
        if (memory_interface) {
            uint32_t total_heap = memory_interface->getHeapSize();
            uint32_t free_heap = memory_interface->getFreeHeapSize();
            uint32_t min_free_heap = memory_interface->getMinimumFreeHeapSize();
            
            info += "Memory: " + std::to_string(free_heap) + " / " + std::to_string(total_heap) + 
                    " bytes free (" + std::to_string(free_heap * 100 / total_heap) + "%), " +
                    "Min free: " + std::to_string(min_free_heap) + " bytes\n";
        }
        
        // Get task information
        RTOSTaskInterface* task_interface = rtos_->getTaskInterface();
        if (task_interface) {
            // In a real implementation, we would enumerate tasks and get their statistics
            info += "Task statistics not available in this version\n";
        }
        
        return info;
    }

private:
    /**
     * @brief Private constructor for singleton pattern
     */
    RTOSIntegrationManager() : rtos_(nullptr) {
        AP_LOG_INFO(Subsystem::RTOS, "RTOS Integration Manager created");
    }

    /**
     * @brief Initialize inter-task communication
     * 
     * @return bool True if inter-task communication was initialized successfully
     */
    bool initializeInterTaskCommunication() {
        AP_LOG_INFO(Subsystem::RTOS, "Initializing inter-task communication");
        
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot initialize inter-task communication - RTOS not initialized");
            return false;
        }
        
        // Create queues for inter-task communication
        RTOSQueueInterface* queue_interface = rtos_->getQueueInterface();
        if (!queue_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Queue interface not available");
            return false;
        }
        
        // Create queue for sensor data
        if (!queue_interface->createQueue("sensor_data_queue", sizeof(SensorData), 10)) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create sensor data queue");
            return false;
        }
        
        // Create queue for control commands
        if (!queue_interface->createQueue("control_command_queue", sizeof(ControlCommands), 10)) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create control command queue");
            return false;
        }
        
        // Create queue for mode changes
        if (!queue_interface->createQueue("mode_change_queue", sizeof(AutopilotMode), 5)) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create mode change queue");
            return false;
        }
        
        // Create semaphores for synchronization
        RTOSSemaphoreInterface* semaphore_interface = rtos_->getSemaphoreInterface();
        if (!semaphore_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Semaphore interface not available");
            return false;
        }
        
        // Create semaphore for sensor update synchronization
        if (!semaphore_interface->createBinarySemaphore("sensor_update_semaphore", 0)) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create sensor update semaphore");
            return false;
        }
        
        // Create semaphore for control law execution synchronization
        if (!semaphore_interface->createBinarySemaphore("control_law_semaphore", 0)) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create control law semaphore");
            return false;
        }
        
        // Create mutexes for shared resource protection
        RTOSMutexInterface* mutex_interface = rtos_->getMutexInterface();
        if (!mutex_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
            return false;
        }
        
        // Create mutex for sensor data protection
        if (!mutex_interface->createMutex("sensor_data_mutex")) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create sensor data mutex");
            return false;
        }
        
        // Create mutex for control command protection
        if (!mutex_interface->createMutex("control_command_mutex")) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create control command mutex");
            return false;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Inter-task communication initialized successfully");
        
        return true;
    }

    /**
     * @brief Initialize time partitioning
     * 
     * @return bool True if time partitioning was initialized successfully
     */
    bool initializeTimePartitioning() {
        AP_LOG_INFO(Subsystem::RTOS, "Initializing time partitioning");
        
        // For now, we'll assume the RTOS handles time partitioning internally
        // based on task priorities and periods
        
        AP_LOG_INFO(Subsystem::RTOS, "Time partitioning initialized successfully");
        
        return true;
    }

    /**
     * @brief Initialize performance monitoring
     * 
     * @return bool True if performance monitoring was initialized successfully
     */
    bool initializePerformanceMonitoring() {
        AP_LOG_INFO(Subsystem::RTOS, "Initializing performance monitoring");
        
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot initialize performance monitoring - RTOS not initialized");
            return false;
        }
        
        // In a real implementation, we would configure performance counters,
        // set up deadline miss detection, etc.
        
        AP_LOG_INFO(Subsystem::RTOS, "Performance monitoring initialized successfully");
        
        return true;
    }

    RTOSSystemInterface* rtos_;  // RTOS system interface
};

/**
 * @brief Get the RTOSIntegrationManager instance
 * 
 * @return RTOSIntegrationManager& The RTOSIntegrationManager instance
 */
RTOSIntegrationManager& getRTOSIntegrationManager() {
    return RTOSIntegrationManager::getInstance();
}

} // namespace ap