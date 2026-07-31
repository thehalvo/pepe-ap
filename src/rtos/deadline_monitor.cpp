#include "deterministic_scheduler.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <chrono>
#include <algorithm>
#include <memory>
#include <sstream>
#include <iomanip>

namespace ap {

/**
 * @brief Deadline Monitor
 * 
 * Monitors task deadlines and detects misses for real-time analysis
 */
class DeadlineMonitor {
public:
    struct DeadlineStatistics {
        uint64_t total_executions = 0;               // Total number of executions
        uint64_t deadline_misses = 0;                // Total number of deadline misses
        uint32_t consecutive_misses = 0;             // Current consecutive misses
        uint32_t max_consecutive_misses = 0;         // Maximum consecutive misses
        uint64_t max_overrun_ns = 0;                 // Maximum overrun in nanoseconds
        uint64_t cumulative_overrun_ns = 0;          // Cumulative overrun in nanoseconds
        uint64_t last_miss_timestamp = 0;            // Timestamp of last miss
        uint64_t total_executions_since_last_miss = 0; // Executions since last miss
        uint32_t miss_threshold = 3;                 // Threshold for consecutive misses
        std::vector<uint64_t> execution_times;       // History of execution times
    };

    /**
     * @brief Get singleton instance
     * @return DeadlineMonitor instance
     */
    static DeadlineMonitor& getInstance() {
        static DeadlineMonitor instance;
        return instance;
    }
    
    /**
     * @brief Initialize the deadline monitor
     * @param rtos_interface RTOS system interface
     * @return true if initialization succeeded
     */
    bool initialize(RTOSSystemInterface* rtos_interface) {
        if (!rtos_interface) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot initialize deadline monitor with null RTOS interface");
            return false;
        }
        
        rtos_ = rtos_interface;
        running_ = false;
        
        AP_LOG_INFO(Subsystem::RTOS, "Deadline Monitor initialized");
        return true;
    }
    
    /**
     * @brief Register a task for deadline monitoring
     * @param task_name Task name
     * @param deadline_ns Deadline in nanoseconds
     * @param dal Development assurance level
     * @return true if task was registered successfully
     */
    bool registerTask(const std::string& task_name, uint32_t deadline_ns, DesignAssuranceLevel dal) {
        if (task_deadlines_.find(task_name) != task_deadlines_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task already registered for deadline monitoring: " + task_name);
            return false;
        }
        
        task_deadlines_[task_name] = deadline_ns;
        task_dals_[task_name] = dal;
        
        // Initialize statistics
        DeadlineStatistics stats;
        stats.total_executions = 0;
        stats.deadline_misses = 0;
        stats.consecutive_misses = 0;
        stats.max_consecutive_misses = 0;
        stats.max_overrun_ns = 0;
        stats.cumulative_overrun_ns = 0;
        stats.last_miss_timestamp = 0;
        stats.total_executions_since_last_miss = 0;
        
        // Set miss threshold based on DAL
        switch (dal) {
            case DesignAssuranceLevel::DAL_A:
                stats.miss_threshold = 0; // No misses allowed for DAL A
                break;
            case DesignAssuranceLevel::DAL_B:
                stats.miss_threshold = 1; // Maximum 1 miss allowed for DAL B
                break;
            case DesignAssuranceLevel::DAL_C:
                stats.miss_threshold = 5; // Maximum 5 misses allowed for DAL C
                break;
            default:
                stats.miss_threshold = 10; // Default threshold
                break;
        }
        
        task_statistics_[task_name] = stats;
        
        AP_LOG_INFO(Subsystem::RTOS, "Task registered for deadline monitoring: " + task_name + 
                   ", Deadline: " + std::to_string(deadline_ns / 1000) + " us, " +
                   "DAL: " + std::to_string(static_cast<int>(dal)));
        
        return true;
    }
    
    /**
     * @brief Unregister a task from deadline monitoring
     * @param task_name Task name
     * @return true if task was unregistered successfully
     */
    bool unregisterTask(const std::string& task_name) {
        if (task_deadlines_.find(task_name) == task_deadlines_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task not registered for deadline monitoring: " + task_name);
            return false;
        }
        
        task_deadlines_.erase(task_name);
        task_dals_.erase(task_name);
        task_statistics_.erase(task_name);
        
        AP_LOG_INFO(Subsystem::RTOS, "Task unregistered from deadline monitoring: " + task_name);
        
        return true;
    }
    
    /**
     * @brief Start deadline monitoring
     * @return true if monitoring was started successfully
     */
    bool startMonitoring() {
        if (running_) {
            AP_LOG_WARNING(Subsystem::RTOS, "Deadline monitoring already running");
            return false;
        }
        
        if (!rtos_) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot start monitoring - RTOS not initialized");
            return false;
        }
        
        // Create the monitor task
        auto* task_interface = rtos_->getTaskInterface();
        if (!task_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
            return false;
        }
        
        // Create the deadline monitor task with high priority
        bool task_created = task_interface->createTask(
            "deadline_monitor",
            RTOSPriority::SYSTEM_MONITOR,
            4096,
            [this]() { monitorTask(); }
        );
        
        if (!task_created) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create deadline monitor task");
            return false;
        }
        
        running_ = true;
        AP_LOG_INFO(Subsystem::RTOS, "Deadline monitoring started");
        
        return true;
    }
    
    /**
     * @brief Stop deadline monitoring
     * @return true if monitoring was stopped successfully
     */
    bool stopMonitoring() {
        if (!running_) {
            AP_LOG_WARNING(Subsystem::RTOS, "Deadline monitoring not running");
            return false;
        }
        
        if (!rtos_) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot stop monitoring - RTOS not initialized");
            return false;
        }
        
        // Delete the monitor task
        auto* task_interface = rtos_->getTaskInterface();
        if (!task_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
            return false;
        }
        
        bool task_deleted = task_interface->deleteTask("deadline_monitor");
        
        if (!task_deleted) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to delete deadline monitor task");
            return false;
        }
        
        running_ = false;
        AP_LOG_INFO(Subsystem::RTOS, "Deadline monitoring stopped");
        
        return true;
    }
    
    /**
     * @brief Report start of task execution
     * @param task_name Task name
     * @return true if start was reported successfully
     */
    bool reportTaskStart(const std::string& task_name) {
        if (task_deadlines_.find(task_name) == task_deadlines_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task not registered for deadline monitoring: " + task_name);
            return false;
        }
        
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot report task start - RTOS not initialized");
            return false;
        }
        
        // Record start time
        auto* time_interface = rtos_->getTimeInterface();
        if (!time_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Time interface not available");
            return false;
        }
        
        uint32_t tick_count = time_interface->getTickCount();
        uint32_t tick_frequency = time_interface->getTickFrequency();
        uint64_t start_time_ns = static_cast<uint64_t>(tick_count) * 1000000000ULL / tick_frequency;
        
        task_start_times_[task_name] = start_time_ns;
        
        return true;
    }
    
    /**
     * @brief Report end of task execution
     * @param task_name Task name
     * @return true if end was reported successfully
     */
    bool reportTaskEnd(const std::string& task_name) {
        if (task_deadlines_.find(task_name) == task_deadlines_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task not registered for deadline monitoring: " + task_name);
            return false;
        }
        
        if (task_start_times_.find(task_name) == task_start_times_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task start not reported: " + task_name);
            return false;
        }
        
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot report task end - RTOS not initialized");
            return false;
        }
        
        // Record end time
        auto* time_interface = rtos_->getTimeInterface();
        if (!time_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Time interface not available");
            return false;
        }
        
        uint32_t tick_count = time_interface->getTickCount();
        uint32_t tick_frequency = time_interface->getTickFrequency();
        uint64_t end_time_ns = static_cast<uint64_t>(tick_count) * 1000000000ULL / tick_frequency;
        
        // Calculate execution time
        uint64_t start_time_ns = task_start_times_[task_name];
        uint64_t execution_time_ns = end_time_ns - start_time_ns;
        
        // Check deadline
        uint32_t deadline_ns = task_deadlines_[task_name];
        bool deadline_missed = execution_time_ns > deadline_ns;
        
        // Update statistics
        DeadlineStatistics& stats = task_statistics_[task_name];
        stats.total_executions++;
        stats.total_executions_since_last_miss++;
        
        if (deadline_missed) {
            stats.deadline_misses++;
            stats.consecutive_misses++;
            stats.max_consecutive_misses = std::max(stats.max_consecutive_misses, stats.consecutive_misses);
            
            uint64_t overrun_ns = execution_time_ns - deadline_ns;
            stats.max_overrun_ns = std::max(stats.max_overrun_ns, overrun_ns);
            stats.cumulative_overrun_ns += overrun_ns;
            stats.last_miss_timestamp = end_time_ns;
            stats.total_executions_since_last_miss = 0;
            
            // Log deadline miss
            AP_LOG_WARNING(Subsystem::RTOS, "Deadline miss in task: " + task_name + 
                          ", Execution time: " + std::to_string(execution_time_ns / 1000) + " us, " +
                          "Deadline: " + std::to_string(deadline_ns / 1000) + " us, " +
                          "Overrun: " + std::to_string(overrun_ns / 1000) + " us, " +
                          "Consecutive misses: " + std::to_string(stats.consecutive_misses));
            
            // Check if threshold exceeded
            if (stats.consecutive_misses > stats.miss_threshold) {
                // Handle threshold exceeded based on DAL
                handleThresholdExceeded(task_name, stats);
            }
        } else {
            stats.consecutive_misses = 0;
        }
        
        // Add execution time to history (keep last 100 entries)
        stats.execution_times.push_back(execution_time_ns);
        if (stats.execution_times.size() > 100) {
            stats.execution_times.erase(stats.execution_times.begin());
        }
        
        // Remove start time
        task_start_times_.erase(task_name);
        
        return true;
    }
    
    /**
     * @brief Get deadline statistics for a task
     * @param task_name Task name
     * @return Deadline statistics
     */
    DeadlineStatistics getTaskStatistics(const std::string& task_name) const {
        if (task_statistics_.find(task_name) == task_statistics_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task statistics not found: " + task_name);
            return DeadlineStatistics();
        }
        
        return task_statistics_.at(task_name);
    }
    
    /**
     * @brief Generate a deadline monitoring report
     * @param detailed True for detailed report, false for summary
     * @return Report as string
     */
    std::string generateReport(bool detailed = false) const {
        std::stringstream ss;
        
        ss << "Deadline Monitoring Report" << std::endl;
        ss << "-------------------------" << std::endl;
        ss << "Total tasks monitored: " << task_deadlines_.size() << std::endl;
        
        // Count tasks with deadline misses
        int tasks_with_misses = 0;
        int tasks_with_threshold_exceeded = 0;
        uint64_t total_misses = 0;
        
        for (const auto& entry : task_statistics_) {
            const auto& stats = entry.second;
            
            if (stats.deadline_misses > 0) {
                tasks_with_misses++;
                total_misses += stats.deadline_misses;
            }
            
            if (stats.consecutive_misses > stats.miss_threshold) {
                tasks_with_threshold_exceeded++;
            }
        }
        
        ss << "Tasks with deadline misses: " << tasks_with_misses << std::endl;
        ss << "Tasks exceeding threshold: " << tasks_with_threshold_exceeded << std::endl;
        ss << "Total deadline misses: " << total_misses << std::endl;
        
        if (detailed) {
            ss << std::endl << "Task Details:" << std::endl;
            ss << "---------------------------------------------------------" << std::endl;
            ss << std::left << std::setw(20) << "Task Name" 
               << std::setw(10) << "Deadline" 
               << std::setw(10) << "Misses" 
               << std::setw(10) << "Consec." 
               << std::setw(10) << "Max Over" 
               << std::setw(10) << "DAL" 
               << std::endl;
            ss << "---------------------------------------------------------" << std::endl;
            
            for (const auto& entry : task_deadlines_) {
                const auto& task_name = entry.first;
                const auto& deadline_ns = entry.second;
                const auto& stats = task_statistics_.at(task_name);
                const auto& dal = task_dals_.at(task_name);
                
                ss << std::left << std::setw(20) << task_name 
                   << std::setw(10) << (deadline_ns / 1000) << "us "
                   << std::setw(10) << stats.deadline_misses 
                   << std::setw(10) << stats.consecutive_misses 
                   << std::setw(10) << (stats.max_overrun_ns / 1000) << "us "
                   << std::setw(10) << static_cast<int>(dal) 
                   << std::endl;
            }
        }
        
        return ss.str();
    }
    
    /**
     * @brief Reset statistics for all tasks
     */
    void resetAllStatistics() {
        for (auto& entry : task_statistics_) {
            resetTaskStatistics(entry.first);
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Reset all deadline monitoring statistics");
    }
    
    /**
     * @brief Reset statistics for a task
     * @param task_name Task name
     * @return true if statistics were reset successfully
     */
    bool resetTaskStatistics(const std::string& task_name) {
        if (task_statistics_.find(task_name) == task_statistics_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task statistics not found: " + task_name);
            return false;
        }
        
        DeadlineStatistics& stats = task_statistics_[task_name];
        stats.total_executions = 0;
        stats.deadline_misses = 0;
        stats.consecutive_misses = 0;
        stats.max_consecutive_misses = 0;
        stats.max_overrun_ns = 0;
        stats.cumulative_overrun_ns = 0;
        stats.last_miss_timestamp = 0;
        stats.total_executions_since_last_miss = 0;
        stats.execution_times.clear();
        
        AP_LOG_INFO(Subsystem::RTOS, "Reset deadline monitoring statistics for task: " + task_name);
        
        return true;
    }

private:
    /**
     * @brief Monitor task implementation
     */
    void monitorTask() {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot run monitor task - RTOS not initialized");
            return;
        }
        
        auto* time_interface = rtos_->getTimeInterface();
        if (!time_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Time interface not available");
            return;
        }
        
        // Get tick period in nanoseconds
        uint32_t tick_frequency = time_interface->getTickFrequency();
        uint32_t tick_period_ns = 1000000000 / tick_frequency;
        
        // Monitor period (100ms)
        uint32_t monitor_period_ms = 100;
        uint32_t monitor_period_ticks = time_interface->millisecondsToTicks(monitor_period_ms);
        
        // Start counting time from now
        uint32_t next_release_tick = time_interface->getTickCount() + monitor_period_ticks;
        
        // Monitor loop
        while (running_) {
            // Check for abandoned tasks (start reported but no end)
            uint32_t current_tick = time_interface->getTickCount();
            uint64_t current_time_ns = static_cast<uint64_t>(current_tick) * 1000000000ULL / tick_frequency;
            
            for (const auto& entry : task_start_times_) {
                const auto& task_name = entry.first;
                const auto& start_time_ns = entry.second;
                
                // Check if task has been running for more than 2x its deadline
                uint32_t deadline_ns = task_deadlines_[task_name];
                uint64_t execution_time_ns = current_time_ns - start_time_ns;
                
                if (execution_time_ns > 2 * deadline_ns) {
                    // Log abandoned task
                    AP_LOG_ERROR(Subsystem::RTOS, "Task may be blocked or abandoned: " + task_name + 
                                ", Running for: " + std::to_string(execution_time_ns / 1000000) + " ms, " +
                                "Deadline: " + std::to_string(deadline_ns / 1000000) + " ms");
                    
                    // Handle abandoned task based on DAL
                    handleAbandonedTask(task_name, execution_time_ns);
                }
            }
            
            // Generate periodic report (once per second)
            static uint32_t report_counter = 0;
            if (++report_counter >= 10) { // 10 * 100ms = 1s
                std::string report = generateReport(false);
                AP_LOG_DEBUG(Subsystem::RTOS, "Deadline Monitoring Summary:\n" + report);
                report_counter = 0;
            }
            
            // Wait until next period
            time_interface->delayUntilTick(next_release_tick);
            next_release_tick += monitor_period_ticks;
        }
    }
    
    /**
     * @brief Handle threshold exceeded for a task
     * @param task_name Task name
     * @param stats Task statistics
     */
    void handleThresholdExceeded(const std::string& task_name, const DeadlineStatistics& stats) {
        DesignAssuranceLevel dal = task_dals_[task_name];
        
        // Actions based on DAL
        switch (dal) {
            case DesignAssuranceLevel::DAL_A:
                // For DAL A, immediately report critical error
                AP_LOG_CRITICAL(Subsystem::RTOS, "CRITICAL: DAL A task deadline threshold exceeded: " + task_name + 
                               ", Consecutive misses: " + std::to_string(stats.consecutive_misses) + 
                               ", Threshold: " + std::to_string(stats.miss_threshold));
                
                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_DEADLINE_MISS,
                    ErrorSeverity::CRITICAL,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "DAL A task deadline threshold exceeded: " + task_name
                );
                break;

            case DesignAssuranceLevel::DAL_B:
                // For DAL B, report severe error
                AP_LOG_ERROR(Subsystem::RTOS, "SEVERE: DAL B task deadline threshold exceeded: " + task_name +
                            ", Consecutive misses: " + std::to_string(stats.consecutive_misses) +
                            ", Threshold: " + std::to_string(stats.miss_threshold));

                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_DEADLINE_MISS,
                    ErrorSeverity::ALERT,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "DAL B task deadline threshold exceeded: " + task_name
                );
                break;

            default:
                // For other DALs, report warning
                AP_LOG_WARNING(Subsystem::RTOS, "WARNING: Task deadline threshold exceeded: " + task_name +
                              ", Consecutive misses: " + std::to_string(stats.consecutive_misses) +
                              ", Threshold: " + std::to_string(stats.miss_threshold));

                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_DEADLINE_MISS,
                    ErrorSeverity::WARNING,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "Task deadline threshold exceeded: " + task_name
                );
                break;
        }
    }
    
    /**
     * @brief Handle abandoned task
     * @param task_name Task name
     * @param execution_time_ns Current execution time
     */
    void handleAbandonedTask(const std::string& task_name, uint64_t execution_time_ns) {
        DesignAssuranceLevel dal = task_dals_[task_name];
        
        // Actions based on DAL
        switch (dal) {
            case DesignAssuranceLevel::DAL_A:
                // For DAL A, immediately report critical error
                AP_LOG_CRITICAL(Subsystem::RTOS, "CRITICAL: DAL A task abandoned: " + task_name + 
                               ", Running for: " + std::to_string(execution_time_ns / 1000000) + " ms");
                
                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_TASK_BLOCKED,
                    ErrorSeverity::CRITICAL,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "DAL A task abandoned: " + task_name
                );
                break;

            case DesignAssuranceLevel::DAL_B:
                // For DAL B, report severe error
                AP_LOG_ERROR(Subsystem::RTOS, "SEVERE: DAL B task abandoned: " + task_name +
                            ", Running for: " + std::to_string(execution_time_ns / 1000000) + " ms");

                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_TASK_BLOCKED,
                    ErrorSeverity::ALERT,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "DAL B task abandoned: " + task_name
                );
                break;

            default:
                // For other DALs, report warning
                AP_LOG_WARNING(Subsystem::RTOS, "WARNING: Task abandoned: " + task_name +
                              ", Running for: " + std::to_string(execution_time_ns / 1000000) + " ms");

                // Report error to error management system
                ErrorManager::getInstance().reportError(
                    RTOSErrors::RTOS_TASK_BLOCKED,
                    ErrorSeverity::WARNING,
                    Subsystem::RTOS,
                    ErrorCategory::TIMING,
                    "Task abandoned: " + task_name
                );
                break;
        }
    }
    
    DeadlineMonitor() : rtos_(nullptr), running_(false) {
        AP_LOG_INFO(Subsystem::RTOS, "Deadline Monitor created");
    }
    
    ~DeadlineMonitor() = default;
    DeadlineMonitor(const DeadlineMonitor&) = delete;
    DeadlineMonitor& operator=(const DeadlineMonitor&) = delete;
    
    RTOSSystemInterface* rtos_;                                   // RTOS system interface
    std::map<std::string, uint32_t> task_deadlines_;              // Task deadlines in nanoseconds
    std::map<std::string, DesignAssuranceLevel> task_dals_;  // Task DALs
    std::map<std::string, DeadlineStatistics> task_statistics_;   // Task statistics
    std::map<std::string, uint64_t> task_start_times_;            // Task start times
    bool running_;                                                // Whether monitor is running
};

// Wrapper functions for DeadlineMonitor

/**
 * @brief Initialize the deadline monitor
 * @param rtos_interface RTOS system interface
 * @return true if initialization succeeded
 */
bool initializeDeadlineMonitor(RTOSSystemInterface* rtos_interface) {
    return DeadlineMonitor::getInstance().initialize(rtos_interface);
}

/**
 * @brief Register a task for deadline monitoring
 * @param task_name Task name
 * @param deadline_ns Deadline in nanoseconds
 * @param dal Development assurance level
 * @return true if task was registered successfully
 */
bool registerTaskForDeadlineMonitoring(const std::string& task_name, uint32_t deadline_ns, DesignAssuranceLevel dal) {
    return DeadlineMonitor::getInstance().registerTask(task_name, deadline_ns, dal);
}

/**
 * @brief Start deadline monitoring
 * @return true if monitoring was started successfully
 */
bool startDeadlineMonitoring() {
    return DeadlineMonitor::getInstance().startMonitoring();
}

/**
 * @brief Stop deadline monitoring
 * @return true if monitoring was stopped successfully
 */
bool stopDeadlineMonitoring() {
    return DeadlineMonitor::getInstance().stopMonitoring();
}

/**
 * @brief Report start of task execution
 * @param task_name Task name
 * @return true if start was reported successfully
 */
bool reportTaskStartExecution(const std::string& task_name) {
    return DeadlineMonitor::getInstance().reportTaskStart(task_name);
}

/**
 * @brief Report end of task execution
 * @param task_name Task name
 * @return true if end was reported successfully
 */
bool reportTaskEndExecution(const std::string& task_name) {
    return DeadlineMonitor::getInstance().reportTaskEnd(task_name);
}

/**
 * @brief Get deadline monitoring statistics
 * @param task_name Task name
 * @return Deadline statistics
 */
DeadlineMonitor::DeadlineStatistics getDeadlineMonitoringStatistics(const std::string& task_name) {
    return DeadlineMonitor::getInstance().getTaskStatistics(task_name);
}

/**
 * @brief Generate a deadline monitoring report
 * @param detailed True for detailed report, false for summary
 * @return Report as string
 */
std::string generateDeadlineMonitoringReport(bool detailed = false) {
    return DeadlineMonitor::getInstance().generateReport(detailed);
}

} // namespace ap