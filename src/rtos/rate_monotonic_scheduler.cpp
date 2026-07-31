#include "deterministic_scheduler.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include "wcet_analysis_tools.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>
#include <sstream>

namespace ap {

RateMonotonicScheduler::RateMonotonicScheduler() : rtos_(nullptr), running_(false) {
    AP_LOG_INFO(Subsystem::RTOS, "Rate Monotonic Scheduler created");
}

bool RateMonotonicScheduler::initialize(RTOSSystemInterface* rtos_interface) {
    if (!rtos_interface) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot initialize RMS with null RTOS interface");
        return false;
    }
    
    rtos_ = rtos_interface;
    AP_LOG_INFO(Subsystem::RTOS, "Rate Monotonic Scheduler initialized with " + 
                rtos_->getRTOSName() + " " + rtos_->getRTOSVersion());
    
    return true;
}

bool RateMonotonicScheduler::addTask(const DeterministicTask& task) {
    if (tasks_.find(task.name) != tasks_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Task already exists: " + task.name);
        return false;
    }
    
    // For RMS, task priority is inversely proportional to period
    // Shorter period = higher priority
    tasks_[task.name] = task;
    
    // Initialize statistics for the task
    TaskExecutionStats stats;
    stats.total_executions = 0;
    stats.deadline_misses = 0;
    stats.max_execution_time_ns = 0;
    stats.min_execution_time_ns = std::numeric_limits<uint32_t>::max();
    stats.avg_execution_time_ns = 0;
    stats.max_response_time_ns = 0;
    stats.max_jitter_ns = 0;
    stats.total_preemptions = 0;
    stats.total_blocking_time_ns = 0;
    stats.schedulability_validated = false;
    
    stats_[task.name] = stats;
    
    AP_LOG_INFO(Subsystem::RTOS, "Added task to RMS: " + task.name + 
                ", Period: " + std::to_string(task.period_ns / 1000000) + " ms, " +
                "WCET: " + std::to_string(task.wcet_ns / 1000) + " us");
    
    return true;
}

bool RateMonotonicScheduler::removeTask(const std::string& task_name) {
    if (tasks_.find(task_name) == tasks_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Task not found: " + task_name);
        return false;
    }
    
    tasks_.erase(task_name);
    
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.erase(task_name);
    }
    
    AP_LOG_INFO(Subsystem::RTOS, "Removed task from RMS: " + task_name);
    
    return true;
}

ScheduleAnalysisResult RateMonotonicScheduler::analyzeSchedulability() {
    ScheduleAnalysisResult result;
    result.is_schedulable = true;
    result.cpu_utilization = 0.0;
    result.analysis_method = "Rate Monotonic Analysis";
    
    // Sort tasks by period (rate monotonic order)
    std::vector<std::pair<std::string, DeterministicTask>> sorted_tasks;
    for (const auto& entry : tasks_) {
        sorted_tasks.push_back(std::make_pair(entry.first, entry.second));
    }
    
    std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
              [](const auto& a, const auto& b) {
                  return a.second.period_ns < b.second.period_ns;
              });
    
    // Calculate utilization
    for (const auto& entry : sorted_tasks) {
        const auto& task_name = entry.first;
        const auto& task = entry.second;
        
        double task_util = static_cast<double>(task.wcet_ns) / task.period_ns;
        result.task_utilization[task_name] = task_util;
        result.cpu_utilization += task_util;
    }
    
    // Check Liu & Layland utilization bound
    double n = static_cast<double>(tasks_.size());
    double bound = n * (std::pow(2.0, 1.0 / n) - 1.0);
    
    if (result.cpu_utilization > bound) {
        result.is_schedulable = false;
        result.limitation_factor = "Utilization exceeds Liu & Layland bound";
        AP_LOG_WARNING(Subsystem::RTOS, std::string("Task set may not be schedulable under RMS: ") +
                      "Utilization: " + std::to_string(result.cpu_utilization) +
                      ", Bound: " + std::to_string(bound));
    }
    
    // Calculate worst-case response time for each task
    for (const auto& entry : sorted_tasks) {
        const auto& task_name = entry.first;
        const auto& task = entry.second;
        
        uint32_t wcrt = calculateWorstCaseResponseTime(task_name);
        result.worst_case_response_times[task_name] = wcrt;
        
        // Check if response time exceeds deadline
        bool task_schedulable = wcrt <= task.deadline_ns;
        result.task_schedulability[task_name] = task_schedulable;
        
        if (!task_schedulable) {
            result.is_schedulable = false;
            result.unschedulable_tasks.push_back(task_name);
            AP_LOG_WARNING(Subsystem::RTOS, "Task not schedulable under RMS: " + task_name +
                          ", WCRT: " + std::to_string(wcrt / 1000) + " us, " +
                          "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
        }
    }
    
    // Log schedulability result
    if (result.is_schedulable) {
        AP_LOG_INFO(Subsystem::RTOS, std::string("Task set is schedulable under RMS: ") +
                   "Utilization: " + std::to_string(result.cpu_utilization) +
                   ", Bound: " + std::to_string(bound));
    } else {
        std::stringstream ss;
        ss << "Unschedulable tasks: ";
        for (const auto& task : result.unschedulable_tasks) {
            ss << task << " ";
        }
        AP_LOG_WARNING(Subsystem::RTOS, ss.str());
    }
    
    return result;
}

bool RateMonotonicScheduler::startScheduler() {
    if (running_) {
        AP_LOG_WARNING(Subsystem::RTOS, "Rate Monotonic Scheduler already running");
        return false;
    }
    
    if (!rtos_) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot start scheduler - RTOS not initialized");
        return false;
    }
    
    // Analyze schedulability before starting
    auto analysis = analyzeSchedulability();
    if (!analysis.is_schedulable) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot start scheduler - Task set not schedulable");
        return false;
    }
    
    // Sort tasks by period (rate monotonic order)
    std::vector<std::pair<std::string, DeterministicTask>> sorted_tasks;
    for (const auto& entry : tasks_) {
        sorted_tasks.push_back(std::make_pair(entry.first, entry.second));
    }
    
    std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
              [](const auto& a, const auto& b) {
                  return a.second.period_ns < b.second.period_ns;
              });
    
    // Create RTOS tasks in rate monotonic priority order
    auto* task_interface = rtos_->getTaskInterface();
    if (!task_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
        return false;
    }
    
    bool all_tasks_created = true;
    
    // Assign RMS priorities to tasks
    uint8_t rms_priority = static_cast<uint8_t>(RTOSPriority::SYSTEM_MONITOR);
    for (const auto& entry : sorted_tasks) {
        const auto& task_name = entry.first;
        DeterministicTask& task = tasks_[task_name];
        
        // Higher priority for shorter period tasks
        if (rms_priority > static_cast<uint8_t>(RTOSPriority::IDLE)) {
            rms_priority--;
        }
        
        // Convert nanoseconds to milliseconds for RTOS
        uint32_t period_ms = task.period_ns / 1000000;
        uint32_t stack_size = 4096; // Default stack size
        
        // Create the task in the RTOS
        std::function<void()> task_function = createTaskWrapper(task_name);
        
        AP_LOG_DEBUG(Subsystem::RTOS, "Creating RMS task: " + task_name + 
                    ", Priority: " + std::to_string(rms_priority));
        
        bool task_created = task_interface->createTask(
            task_name,
            static_cast<RTOSPriority>(rms_priority),
            stack_size,
            task_function
        );
        
        if (!task_created) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create RMS task: " + task_name);
            all_tasks_created = false;
        }
    }
    
    if (all_tasks_created) {
        running_ = true;
        AP_LOG_INFO(Subsystem::RTOS, "Rate Monotonic Scheduler started");
    } else {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to start Rate Monotonic Scheduler");
    }
    
    return all_tasks_created;
}

bool RateMonotonicScheduler::stopScheduler() {
    if (!running_) {
        AP_LOG_WARNING(Subsystem::RTOS, "Rate Monotonic Scheduler not running");
        return false;
    }
    
    if (!rtos_) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot stop scheduler - RTOS not initialized");
        return false;
    }
    
    // Delete all tasks
    auto* task_interface = rtos_->getTaskInterface();
    if (!task_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
        return false;
    }
    
    bool all_tasks_deleted = true;
    
    for (const auto& entry : tasks_) {
        const auto& task_name = entry.first;
        
        bool task_deleted = task_interface->deleteTask(task_name);
        
        if (!task_deleted) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to delete RMS task: " + task_name);
            all_tasks_deleted = false;
        }
    }
    
    if (all_tasks_deleted) {
        running_ = false;
        AP_LOG_INFO(Subsystem::RTOS, "Rate Monotonic Scheduler stopped");
    } else {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to stop Rate Monotonic Scheduler");
    }
    
    return all_tasks_deleted;
}

TaskExecutionStats RateMonotonicScheduler::getTaskStats(const std::string& task_name) const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    
    if (stats_.find(task_name) == stats_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Task stats not found: " + task_name);
        return TaskExecutionStats();
    }
    
    return stats_.at(task_name);
}

double RateMonotonicScheduler::getUtilization() const {
    double utilization = 0.0;
    
    for (const auto& entry : tasks_) {
        const auto& task = entry.second;
        utilization += static_cast<double>(task.wcet_ns) / task.period_ns;
    }
    
    return utilization;
}

ScheduleVisualization RateMonotonicScheduler::visualizeSchedule(uint64_t duration_ns) {
    ScheduleVisualization visualization;
    visualization.start_time_ns = 0;
    visualization.end_time_ns = duration_ns;
    
    // Sort tasks by priority (rate monotonic order)
    std::vector<std::pair<std::string, DeterministicTask>> sorted_tasks;
    for (const auto& entry : tasks_) {
        sorted_tasks.push_back(std::make_pair(entry.first, entry.second));
    }
    
    std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
              [](const auto& a, const auto& b) {
                  return a.second.period_ns < b.second.period_ns;
              });
    
    // Simulate the schedule
    std::map<std::string, uint64_t> next_release;
    std::map<std::string, uint64_t> remaining_execution;
    
    // Initialize next release times
    for (const auto& entry : sorted_tasks) {
        const auto& task_name = entry.first;
        const auto& task = entry.second;
        
        next_release[task_name] = task.offset_ns;
        remaining_execution[task_name] = 0;
        
        // Initialize empty execution vector for the task
        visualization.task_executions[task_name] = {};
    }
    
    std::string current_task;
    uint64_t current_time = 0;
    uint64_t current_task_start = 0;
    
    // Simulate until the end of the visualization period
    while (current_time < duration_ns) {
        // Check for task releases
        for (const auto& entry : sorted_tasks) {
            const auto& task_name = entry.first;
            const auto& task = entry.second;
            
            if (current_time >= next_release[task_name]) {
                // Task released
                visualization.events.push_back(std::make_pair("Release: " + task_name, current_time));
                remaining_execution[task_name] = task.wcet_ns;
                next_release[task_name] += task.period_ns;
            }
        }
        
        // Find highest priority task that needs execution
        std::string highest_priority_task;
        
        for (const auto& entry : sorted_tasks) {
            const auto& task_name = entry.first;
            
            if (remaining_execution[task_name] > 0) {
                highest_priority_task = task_name;
                break;
            }
        }
        
        // Context switch if needed
        if (highest_priority_task != current_task) {
            if (!current_task.empty()) {
                // Current task preempted or completed
                visualization.task_executions[current_task].push_back(
                    std::make_pair(current_task_start, current_time));
                
                if (remaining_execution[current_task] > 0) {
                    visualization.events.push_back(std::make_pair(
                        "Preempted: " + current_task + " by " + highest_priority_task, current_time));
                } else {
                    visualization.events.push_back(std::make_pair(
                        "Completed: " + current_task, current_time));
                }
            }
            
            if (!highest_priority_task.empty()) {
                // New task started or resumed
                current_task = highest_priority_task;
                current_task_start = current_time;
                
                visualization.events.push_back(std::make_pair(
                    "Started: " + current_task, current_time));
            } else {
                // No task to run
                current_task = "";
            }
        }
        
        // Advance time
        uint64_t time_step;
        
        if (!current_task.empty()) {
            // Running a task
            time_step = std::min(remaining_execution[current_task], 
                                static_cast<uint64_t>(1000000)); // 1ms time step
            remaining_execution[current_task] -= time_step;
            
            if (remaining_execution[current_task] == 0) {
                // Task completed
                visualization.task_executions[current_task].push_back(
                    std::make_pair(current_task_start, current_time + time_step));
                
                visualization.events.push_back(std::make_pair(
                    "Completed: " + current_task, current_time + time_step));
                
                current_task = "";
            }
        } else {
            // Idle
            time_step = 1000000; // 1ms time step during idle
            
            // Find next task release
            uint64_t next_time = duration_ns;
            
            for (const auto& entry : sorted_tasks) {
                const auto& task_name = entry.first;
                next_time = std::min(next_time, next_release[task_name]);
            }
            
            time_step = std::min(time_step, next_time - current_time);
        }
        
        current_time += time_step;
    }
    
    // Complete any running task at the end of the visualization
    if (!current_task.empty()) {
        visualization.task_executions[current_task].push_back(
            std::make_pair(current_task_start, current_time));
    }
    
    return visualization;
}

std::string RateMonotonicScheduler::getName() const {
    return "Rate Monotonic Scheduler";
}

std::string RateMonotonicScheduler::getDescription() const {
    return "Rate Monotonic Scheduling (RMS) assigns fixed priorities to tasks based on their periods. "
           "Tasks with shorter periods receive higher priorities. This is an optimal fixed-priority "
           "scheduling algorithm for periodic tasks with deadlines equal to periods.";
}

uint32_t RateMonotonicScheduler::calculateWorstCaseResponseTime(const std::string& task_name) const {
    if (tasks_.find(task_name) == tasks_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Task not found for WCRT calculation: " + task_name);
        return 0;
    }
    
    const auto& task = tasks_.at(task_name);
    
    // Sort tasks by period (rate monotonic order)
    std::vector<std::pair<std::string, DeterministicTask>> sorted_tasks;
    for (const auto& entry : tasks_) {
        sorted_tasks.push_back(std::make_pair(entry.first, entry.second));
    }
    
    std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
              [](const auto& a, const auto& b) {
                  return a.second.period_ns < b.second.period_ns;
              });
    
    // Find higher priority tasks
    std::vector<DeterministicTask> higher_priority_tasks;
    bool found_task = false;
    
    for (const auto& entry : sorted_tasks) {
        if (entry.first == task_name) {
            found_task = true;
            break;
        }
        
        higher_priority_tasks.push_back(entry.second);
    }
    
    if (!found_task) {
        AP_LOG_ERROR(Subsystem::RTOS, "Task not found in sorted list: " + task_name);
        return 0;
    }
    
    // Iterative calculation of worst-case response time
    uint32_t wcrt = task.wcet_ns;
    uint32_t prev_wcrt = 0;
    uint32_t max_iterations = 100; // Prevent infinite loops
    uint32_t iteration = 0;
    
    while (wcrt != prev_wcrt && wcrt <= task.deadline_ns && iteration < max_iterations) {
        prev_wcrt = wcrt;
        
        // Initial value is the task's WCET
        wcrt = task.wcet_ns;
        
        // Add interference from higher priority tasks
        for (const auto& hp_task : higher_priority_tasks) {
            // Ceiling function: ceil(prev_wcrt / period) * wcet
            uint32_t num_jobs = (prev_wcrt + hp_task.period_ns - 1) / hp_task.period_ns;
            wcrt += num_jobs * hp_task.wcet_ns;
        }
        
        iteration++;
    }
    
    if (iteration >= max_iterations) {
        AP_LOG_WARNING(Subsystem::RTOS, "WCRT calculation did not converge for task: " + task_name);
    }
    
    return wcrt;
}

bool RateMonotonicScheduler::checkUtilizationBound() const {
    double utilization = getUtilization();
    double n = static_cast<double>(tasks_.size());
    double bound = n * (std::pow(2.0, 1.0 / n) - 1.0);
    
    return utilization <= bound;
}

std::function<void()> RateMonotonicScheduler::createTaskWrapper(const std::string& task_name) {
    return [this, task_name]() {
        auto* time_interface = rtos_->getTimeInterface();
        if (!time_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Time interface not available for task: " + task_name);
            return;
        }
        
        const auto& task = tasks_[task_name];
        
        // Get tick period in nanoseconds
        uint32_t tick_period_ns = 1000000000 / time_interface->getTickFrequency();
        
        // Convert periods and deadlines to ticks
        uint32_t period_ticks = task.period_ns / tick_period_ns;
        uint32_t deadline_ticks = task.deadline_ns / tick_period_ns;
        
        // Start counting time from now
        uint32_t next_release_tick = time_interface->getTickCount() + period_ticks;
        
        // Task execution loop
        while (true) {
            uint32_t start_tick = time_interface->getTickCount();
            
            // Reset the WCET profiler for this task
            WCET_PROFILER(task_name);
            
            // Execute task logic
            // In a real implementation, this would call the appropriate function
            AP_LOG_TRACE(Subsystem::RTOS, "Executing RMS task: " + task_name);
            
            // Record execution time
            uint32_t end_tick = time_interface->getTickCount();
            uint32_t execution_ticks = end_tick - start_tick;
            uint32_t execution_time_ns = execution_ticks * tick_period_ns;
            
            // Update statistics
            {
                std::lock_guard<std::mutex> lock(stats_mutex_);
                
                TaskExecutionStats& stats = stats_[task_name];
                stats.total_executions++;
                
                // Check for deadline miss
                if (execution_ticks > deadline_ticks) {
                    stats.deadline_misses++;
                    AP_LOG_WARNING(Subsystem::RTOS, "Deadline miss in task: " + task_name + 
                                  ", Execution time: " + std::to_string(execution_time_ns / 1000) + " us, " +
                                  "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
                }
                
                // Update execution time statistics
                stats.max_execution_time_ns = std::max(stats.max_execution_time_ns, execution_time_ns);
                stats.min_execution_time_ns = std::min(stats.min_execution_time_ns, execution_time_ns);
                
                // Moving average for average execution time
                stats.avg_execution_time_ns = stats.avg_execution_time_ns + 
                    (execution_time_ns - stats.avg_execution_time_ns) / stats.total_executions;
                
                // Keep a history of recent execution times (up to 100)
                stats.execution_times.push_back(execution_time_ns);
                if (stats.execution_times.size() > 100) {
                    stats.execution_times.erase(stats.execution_times.begin());
                }
                
                // Calculate jitter
                uint32_t release_jitter = start_tick - (next_release_tick - period_ticks);
                uint32_t jitter_ns = release_jitter * tick_period_ns;
                stats.max_jitter_ns = std::max(stats.max_jitter_ns, jitter_ns);
                
                // Calculate response time
                uint32_t response_time = execution_ticks + release_jitter;
                uint32_t response_time_ns = response_time * tick_period_ns;
                stats.max_response_time_ns = std::max(stats.max_response_time_ns, response_time_ns);
            }
            
            // Wait until next period
            time_interface->delayUntilTick(next_release_tick);
            next_release_tick += period_ticks;
        }
    };
}

} // namespace ap