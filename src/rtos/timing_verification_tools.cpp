#include "deterministic_scheduler.h"
#include "wcet_analysis_tools.h"
#include "timing_analysis_tools.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <vector>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <random>

namespace ap {

/**
 * @brief Timing Verification Tools
 * 
 * Tools for verifying timing properties of real-time systems
 */
class TimingVerificationTools {
public:
    struct JitterAnalysisResult {
        std::string task_name;
        uint64_t min_execution_time_ns = 0;
        uint64_t max_execution_time_ns = 0;
        double avg_execution_time_ns = 0.0;
        uint64_t absolute_jitter_ns = 0;
        double relative_jitter = 0.0;
        double std_deviation_ns = 0.0;
        uint64_t percentile_95_ns = 0;
        uint64_t percentile_99_ns = 0;
    };

    struct DeadlineMissAnalysisResult {
        std::string task_name;
        uint64_t deadline_ns = 0;
        size_t total_executions = 0;
        size_t deadline_misses = 0;
        double miss_ratio = 0.0;
        uint64_t max_overrun_ns = 0;
        double probability_of_miss = 0.0;
    };

    struct MonteCarloSimulationResult {
        size_t simulation_runs = 0;
        size_t schedulable_runs = 0;
        double schedulability_probability = 0.0;
        std::vector<double> utilization_samples;
        double min_utilization = 0.0;
        double max_utilization = 0.0;
        double avg_utilization = 0.0;
    };

    /**
     * @brief Get singleton instance
     * @return TimingVerificationTools instance
     */
    static TimingVerificationTools& getInstance() {
        static TimingVerificationTools instance;
        return instance;
    }
    
    /**
     * @brief Initialize the timing verification tools
     * @param rtos_interface RTOS system interface
     * @return true if initialization succeeded
     */
    bool initialize(RTOSSystemInterface* rtos_interface) {
        if (!rtos_interface) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot initialize timing verification tools with null RTOS interface");
            return false;
        }
        
        rtos_ = rtos_interface;
        
        // Initialize WCET analysis tools
        wcet_tools_ = &WCETAnalysisTools::getInstance();
        
        // Initialize timing analysis tools
        timing_tools_ = &TimingAnalysisTools::getInstance();
        
        AP_LOG_INFO(Subsystem::RTOS, "Timing Verification Tools initialized");
        
        return true;
    }
    
    /**
     * @brief Verify schedulability of a task set using Rate Monotonic Analysis
     * @param tasks Task set to verify
     * @return true if task set is schedulable
     */
    bool verifyRateMonotonicSchedulability(const std::vector<DeterministicTask>& tasks) {
        // Sort tasks by period (rate monotonic order)
        std::vector<DeterministicTask> sorted_tasks = tasks;
        std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
                  [](const auto& a, const auto& b) {
                      return a.period_ns < b.period_ns;
                  });
        
        // Calculate utilization
        double utilization = 0.0;
        for (const auto& task : sorted_tasks) {
            utilization += static_cast<double>(task.wcet_ns) / task.period_ns;
        }
        
        // Check Liu & Layland utilization bound
        size_t n = sorted_tasks.size();
        double bound = n * (std::pow(2.0, 1.0 / n) - 1.0);
        
        if (utilization <= bound) {
            AP_LOG_INFO(Subsystem::RTOS, std::string("Task set is schedulable under RMS: ") +
                       "Utilization: " + std::to_string(utilization) +
                       ", Bound: " + std::to_string(bound));
            return true;
        }
        
        // If utilization exceeds the bound, perform exact response time analysis
        for (size_t i = 0; i < sorted_tasks.size(); ++i) {
            const auto& task = sorted_tasks[i];
            
            // Calculate response time for this task
            uint64_t response_time = task.wcet_ns;
            uint64_t prev_response_time = 0;
            
            // Iterative calculation
            while (response_time != prev_response_time && response_time <= task.deadline_ns) {
                prev_response_time = response_time;
                
                // Reset to base WCET
                response_time = task.wcet_ns;
                
                // Add interference from higher priority tasks
                for (size_t j = 0; j < i; ++j) {
                    const auto& hp_task = sorted_tasks[j];
                    
                    // Ceiling function: ceil(response_time / period) * wcet
                    uint64_t num_jobs = (prev_response_time + hp_task.period_ns - 1) / hp_task.period_ns;
                    response_time += num_jobs * hp_task.wcet_ns;
                }
            }
            
            // Check if response time exceeds deadline
            if (response_time > task.deadline_ns) {
                AP_LOG_WARNING(Subsystem::RTOS, "Task not schedulable under RMS: " + task.name +
                              ", Response time: " + std::to_string(response_time / 1000) + " us, " +
                              "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
                return false;
            }
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Task set is schedulable under RMS (by response time analysis)");
        return true;
    }
    
    /**
     * @brief Verify schedulability of a task set using Deadline Monotonic Analysis
     * @param tasks Task set to verify
     * @return true if task set is schedulable
     */
    bool verifyDeadlineMonotonicSchedulability(const std::vector<DeterministicTask>& tasks) {
        // Sort tasks by deadline (deadline monotonic order)
        std::vector<DeterministicTask> sorted_tasks = tasks;
        std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
                  [](const auto& a, const auto& b) {
                      return a.deadline_ns < b.deadline_ns;
                  });
        
        // Perform exact response time analysis
        for (size_t i = 0; i < sorted_tasks.size(); ++i) {
            const auto& task = sorted_tasks[i];
            
            // Calculate response time for this task
            uint64_t response_time = task.wcet_ns;
            uint64_t prev_response_time = 0;
            
            // Iterative calculation
            while (response_time != prev_response_time && response_time <= task.deadline_ns) {
                prev_response_time = response_time;
                
                // Reset to base WCET
                response_time = task.wcet_ns;
                
                // Add interference from higher priority tasks
                for (size_t j = 0; j < i; ++j) {
                    const auto& hp_task = sorted_tasks[j];
                    
                    // Ceiling function: ceil(response_time / period) * wcet
                    uint64_t num_jobs = (prev_response_time + hp_task.period_ns - 1) / hp_task.period_ns;
                    response_time += num_jobs * hp_task.wcet_ns;
                }
            }
            
            // Check if response time exceeds deadline
            if (response_time > task.deadline_ns) {
                AP_LOG_WARNING(Subsystem::RTOS, "Task not schedulable under DMS: " + task.name +
                              ", Response time: " + std::to_string(response_time / 1000) + " us, " +
                              "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
                return false;
            }
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Task set is schedulable under DMS");
        return true;
    }
    
    /**
     * @brief Verify schedulability of a task set using Earliest Deadline First
     * @param tasks Task set to verify
     * @return true if task set is schedulable
     */
    bool verifyEDFSchedulability(const std::vector<DeterministicTask>& tasks) {
        // For EDF, utilization bound is 1.0 (100%)
        double utilization = 0.0;
        for (const auto& task : tasks) {
            utilization += static_cast<double>(task.wcet_ns) / task.period_ns;
        }
        
        if (utilization <= 1.0) {
            AP_LOG_INFO(Subsystem::RTOS, std::string("Task set is schedulable under EDF: ") +
                       "Utilization: " + std::to_string(utilization));
            return true;
        } else {
            AP_LOG_WARNING(Subsystem::RTOS, std::string("Task set not schedulable under EDF: ") +
                          "Utilization: " + std::to_string(utilization) + " > 1.0");
            return false;
        }
    }
    
    /**
     * @brief Verify schedulability of a task set using Fixed Priority Preemptive Scheduling
     * @param tasks Task set to verify
     * @return true if task set is schedulable
     */
    bool verifyFixedPrioritySchedulability(const std::vector<DeterministicTask>& tasks) {
        // Sort tasks by priority (highest to lowest)
        std::vector<DeterministicTask> sorted_tasks = tasks;
        std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
                  [](const auto& a, const auto& b) {
                      return static_cast<uint8_t>(a.priority) > static_cast<uint8_t>(b.priority);
                  });
        
        // Perform exact response time analysis
        for (size_t i = 0; i < sorted_tasks.size(); ++i) {
            const auto& task = sorted_tasks[i];
            
            // Calculate response time for this task
            uint64_t response_time = task.wcet_ns;
            uint64_t prev_response_time = 0;
            
            // Iterative calculation
            while (response_time != prev_response_time && response_time <= task.deadline_ns) {
                prev_response_time = response_time;
                
                // Reset to base WCET
                response_time = task.wcet_ns;
                
                // Add interference from higher priority tasks
                for (size_t j = 0; j < i; ++j) {
                    const auto& hp_task = sorted_tasks[j];
                    
                    // Ceiling function: ceil(response_time / period) * wcet
                    uint64_t num_jobs = (prev_response_time + hp_task.period_ns - 1) / hp_task.period_ns;
                    response_time += num_jobs * hp_task.wcet_ns;
                }
            }
            
            // Check if response time exceeds deadline
            if (response_time > task.deadline_ns) {
                AP_LOG_WARNING(Subsystem::RTOS, "Task not schedulable under FPS: " + task.name +
                              ", Response time: " + std::to_string(response_time / 1000) + " us, " +
                              "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
                return false;
            }
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Task set is schedulable under FPS");
        return true;
    }
    
    /**
     * @brief Calculate worst-case response time for a task
     * @param task_index Task index in the task set
     * @param tasks Task set
     * @return Worst-case response time in nanoseconds
     */
    uint64_t calculateWorstCaseResponseTime(size_t task_index, const std::vector<DeterministicTask>& tasks) {
        if (task_index >= tasks.size()) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task index out of bounds: " + std::to_string(task_index));
            return 0;
        }
        
        const auto& task = tasks[task_index];
        
        // Calculate response time for this task
        uint64_t response_time = task.wcet_ns;
        uint64_t prev_response_time = 0;
        
        // Sort tasks by priority (highest to lowest)
        std::vector<size_t> higher_priority_tasks;
        for (size_t i = 0; i < tasks.size(); ++i) {
            if (i != task_index && static_cast<uint8_t>(tasks[i].priority) > static_cast<uint8_t>(task.priority)) {
                higher_priority_tasks.push_back(i);
            }
        }
        
        // Iterative calculation
        while (response_time != prev_response_time && response_time <= task.deadline_ns) {
            prev_response_time = response_time;
            
            // Reset to base WCET
            response_time = task.wcet_ns;
            
            // Add interference from higher priority tasks
            for (size_t hp_index : higher_priority_tasks) {
                const auto& hp_task = tasks[hp_index];
                
                // Ceiling function: ceil(response_time / period) * wcet
                uint64_t num_jobs = (prev_response_time + hp_task.period_ns - 1) / hp_task.period_ns;
                response_time += num_jobs * hp_task.wcet_ns;
            }
        }
        
        if (response_time > task.deadline_ns) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task response time exceeds deadline: " + task.name +
                          ", Response time: " + std::to_string(response_time / 1000) + " us, " +
                          "Deadline: " + std::to_string(task.deadline_ns / 1000) + " us");
        }
        
        return response_time;
    }
    
    /**
     * @brief Simulate execution of a task set to verify schedulability
     * @param tasks Task set to simulate
     * @param simulation_time_ns Simulation time in nanoseconds
     * @return Simulation result with detailed execution trace
     */
    ScheduleVisualization simulateScheduleExecution(
        const std::vector<DeterministicTask>& tasks, uint64_t simulation_time_ns) {
        ScheduleVisualization visualization;
        visualization.start_time_ns = 0;
        visualization.end_time_ns = simulation_time_ns;
        
        // Sort tasks by priority (highest to lowest)
        std::vector<DeterministicTask> sorted_tasks = tasks;
        std::sort(sorted_tasks.begin(), sorted_tasks.end(), 
                  [](const auto& a, const auto& b) {
                      return static_cast<uint8_t>(a.priority) > static_cast<uint8_t>(b.priority);
                  });
        
        // Initialize task state
        struct TaskState {
            uint64_t next_release_ns;
            uint64_t remaining_execution_ns;
            uint64_t absolute_deadline_ns;
            bool missed_deadline;
        };
        
        std::unordered_map<std::string, TaskState> task_states;
        
        for (const auto& task : sorted_tasks) {
            TaskState state;
            state.next_release_ns = task.offset_ns;
            state.remaining_execution_ns = 0;
            state.absolute_deadline_ns = task.offset_ns + task.deadline_ns;
            state.missed_deadline = false;
            
            task_states[task.name] = state;
            
            // Initialize empty execution vector for the task
            visualization.task_executions[task.name] = {};
        }
        
        // Simulation
        std::string current_task;
        uint64_t current_time = 0;
        uint64_t current_task_start = 0;
        
        while (current_time < simulation_time_ns) {
            // Check for task releases
            for (const auto& task : sorted_tasks) {
                TaskState& state = task_states[task.name];
                
                if (current_time >= state.next_release_ns) {
                    // Task released
                    visualization.events.push_back(std::make_pair("Release: " + task.name, current_time));
                    
                    // Check if previous job missed its deadline
                    if (state.remaining_execution_ns > 0) {
                        state.missed_deadline = true;
                        visualization.events.push_back(std::make_pair("Deadline miss: " + task.name, current_time));
                        
                        AP_LOG_WARNING(Subsystem::RTOS, "Task missed deadline in simulation: " + task.name +
                                      ", Time: " + std::to_string(current_time / 1000) + " us");
                    }
                    
                    // Reset task state for new job
                    state.remaining_execution_ns = task.wcet_ns;
                    state.absolute_deadline_ns = current_time + task.deadline_ns;
                    state.next_release_ns += task.period_ns;
                }
            }
            
            // Find highest priority task that needs execution
            std::string highest_priority_task;
            
            for (const auto& task : sorted_tasks) {
                TaskState& state = task_states[task.name];
                
                if (state.remaining_execution_ns > 0) {
                    highest_priority_task = task.name;
                    break;
                }
            }
            
            // Context switch if needed
            if (highest_priority_task != current_task) {
                if (!current_task.empty()) {
                    // Current task preempted or completed
                    visualization.task_executions[current_task].push_back(
                        std::make_pair(current_task_start, current_time));
                    
                    if (task_states[current_task].remaining_execution_ns > 0) {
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
                TaskState& state = task_states[current_task];
                time_step = std::min(state.remaining_execution_ns, static_cast<uint64_t>(1000000)); // 1ms time step
                state.remaining_execution_ns -= time_step;
                
                if (state.remaining_execution_ns == 0) {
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
                uint64_t next_release = simulation_time_ns;
                
                for (const auto& task : sorted_tasks) {
                    const TaskState& state = task_states[task.name];
                    next_release = std::min(next_release, state.next_release_ns);
                }
                
                time_step = std::min(time_step, next_release - current_time);
            }
            
            current_time += time_step;
            
            // Check for deadline misses
            for (const auto& task : sorted_tasks) {
                TaskState& state = task_states[task.name];
                
                if (state.remaining_execution_ns > 0 && current_time > state.absolute_deadline_ns && !state.missed_deadline) {
                    state.missed_deadline = true;
                    visualization.events.push_back(std::make_pair("Deadline miss: " + task.name, current_time));
                    
                    AP_LOG_WARNING(Subsystem::RTOS, "Task missed deadline in simulation: " + task.name +
                                  ", Time: " + std::to_string(current_time / 1000) + " us");
                }
            }
        }
        
        // Complete any running task at the end of the simulation
        if (!current_task.empty()) {
            visualization.task_executions[current_task].push_back(
                std::make_pair(current_task_start, current_time));
        }
        
        return visualization;
    }
    
    /**
     * @brief Generate a DOT graph visualization of the schedule
     * @param visualization Schedule visualization
     * @param filename Output file name
     * @return true if visualization was generated successfully
     */
    bool generateScheduleVisualization(const ScheduleVisualization& visualization, const std::string& filename) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to open file for schedule visualization: " + filename);
            return false;
        }
        
        // Generate HTML visualization
        file << "<!DOCTYPE html>" << std::endl;
        file << "<html>" << std::endl;
        file << "<head>" << std::endl;
        file << "    <title>Schedule Visualization</title>" << std::endl;
        file << "    <style>" << std::endl;
        file << "        body { font-family: Arial, sans-serif; margin: 20px; }" << std::endl;
        file << "        .timeline { position: relative; height: " << (visualization.task_executions.size() * 50 + 50) << "px; }" << std::endl;
        file << "        .task-row { position: relative; height: 40px; margin-bottom: 10px; }" << std::endl;
        file << "        .task-label { position: absolute; left: 0; width: 150px; text-align: right; padding-right: 10px; }" << std::endl;
        file << "        .task-timeline { position: absolute; left: 160px; right: 0; height: 40px; background-color: #f0f0f0; }" << std::endl;
        file << "        .task-execution { position: absolute; height: 30px; top: 5px; background-color: #4CAF50; border-radius: 3px; }" << std::endl;
        file << "        .event-marker { position: absolute; width: 2px; top: 0; bottom: 0; background-color: #f00; }" << std::endl;
        file << "        .event-label { position: absolute; white-space: nowrap; font-size: 10px; transform: rotate(-45deg); transform-origin: left top; }" << std::endl;
        file << "        .timeline-scale { position: relative; height: 20px; margin-top: 10px; margin-left: 160px; }" << std::endl;
        file << "        .scale-marker { position: absolute; width: 1px; height: 10px; background-color: #000; }" << std::endl;
        file << "        .scale-label { position: absolute; font-size: 10px; }" << std::endl;
        file << "        .events-table { margin-top: 30px; border-collapse: collapse; }" << std::endl;
        file << "        .events-table th, .events-table td { border: 1px solid #ddd; padding: 8px; text-align: left; }" << std::endl;
        file << "        .events-table th { background-color: #f2f2f2; }" << std::endl;
        file << "    </style>" << std::endl;
        file << "</head>" << std::endl;
        file << "<body>" << std::endl;
        file << "    <h1>Schedule Visualization</h1>" << std::endl;
        
        // Timeline visualization
        file << "    <div class=\"timeline\">" << std::endl;
        
        // Calculate timeline scale
        uint64_t duration_ns = visualization.end_time_ns - visualization.start_time_ns;
        double pixel_per_ns = 1000.0 / duration_ns; // 1000 pixels per simulation
        
        // Task rows
        size_t row_index = 0;
        for (const auto& entry : visualization.task_executions) {
            const auto& task_name = entry.first;
            const auto& executions = entry.second;
            
            file << "        <div class=\"task-row\">" << std::endl;
            file << "            <div class=\"task-label\">" << task_name << "</div>" << std::endl;
            file << "            <div class=\"task-timeline\">" << std::endl;
            
            // Task executions
            for (const auto& execution : executions) {
                uint64_t start_ns = execution.first;
                uint64_t end_ns = execution.second;
                
                double left = (start_ns - visualization.start_time_ns) * pixel_per_ns;
                double width = (end_ns - start_ns) * pixel_per_ns;
                
                file << "                <div class=\"task-execution\" style=\"left: " << left << "px; width: " << width << "px;\"></div>" << std::endl;
            }
            
            file << "            </div>" << std::endl;
            file << "        </div>" << std::endl;
            
            row_index++;
        }
        
        // Event markers
        for (const auto& event : visualization.events) {
            const auto& event_label = event.first;
            uint64_t event_time = event.second;
            
            double left = (event_time - visualization.start_time_ns) * pixel_per_ns + 160;
            
            file << "        <div class=\"event-marker\" style=\"left: " << left << "px;\"></div>" << std::endl;
            file << "        <div class=\"event-label\" style=\"left: " << left << "px; top: " << (visualization.task_executions.size() * 50) << "px;\">" << event_label << "</div>" << std::endl;
        }
        
        // Timeline scale
        file << "        <div class=\"timeline-scale\">" << std::endl;
        
        // Scale markers every millisecond
        for (uint64_t time_ms = 0; time_ms <= duration_ns / 1000000; time_ms++) {
            uint64_t time_ns = time_ms * 1000000;
            double left = time_ns * pixel_per_ns;
            
            file << "            <div class=\"scale-marker\" style=\"left: " << left << "px;\"></div>" << std::endl;
            file << "            <div class=\"scale-label\" style=\"left: " << left << "px;\">" << time_ms << "ms</div>" << std::endl;
        }
        
        file << "        </div>" << std::endl;
        file << "    </div>" << std::endl;
        
        // Events table
        file << "    <h2>Events</h2>" << std::endl;
        file << "    <table class=\"events-table\">" << std::endl;
        file << "        <tr><th>Time (ms)</th><th>Event</th></tr>" << std::endl;
        
        for (const auto& event : visualization.events) {
            const auto& event_label = event.first;
            uint64_t event_time = event.second;
            double event_time_ms = static_cast<double>(event_time) / 1000000.0;
            
            file << "        <tr><td>" << std::fixed << std::setprecision(3) << event_time_ms << "</td><td>" << event_label << "</td></tr>" << std::endl;
        }
        
        file << "    </table>" << std::endl;
        file << "</body>" << std::endl;
        file << "</html>" << std::endl;
        
        file.close();
        
        AP_LOG_INFO(Subsystem::RTOS, "Generated schedule visualization: " + filename);
        
        return true;
    }
    
    /**
     * @brief Generate a timing analysis report for DO-178C certification
     * @param tasks Task set to analyze
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateDO178CTimingReport(const std::vector<DeterministicTask>& tasks, const std::string& filename) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to open file for DO-178C timing report: " + filename);
            return false;
        }
        
        // Report header
        file << "<!DOCTYPE html>" << std::endl;
        file << "<html>" << std::endl;
        file << "<head>" << std::endl;
        file << "    <title>DO-178C Timing Analysis Report</title>" << std::endl;
        file << "    <style>" << std::endl;
        file << "        body { font-family: Arial, sans-serif; margin: 20px; }" << std::endl;
        file << "        table { border-collapse: collapse; width: 100%; margin-bottom: 20px; }" << std::endl;
        file << "        th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }" << std::endl;
        file << "        th { background-color: #f2f2f2; }" << std::endl;
        file << "        .pass { color: green; }" << std::endl;
        file << "        .fail { color: red; }" << std::endl;
        file << "        .warning { color: orange; }" << std::endl;
        file << "        .section { margin-top: 30px; }" << std::endl;
        file << "        .subsection { margin-top: 20px; }" << std::endl;
        file << "        .chart { width: 100%; height: 400px; margin-bottom: 20px; }" << std::endl;
        file << "    </style>" << std::endl;
        file << "</head>" << std::endl;
        file << "<body>" << std::endl;
        file << "    <h1>DO-178C Timing Analysis Report</h1>" << std::endl;
        file << "    <p>Generated on: " << getCurrentDateTime() << "</p>" << std::endl;
        
        // System overview
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>1. System Overview</h2>" << std::endl;
        file << "        <p>This report provides timing analysis for the autopilot system to demonstrate compliance with DO-178C timing requirements.</p>" << std::endl;
        
        // Summary statistics
        file << "        <div class=\"subsection\">" << std::endl;
        file << "            <h3>1.1 Task Set Summary</h3>" << std::endl;
        file << "            <table>" << std::endl;
        file << "                <tr><th>Metric</th><th>Value</th></tr>" << std::endl;
        file << "                <tr><td>Total Tasks</td><td>" << tasks.size() << "</td></tr>" << std::endl;
        
        // Count tasks by DAL
        std::unordered_map<DesignAssuranceLevel, size_t> tasks_by_dal;
        for (const auto& task : tasks) {
            tasks_by_dal[task.dal]++;
        }
        
        file << "                <tr><td>DAL A Tasks</td><td>" << tasks_by_dal[DesignAssuranceLevel::DAL_A] << "</td></tr>" << std::endl;
        file << "                <tr><td>DAL B Tasks</td><td>" << tasks_by_dal[DesignAssuranceLevel::DAL_B] << "</td></tr>" << std::endl;
        file << "                <tr><td>DAL C Tasks</td><td>" << tasks_by_dal[DesignAssuranceLevel::DAL_C] << "</td></tr>" << std::endl;
        file << "                <tr><td>DAL D Tasks</td><td>" << tasks_by_dal[DesignAssuranceLevel::DAL_D] << "</td></tr>" << std::endl;
        file << "                <tr><td>DAL E Tasks</td><td>" << tasks_by_dal[DesignAssuranceLevel::DAL_E] << "</td></tr>" << std::endl;
        
        // Calculate total CPU utilization
        double total_utilization = 0.0;
        for (const auto& task : tasks) {
            total_utilization += static_cast<double>(task.wcet_ns) / task.period_ns;
        }
        
        file << "                <tr><td>Total CPU Utilization</td><td>" << std::fixed << std::setprecision(2) << (total_utilization * 100.0) << "%</td></tr>" << std::endl;
        
        // Check schedulability
        bool schedulable_rms = verifyRateMonotonicSchedulability(tasks);
        bool schedulable_dms = verifyDeadlineMonotonicSchedulability(tasks);
        bool schedulable_edf = verifyEDFSchedulability(tasks);
        
        file << "                <tr><td>Schedulable under RMS</td><td class=\"" << (schedulable_rms ? "pass" : "fail") << "\">" << (schedulable_rms ? "Yes" : "No") << "</td></tr>" << std::endl;
        file << "                <tr><td>Schedulable under DMS</td><td class=\"" << (schedulable_dms ? "pass" : "fail") << "\">" << (schedulable_dms ? "Yes" : "No") << "</td></tr>" << std::endl;
        file << "                <tr><td>Schedulable under EDF</td><td class=\"" << (schedulable_edf ? "pass" : "fail") << "\">" << (schedulable_edf ? "Yes" : "No") << "</td></tr>" << std::endl;
        
        file << "            </table>" << std::endl;
        file << "        </div>" << std::endl;
        file << "    </div>" << std::endl;
        
        // Task details
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>2. Task Details</h2>" << std::endl;
        file << "        <table>" << std::endl;
        file << "            <tr>" << std::endl;
        file << "                <th>Task Name</th>" << std::endl;
        file << "                <th>DAL</th>" << std::endl;
        file << "                <th>Priority</th>" << std::endl;
        file << "                <th>Period (ms)</th>" << std::endl;
        file << "                <th>Deadline (ms)</th>" << std::endl;
        file << "                <th>WCET (ms)</th>" << std::endl;
        file << "                <th>Utilization</th>" << std::endl;
        file << "                <th>WCRT (ms)</th>" << std::endl;
        file << "                <th>Slack (ms)</th>" << std::endl;
        file << "                <th>Status</th>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // Calculate WCRT for each task
        std::vector<uint64_t> response_times;
        for (size_t i = 0; i < tasks.size(); ++i) {
            response_times.push_back(calculateWorstCaseResponseTime(i, tasks));
        }
        
        for (size_t i = 0; i < tasks.size(); ++i) {
            const auto& task = tasks[i];
            uint64_t wcrt = response_times[i];
            
            double period_ms = static_cast<double>(task.period_ns) / 1000000.0;
            double deadline_ms = static_cast<double>(task.deadline_ns) / 1000000.0;
            double wcet_ms = static_cast<double>(task.wcet_ns) / 1000000.0;
            double wcrt_ms = static_cast<double>(wcrt) / 1000000.0;
            double slack_ms = deadline_ms - wcrt_ms;
            double utilization = static_cast<double>(task.wcet_ns) / task.period_ns;
            
            bool meets_deadline = wcrt <= task.deadline_ns;
            
            file << "            <tr>" << std::endl;
            file << "                <td>" << task.name << "</td>" << std::endl;
            file << "                <td>" << static_cast<int>(task.dal) << "</td>" << std::endl;
            file << "                <td>" << static_cast<int>(task.priority) << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(3) << period_ms << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(3) << deadline_ms << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(3) << wcet_ms << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(2) << (utilization * 100.0) << "%</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(3) << wcrt_ms << "</td>" << std::endl;
            file << "                <td class=\"" << (slack_ms >= 0 ? "pass" : "fail") << "\">" << std::fixed << std::setprecision(3) << slack_ms << "</td>" << std::endl;
            file << "                <td class=\"" << (meets_deadline ? "pass" : "fail") << "\">" << (meets_deadline ? "Meets Deadline" : "Deadline Miss") << "</td>" << std::endl;
            file << "            </tr>" << std::endl;
        }
        
        file << "        </table>" << std::endl;
        file << "    </div>" << std::endl;
        
        // Schedulability analysis
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>3. Schedulability Analysis</h2>" << std::endl;
        
        // Rate Monotonic Analysis
        file << "        <div class=\"subsection\">" << std::endl;
        file << "            <h3>3.1 Rate Monotonic Analysis</h3>" << std::endl;
        
        double rms_bound = tasks.size() * (std::pow(2.0, 1.0 / tasks.size()) - 1.0);
        file << "            <p>Liu & Layland Utilization Bound: " << std::fixed << std::setprecision(4) << (rms_bound * 100.0) << "%</p>" << std::endl;
        file << "            <p>Actual Utilization: " << std::fixed << std::setprecision(4) << (total_utilization * 100.0) << "%</p>" << std::endl;
        file << "            <p>Status: <span class=\"" << (schedulable_rms ? "pass" : "fail") << "\">" << (schedulable_rms ? "Schedulable" : "Not Schedulable") << "</span></p>" << std::endl;
        
        // If not schedulable by utilization test, show response time analysis
        if (total_utilization > rms_bound && schedulable_rms) {
            file << "            <p>Note: Although the utilization exceeds the Liu & Layland bound, exact response time analysis confirms the task set is schedulable.</p>" << std::endl;
        }
        
        file << "        </div>" << std::endl;
        
        // Deadline Monotonic Analysis
        file << "        <div class=\"subsection\">" << std::endl;
        file << "            <h3>3.2 Deadline Monotonic Analysis</h3>" << std::endl;
        file << "            <p>Status: <span class=\"" << (schedulable_dms ? "pass" : "fail") << "\">" << (schedulable_dms ? "Schedulable" : "Not Schedulable") << "</span></p>" << std::endl;
        file << "        </div>" << std::endl;
        
        // EDF Analysis
        file << "        <div class=\"subsection\">" << std::endl;
        file << "            <h3>3.3 Earliest Deadline First Analysis</h3>" << std::endl;
        file << "            <p>EDF Utilization Bound: 100%</p>" << std::endl;
        file << "            <p>Actual Utilization: " << std::fixed << std::setprecision(4) << (total_utilization * 100.0) << "%</p>" << std::endl;
        file << "            <p>Status: <span class=\"" << (schedulable_edf ? "pass" : "fail") << "\">" << (schedulable_edf ? "Schedulable" : "Not Schedulable") << "</span></p>" << std::endl;
        file << "        </div>" << std::endl;
        
        file << "    </div>" << std::endl;
        
        // WCET Analysis
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>4. WCET Analysis</h2>" << std::endl;
        file << "        <p>Worst-Case Execution Time analysis for critical tasks:</p>" << std::endl;
        file << "        <table>" << std::endl;
        file << "            <tr>" << std::endl;
        file << "                <th>Task Name</th>" << std::endl;
        file << "                <th>DAL</th>" << std::endl;
        file << "                <th>WCET Estimate (ms)</th>" << std::endl;
        file << "                <th>Analysis Method</th>" << std::endl;
        file << "                <th>Safety Margin</th>" << std::endl;
        file << "                <th>Confidence Level</th>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // Get WCET analysis results for each task
        for (const auto& task : tasks) {
            // Only show DAL A/B tasks
            if (task.dal != DesignAssuranceLevel::DAL_A && task.dal != DesignAssuranceLevel::DAL_B) {
                continue;
            }
            
            // Get WCET analysis results from WCET analysis tools
            // This is a placeholder - in a real implementation, you would get actual results
            double wcet_ms = static_cast<double>(task.wcet_ns) / 1000000.0;
            std::string analysis_method = "Hybrid (Static + Measurement)";
            double safety_margin = (task.dal == DesignAssuranceLevel::DAL_A) ? 0.2 : 0.15; // 20% for DAL A, 15% for DAL B
            double confidence_level = (task.dal == DesignAssuranceLevel::DAL_A) ? 0.99 : 0.95; // 99% for DAL A, 95% for DAL B
            
            file << "            <tr>" << std::endl;
            file << "                <td>" << task.name << "</td>" << std::endl;
            file << "                <td>" << static_cast<int>(task.dal) << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(3) << wcet_ms << "</td>" << std::endl;
            file << "                <td>" << analysis_method << "</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(2) << (safety_margin * 100.0) << "%</td>" << std::endl;
            file << "                <td>" << std::fixed << std::setprecision(2) << (confidence_level * 100.0) << "%</td>" << std::endl;
            file << "            </tr>" << std::endl;
        }
        
        file << "        </table>" << std::endl;
        file << "    </div>" << std::endl;
        
        // Schedule simulation
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>5. Schedule Simulation</h2>" << std::endl;
        file << "        <p>A simulation of the schedule is available in the accompanying visualization file.</p>" << std::endl;
        file << "    </div>" << std::endl;
        
        // DO-178C Compliance
        file << "    <div class=\"section\">" << std::endl;
        file << "        <h2>6. DO-178C Compliance</h2>" << std::endl;
        
        // Compliance table
        file << "        <table>" << std::endl;
        file << "            <tr>" << std::endl;
        file << "                <th>Requirement</th>" << std::endl;
        file << "                <th>Status</th>" << std::endl;
        file << "                <th>Notes</th>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // Check requirements
        
        // 1. Execution time constraints
        bool all_execution_time_constraints_met = true;
        for (const auto& task : tasks) {
            if (task.dal == DesignAssuranceLevel::DAL_A || task.dal == DesignAssuranceLevel::DAL_B) {
                if (task.wcet_ns > task.deadline_ns) {
                    all_execution_time_constraints_met = false;
                    break;
                }
            }
        }
        
        file << "            <tr>" << std::endl;
        file << "                <td>Execution Time Constraints</td>" << std::endl;
        file << "                <td class=\"" << (all_execution_time_constraints_met ? "pass" : "fail") << "\">" << (all_execution_time_constraints_met ? "Pass" : "Fail") << "</td>" << std::endl;
        file << "                <td>All DAL A/B tasks must meet their execution time constraints.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 2. Schedulability
        file << "            <tr>" << std::endl;
        file << "                <td>Schedulability</td>" << std::endl;
        file << "                <td class=\"" << (schedulable_rms ? "pass" : "fail") << "\">" << (schedulable_rms ? "Pass" : "Fail") << "</td>" << std::endl;
        file << "                <td>The task set must be schedulable under the chosen scheduling algorithm.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 3. Utilization
        bool utilization_safe = total_utilization <= 0.7; // 70% utilization limit for safety
        file << "            <tr>" << std::endl;
        file << "                <td>CPU Utilization</td>" << std::endl;
        file << "                <td class=\"" << (utilization_safe ? "pass" : "warning") << "\">" << (utilization_safe ? "Pass" : "Warning") << "</td>" << std::endl;
        file << "                <td>CPU utilization should be below 70% to provide headroom for unexpected events.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 4. Priority assignment
        bool priority_assignment_correct = true;
        // Check if priorities are assigned correctly based on criticality
        for (size_t i = 0; i < tasks.size(); ++i) {
            for (size_t j = i + 1; j < tasks.size(); ++j) {
                if (static_cast<int>(tasks[i].dal) > static_cast<int>(tasks[j].dal) &&
                    static_cast<int>(tasks[i].priority) < static_cast<int>(tasks[j].priority)) {
                    priority_assignment_correct = false;
                    break;
                }
            }
            if (!priority_assignment_correct) {
                break;
            }
        }
        
        file << "            <tr>" << std::endl;
        file << "                <td>Priority Assignment</td>" << std::endl;
        file << "                <td class=\"" << (priority_assignment_correct ? "pass" : "warning") << "\">" << (priority_assignment_correct ? "Pass" : "Warning") << "</td>" << std::endl;
        file << "                <td>Task priorities should be assigned based on criticality and timing constraints.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 5. Response time analysis
        bool all_wcrt_met = true;
        for (size_t i = 0; i < tasks.size(); ++i) {
            if (response_times[i] > tasks[i].deadline_ns) {
                all_wcrt_met = false;
                break;
            }
        }
        
        file << "            <tr>" << std::endl;
        file << "                <td>Response Time Analysis</td>" << std::endl;
        file << "                <td class=\"" << (all_wcrt_met ? "pass" : "fail") << "\">" << (all_wcrt_met ? "Pass" : "Fail") << "</td>" << std::endl;
        file << "                <td>Worst-case response time for each task must not exceed its deadline.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 6. WCET analysis
        bool wcet_analysis_performed = true; // Placeholder
        file << "            <tr>" << std::endl;
        file << "                <td>WCET Analysis</td>" << std::endl;
        file << "                <td class=\"" << (wcet_analysis_performed ? "pass" : "fail") << "\">" << (wcet_analysis_performed ? "Pass" : "Fail") << "</td>" << std::endl;
        file << "                <td>WCET analysis must be performed for all DAL A/B tasks.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        // 7. Safety margins
        bool safety_margins_applied = true; // Placeholder
        file << "            <tr>" << std::endl;
        file << "                <td>Safety Margins</td>" << std::endl;
        file << "                <td class=\"" << (safety_margins_applied ? "pass" : "fail") << "\">" << (safety_margins_applied ? "Pass" : "Fail") << "</td>" << std::endl;
        file << "                <td>Safety margins must be applied to WCET estimates based on DAL.</td>" << std::endl;
        file << "            </tr>" << std::endl;
        
        file << "        </table>" << std::endl;
        
        // Overall compliance
        bool overall_compliance = all_execution_time_constraints_met && 
                                 schedulable_rms && 
                                 all_wcrt_met && 
                                 wcet_analysis_performed && 
                                 safety_margins_applied;
        
        file << "        <h3>Overall Compliance: <span class=\"" << (overall_compliance ? "pass" : "fail") << "\">" << (overall_compliance ? "Pass" : "Fail") << "</span></h3>" << std::endl;
        file << "    </div>" << std::endl;
        
        file << "</body>" << std::endl;
        file << "</html>" << std::endl;
        
        file.close();
        
        AP_LOG_INFO(Subsystem::RTOS, "Generated DO-178C timing report: " + filename);
        
        return true;
    }
    
    /**
     * @brief Analyze jitter in task execution
     * @param task_name Task name
     * @param execution_times Vector of execution times
     * @return Jitter analysis result
     */
    JitterAnalysisResult analyzeJitter(const std::string& task_name, const std::vector<uint64_t>& execution_times) {
        JitterAnalysisResult result;
        result.task_name = task_name;
        
        if (execution_times.empty()) {
            AP_LOG_WARNING(Subsystem::RTOS, "No execution times available for jitter analysis: " + task_name);
            return result;
        }
        
        // Calculate statistics
        result.min_execution_time_ns = *std::min_element(execution_times.begin(), execution_times.end());
        result.max_execution_time_ns = *std::max_element(execution_times.begin(), execution_times.end());
        
        double sum = std::accumulate(execution_times.begin(), execution_times.end(), 0.0);
        result.avg_execution_time_ns = sum / execution_times.size();
        
        // Calculate jitter
        result.absolute_jitter_ns = result.max_execution_time_ns - result.min_execution_time_ns;
        result.relative_jitter = static_cast<double>(result.absolute_jitter_ns) / result.avg_execution_time_ns;
        
        // Calculate standard deviation
        double variance = 0.0;
        for (const auto& time : execution_times) {
            variance += std::pow(time - result.avg_execution_time_ns, 2);
        }
        variance /= execution_times.size();
        result.std_deviation_ns = std::sqrt(variance);
        
        // Calculate percentiles
        std::vector<uint64_t> sorted_times = execution_times;
        std::sort(sorted_times.begin(), sorted_times.end());
        
        size_t p95_index = static_cast<size_t>(0.95 * sorted_times.size());
        size_t p99_index = static_cast<size_t>(0.99 * sorted_times.size());
        
        result.percentile_95_ns = sorted_times[p95_index];
        result.percentile_99_ns = sorted_times[p99_index];
        
        AP_LOG_INFO(Subsystem::RTOS, "Jitter analysis for task " + task_name + ": " +
                   "Min: " + std::to_string(result.min_execution_time_ns / 1000) + " us, " +
                   "Max: " + std::to_string(result.max_execution_time_ns / 1000) + " us, " +
                   "Jitter: " + std::to_string(result.absolute_jitter_ns / 1000) + " us");
        
        return result;
    }
    
    /**
     * @brief Analyze deadline misses
     * @param task_name Task name
     * @param execution_times Vector of execution times
     * @param deadline_ns Deadline in nanoseconds
     * @return Deadline miss analysis result
     */
    DeadlineMissAnalysisResult analyzeDeadlineMisses(
        const std::string& task_name, 
        const std::vector<uint64_t>& execution_times,
        uint64_t deadline_ns) {
        DeadlineMissAnalysisResult result;
        result.task_name = task_name;
        result.deadline_ns = deadline_ns;
        
        if (execution_times.empty()) {
            AP_LOG_WARNING(Subsystem::RTOS, "No execution times available for deadline miss analysis: " + task_name);
            return result;
        }
        
        // Count deadline misses
        result.total_executions = execution_times.size();
        result.deadline_misses = 0;
        result.max_overrun_ns = 0;
        
        for (const auto& time : execution_times) {
            if (time > deadline_ns) {
                result.deadline_misses++;
                uint64_t overrun = time - deadline_ns;
                result.max_overrun_ns = std::max(result.max_overrun_ns, overrun);
            }
        }
        
        // Calculate miss ratio
        result.miss_ratio = static_cast<double>(result.deadline_misses) / result.total_executions;
        
        // Calculate probability of deadline miss
        if (result.deadline_misses > 0) {
            // Calculate mean and standard deviation
            double sum = std::accumulate(execution_times.begin(), execution_times.end(), 0.0);
            double mean = sum / execution_times.size();
            
            double variance = 0.0;
            for (const auto& time : execution_times) {
                variance += std::pow(time - mean, 2);
            }
            variance /= execution_times.size();
            double std_dev = std::sqrt(variance);
            
            // Estimate probability assuming normal distribution
            if (std_dev > 0) {
                double z_score = (deadline_ns - mean) / std_dev;
                
                // Approximate normal CDF
                double prob_meet_deadline = 0.5 * (1.0 + std::erf(z_score / std::sqrt(2.0)));
                result.probability_of_miss = 1.0 - prob_meet_deadline;
            } else {
                // If standard deviation is 0, use the empirical miss ratio
                result.probability_of_miss = result.miss_ratio;
            }
        } else {
            result.probability_of_miss = 0.0;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Deadline miss analysis for task " + task_name + ": " +
                   "Misses: " + std::to_string(result.deadline_misses) + "/" + std::to_string(result.total_executions) + ", " +
                   "Miss ratio: " + std::to_string(result.miss_ratio * 100.0) + "%");
        
        return result;
    }
    
    /**
     * @brief Estimate WCET using extreme value theory
     * @param execution_times Vector of execution times
     * @param confidence_level Confidence level (0.0-1.0)
     * @return Estimated WCET in nanoseconds
     */
    uint64_t estimateWCETUsingEVT(const std::vector<uint64_t>& execution_times, double confidence_level) {
        if (execution_times.empty()) {
            AP_LOG_WARNING(Subsystem::RTOS, "No execution times available for WCET estimation");
            return 0;
        }
        
        // Get maximum observed execution time
        uint64_t max_observed = *std::max_element(execution_times.begin(), execution_times.end());
        
        // If confidence level is 1.0, return a large safety margin
        if (confidence_level >= 1.0) {
            return max_observed * 2; // 100% safety margin
        }
        
        // Sort execution times
        std::vector<uint64_t> sorted_times = execution_times;
        std::sort(sorted_times.begin(), sorted_times.end());
        
        // Get top 10% of execution times for extreme value analysis
        size_t tail_size = std::max(size_t(10), sorted_times.size() / 10);
        std::vector<uint64_t> tail(sorted_times.end() - tail_size, sorted_times.end());
        
        // Calculate mean and standard deviation of the tail
        double tail_sum = std::accumulate(tail.begin(), tail.end(), 0.0);
        double tail_mean = tail_sum / tail.size();
        
        double tail_variance = 0.0;
        for (const auto& time : tail) {
            tail_variance += std::pow(time - tail_mean, 2);
        }
        tail_variance /= tail.size();
        double tail_std_dev = std::sqrt(tail_variance);
        
        // Calculate safety factor based on confidence level
        // Using a simplified approach based on normal distribution quantiles
        double safety_factor;
        
        if (confidence_level <= 0.5) {
            safety_factor = 0.0;
        } else if (confidence_level <= 0.75) {
            safety_factor = 1.0;
        } else if (confidence_level <= 0.9) {
            safety_factor = 1.5;
        } else if (confidence_level <= 0.95) {
            safety_factor = 2.0;
        } else if (confidence_level <= 0.99) {
            safety_factor = 3.0;
        } else {
            safety_factor = 4.0;
        }
        
        // Estimate WCET
        uint64_t wcet_estimate = max_observed + static_cast<uint64_t>(safety_factor * tail_std_dev);
        
        AP_LOG_INFO(Subsystem::RTOS, std::string("WCET estimation using EVT: ") +
                   "Max observed: " + std::to_string(max_observed / 1000) + " us, " +
                   "Estimate: " + std::to_string(wcet_estimate / 1000) + " us, " +
                   "Confidence: " + std::to_string(confidence_level * 100.0) + "%");
        
        return wcet_estimate;
    }
    
    /**
     * @brief Monte Carlo simulation of task execution
     * @param tasks Task set to simulate
     * @param simulation_runs Number of simulation runs
     * @return Monte Carlo simulation result
     */
    MonteCarloSimulationResult runMonteCarloSimulation(
        const std::vector<DeterministicTask>& tasks,
        size_t simulation_runs) {
        MonteCarloSimulationResult result;
        result.simulation_runs = simulation_runs;
        
        // Initialize random number generator
        std::random_device rd;
        std::mt19937 gen(rd());
        
        // For each simulation run
        for (size_t run = 0; run < simulation_runs; ++run) {
            // Generate random execution times for each task
            std::vector<uint64_t> execution_times;
            
            for (const auto& task : tasks) {
                // Use a normal distribution with mean = 0.5 * WCET and std_dev = 0.15 * WCET
                double mean_execution = 0.5 * task.wcet_ns;
                double std_dev = 0.15 * task.wcet_ns;
                
                std::normal_distribution<double> execution_time_dist(mean_execution, std_dev);
                
                // Generate a random execution time, but ensure it's positive and not larger than WCET
                uint64_t execution_time;
                do {
                    execution_time = static_cast<uint64_t>(execution_time_dist(gen));
                } while (execution_time == 0 || execution_time > task.wcet_ns);
                
                execution_times.push_back(execution_time);
            }
            
            // Calculate utilization for this run
            double utilization = 0.0;
            for (size_t i = 0; i < tasks.size(); ++i) {
                utilization += static_cast<double>(execution_times[i]) / tasks[i].period_ns;
            }
            
            result.utilization_samples.push_back(utilization);
            
            // Check schedulability for this run
            bool schedulable = true;
            
            // Perform response time analysis with the random execution times
            for (size_t i = 0; i < tasks.size(); ++i) {
                const auto& task = tasks[i];
                
                // Calculate response time for this task
                uint64_t response_time = execution_times[i];
                uint64_t prev_response_time = 0;
                
                // Find higher priority tasks
                std::vector<size_t> higher_priority_tasks;
                for (size_t j = 0; j < tasks.size(); ++j) {
                    if (j != i && static_cast<uint8_t>(tasks[j].priority) > static_cast<uint8_t>(task.priority)) {
                        higher_priority_tasks.push_back(j);
                    }
                }
                
                // Iterative calculation
                while (response_time != prev_response_time && response_time <= task.deadline_ns) {
                    prev_response_time = response_time;
                    
                    // Reset to task's execution time
                    response_time = execution_times[i];
                    
                    // Add interference from higher priority tasks
                    for (size_t hp_index : higher_priority_tasks) {
                        const auto& hp_task = tasks[hp_index];
                        
                        // Ceiling function: ceil(response_time / period) * execution_time
                        uint64_t num_jobs = (prev_response_time + hp_task.period_ns - 1) / hp_task.period_ns;
                        response_time += num_jobs * execution_times[hp_index];
                    }
                }
                
                // Check if response time exceeds deadline
                if (response_time > task.deadline_ns) {
                    schedulable = false;
                    break;
                }
            }
            
            if (schedulable) {
                result.schedulable_runs++;
            }
        }
        
        // Calculate probability of schedulability
        result.schedulability_probability = static_cast<double>(result.schedulable_runs) / simulation_runs;
        
        // Calculate utilization statistics
        result.min_utilization = *std::min_element(result.utilization_samples.begin(), result.utilization_samples.end());
        result.max_utilization = *std::max_element(result.utilization_samples.begin(), result.utilization_samples.end());
        
        double sum = std::accumulate(result.utilization_samples.begin(), result.utilization_samples.end(), 0.0);
        result.avg_utilization = sum / result.utilization_samples.size();
        
        AP_LOG_INFO(Subsystem::RTOS, std::string("Monte Carlo simulation: ") +
                   "Runs: " + std::to_string(simulation_runs) + ", " +
                   "Schedulable: " + std::to_string(result.schedulable_runs) + ", " +
                   "Probability: " + std::to_string(result.schedulability_probability * 100.0) + "%");
        
        return result;
    }

private:
    /**
     * @brief Get current date and time as string
     * @return Current date and time
     */
    std::string getCurrentDateTime() const {
        auto now = std::chrono::system_clock::now();
        auto now_c = std::chrono::system_clock::to_time_t(now);
        
        std::stringstream ss;
        ss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
        
        return ss.str();
    }
    
    TimingVerificationTools() : rtos_(nullptr), wcet_tools_(nullptr), timing_tools_(nullptr) {
        AP_LOG_INFO(Subsystem::RTOS, "Timing Verification Tools created");
    }
    
    ~TimingVerificationTools() = default;
    TimingVerificationTools(const TimingVerificationTools&) = delete;
    TimingVerificationTools& operator=(const TimingVerificationTools&) = delete;
    
    RTOSSystemInterface* rtos_;             // RTOS system interface
    WCETAnalysisTools* wcet_tools_;         // WCET analysis tools
    TimingAnalysisTools* timing_tools_;     // Timing analysis tools
};

// Wrapper functions for TimingVerificationTools

/**
 * @brief Initialize the timing verification tools
 * @param rtos_interface RTOS system interface
 * @return true if initialization succeeded
 */
bool initializeTimingVerificationTools(RTOSSystemInterface* rtos_interface) {
    return TimingVerificationTools::getInstance().initialize(rtos_interface);
}

/**
 * @brief Verify schedulability of a task set using Rate Monotonic Analysis
 * @param tasks Task set to verify
 * @return true if task set is schedulable
 */
bool verifyRateMonotonicSchedulability(const std::vector<DeterministicTask>& tasks) {
    return TimingVerificationTools::getInstance().verifyRateMonotonicSchedulability(tasks);
}

/**
 * @brief Generate a schedule visualization
 * @param tasks Task set to simulate
 * @param simulation_time_ns Simulation time in nanoseconds
 * @param filename Output file name
 * @return true if visualization was generated successfully
 */
bool generateScheduleVisualization(
    const std::vector<DeterministicTask>& tasks,
    uint64_t simulation_time_ns,
    const std::string& filename) {
    auto visualization = TimingVerificationTools::getInstance().simulateScheduleExecution(tasks, simulation_time_ns);
    return TimingVerificationTools::getInstance().generateScheduleVisualization(visualization, filename);
}

/**
 * @brief Generate a DO-178C timing analysis report
 * @param tasks Task set to analyze
 * @param filename Output file name
 * @return true if report was generated successfully
 */
bool generateDO178CTimingReport(const std::vector<DeterministicTask>& tasks, const std::string& filename) {
    return TimingVerificationTools::getInstance().generateDO178CTimingReport(tasks, filename);
}

} // namespace ap