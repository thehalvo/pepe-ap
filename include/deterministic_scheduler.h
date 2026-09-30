#ifndef AP_DETERMINISTIC_SCHEDULER_H
#define AP_DETERMINISTIC_SCHEDULER_H

#include "rtos_integration_specification.h"
#include "reliability_compliance_validator.h"
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <memory>
#include <mutex>

namespace ap {

/**
 * @brief Scheduling Algorithm Type
 * 
 * Defines different scheduling algorithms for deterministic execution
 */
enum class SchedulingAlgorithm {
    RATE_MONOTONIC,      // Rate Monotonic Scheduling (RMS)
    DEADLINE_MONOTONIC,  // Deadline Monotonic Scheduling (DMS)
    EARLIEST_DEADLINE_FIRST, // Earliest Deadline First (EDF)
    FIXED_PRIORITY,      // Fixed Priority Scheduling
    CYCLIC_EXECUTIVE     // Cyclic Executive/Time-Triggered
};

/**
 * @brief Timing Constraint Type
 * 
 * Defines different types of timing constraints
 */
enum class TimingConstraintType {
    DEADLINE,            // Hard deadline
    PERIOD,              // Period constraint
    WCET,                // Worst-case execution time
    JITTER,              // Maximum allowed jitter
    RESPONSE_TIME,       // End-to-end response time
    OFFSET               // Phase offset for time-triggered tasks
};

/**
 * @brief Timing Constraint
 * 
 * Represents a timing constraint for a task
 */
struct DeterministicTimingConstraint {
    TimingConstraintType type;      // Type of constraint
    double value_ns;                // Value in nanoseconds
    double tolerance_ns;            // Allowed tolerance in nanoseconds
    bool is_hard_constraint;        // True if this is a hard constraint
};

/**
 * @brief Deterministic Task
 * 
 * Represents a task with deterministic timing requirements
 */
struct DeterministicTask {
    std::string name;                  // Task name
    RTOSPriority priority;             // RTOS priority
    RTOSTimingCategory timing_category; // Timing category
    uint32_t period_ns;                // Period in nanoseconds
    uint32_t deadline_ns;              // Deadline in nanoseconds
    uint32_t wcet_ns;                  // Worst-case execution time in nanoseconds
    uint32_t offset_ns;                // Offset/phase in nanoseconds
    bool is_periodic;                  // True if task is periodic
    uint32_t max_jitter_ns;            // Maximum allowed jitter in nanoseconds
    bool is_preemptible;               // True if task can be preempted
    std::map<TimingConstraintType, DeterministicTimingConstraint> constraints; // Timing constraints
    DesignAssuranceLevel dal;     // Development assurance level
};

/**
 * @brief Task Execution Statistics
 * 
 * Contains execution statistics for a task
 */
struct TaskExecutionStats {
    uint64_t total_executions;            // Total number of executions
    uint64_t deadline_misses;             // Number of deadline misses
    uint32_t max_execution_time_ns;       // Maximum observed execution time
    uint32_t min_execution_time_ns;       // Minimum observed execution time
    uint32_t avg_execution_time_ns;       // Average execution time
    uint32_t max_response_time_ns;        // Maximum observed response time
    uint32_t max_jitter_ns;               // Maximum observed jitter
    uint64_t total_preemptions;           // Total number of preemptions
    uint64_t total_blocking_time_ns;      // Total time blocked by higher priority tasks
    std::vector<uint32_t> execution_times; // History of execution times
    bool schedulability_validated;        // Whether schedulability has been validated
};

/**
 * @brief Schedule Analysis Result
 * 
 * Result of a schedulability analysis
 */
struct ScheduleAnalysisResult {
    bool is_schedulable;                  // True if task set is schedulable
    double cpu_utilization;               // CPU utilization (0.0-1.0)
    std::map<std::string, bool> task_schedulability; // Schedulability per task
    std::map<std::string, double> task_utilization;  // Utilization per task
    std::map<std::string, uint32_t> worst_case_response_times; // WCRT per task
    std::vector<std::string> unschedulable_tasks; // List of unschedulable tasks
    std::string analysis_method;          // Analysis method used
    std::string limitation_factor;        // Factor limiting schedulability
};

/**
 * @brief Schedule Visualization
 * 
 * Visualization of the schedule for reporting
 */
struct ScheduleVisualization {
    uint64_t start_time_ns;               // Start time of visualization
    uint64_t end_time_ns;                 // End time of visualization
    std::map<std::string, std::vector<std::pair<uint64_t, uint64_t>>> task_executions; // Task execution intervals
    std::vector<std::pair<std::string, uint64_t>> events; // Schedule events with timestamps
};

/**
 * @brief Deterministic Scheduler Interface
 * 
 * Interface for different deterministic scheduling algorithms
 */
class DeterministicSchedulerInterface {
public:
    virtual ~DeterministicSchedulerInterface() = default;
    
    /**
     * @brief Initialize the scheduler
     * @param rtos_interface RTOS system interface
     * @return true if initialization succeeded
     */
    virtual bool initialize(RTOSSystemInterface* rtos_interface) = 0;
    
    /**
     * @brief Add a task to the scheduler
     * @param task Task configuration
     * @return true if task was added successfully
     */
    virtual bool addTask(const DeterministicTask& task) = 0;
    
    /**
     * @brief Remove a task from the scheduler
     * @param task_name Task name
     * @return true if task was removed successfully
     */
    virtual bool removeTask(const std::string& task_name) = 0;
    
    /**
     * @brief Check if the task set is schedulable
     * @return Schedule analysis result
     */
    virtual ScheduleAnalysisResult analyzeSchedulability() = 0;
    
    /**
     * @brief Start the scheduler
     * @return true if scheduler was started successfully
     */
    virtual bool startScheduler() = 0;
    
    /**
     * @brief Stop the scheduler
     * @return true if scheduler was stopped successfully
     */
    virtual bool stopScheduler() = 0;
    
    /**
     * @brief Get task execution statistics
     * @param task_name Task name
     * @return Task execution statistics
     */
    virtual TaskExecutionStats getTaskStats(const std::string& task_name) const = 0;
    
    /**
     * @brief Get scheduler utilization
     * @return CPU utilization (0.0-1.0)
     */
    virtual double getUtilization() const = 0;
    
    /**
     * @brief Generate schedule visualization
     * @param duration_ns Duration to visualize in nanoseconds
     * @return Schedule visualization
     */
    virtual ScheduleVisualization visualizeSchedule(uint64_t duration_ns) = 0;
    
    /**
     * @brief Get scheduler name
     * @return Scheduler name
     */
    virtual std::string getName() const = 0;
    
    /**
     * @brief Get scheduler description
     * @return Scheduler description
     */
    virtual std::string getDescription() const = 0;
};

/**
 * @brief Rate Monotonic Scheduler
 * 
 * Implements Rate Monotonic Scheduling algorithm
 */
class RateMonotonicScheduler : public DeterministicSchedulerInterface {
public:
    /**
     * @brief Constructor
     */
    RateMonotonicScheduler();
    
    /**
     * @brief Destructor
     */
    ~RateMonotonicScheduler() override = default;
    
    /**
     * @brief Initialize the scheduler
     * @param rtos_interface RTOS system interface
     * @return true if initialization succeeded
     */
    bool initialize(RTOSSystemInterface* rtos_interface) override;
    
    /**
     * @brief Add a task to the scheduler
     * @param task Task configuration
     * @return true if task was added successfully
     */
    bool addTask(const DeterministicTask& task) override;
    
    /**
     * @brief Remove a task from the scheduler
     * @param task_name Task name
     * @return true if task was removed successfully
     */
    bool removeTask(const std::string& task_name) override;
    
    /**
     * @brief Check if the task set is schedulable
     * @return Schedule analysis result
     */
    ScheduleAnalysisResult analyzeSchedulability() override;
    
    /**
     * @brief Start the scheduler
     * @return true if scheduler was started successfully
     */
    bool startScheduler() override;
    
    /**
     * @brief Stop the scheduler
     * @return true if scheduler was stopped successfully
     */
    bool stopScheduler() override;
    
    /**
     * @brief Get task execution statistics
     * @param task_name Task name
     * @return Task execution statistics
     */
    TaskExecutionStats getTaskStats(const std::string& task_name) const override;
    
    /**
     * @brief Get scheduler utilization
     * @return CPU utilization (0.0-1.0)
     */
    double getUtilization() const override;
    
    /**
     * @brief Generate schedule visualization
     * @param duration_ns Duration to visualize in nanoseconds
     * @return Schedule visualization
     */
    ScheduleVisualization visualizeSchedule(uint64_t duration_ns) override;
    
    /**
     * @brief Get scheduler name
     * @return Scheduler name
     */
    std::string getName() const override;
    
    /**
     * @brief Get scheduler description
     * @return Scheduler description
     */
    std::string getDescription() const override;

private:
    /**
     * @brief Calculate worst-case response time for a task
     * @param task_name Task name
     * @return Worst-case response time in nanoseconds
     */
    uint32_t calculateWorstCaseResponseTime(const std::string& task_name) const;
    
    /**
     * @brief Check Liu & Layland utilization bound
     * @return true if utilization is within bounds
     */
    bool checkUtilizationBound() const;
    
    /**
     * @brief Create task wrapper for RTOS
     * @param task_name Task name
     * @return Task function
     */
    std::function<void()> createTaskWrapper(const std::string& task_name);

    RTOSSystemInterface* rtos_;                        // RTOS system interface
    std::map<std::string, DeterministicTask> tasks_;   // Tasks managed by scheduler
    std::map<std::string, TaskExecutionStats> stats_;  // Task execution statistics
    mutable std::mutex stats_mutex_;                    // Mutex for statistics
    bool running_;                                     // Whether scheduler is running
};

/**
 * @brief Deadline Monotonic Scheduler
 * 
 * Implements Deadline Monotonic Scheduling algorithm
 */
class DeadlineMonotonicScheduler : public DeterministicSchedulerInterface {
    // Implementation similar to RateMonotonicScheduler
};

/**
 * @brief Earliest Deadline First Scheduler
 * 
 * Implements Earliest Deadline First scheduling algorithm
 */
class EarliestDeadlineFirstScheduler : public DeterministicSchedulerInterface {
    // Implementation similar to RateMonotonicScheduler
};

/**
 * @brief Cyclic Executive Scheduler
 * 
 * Implements a time-triggered cyclic executive
 */
class CyclicExecutiveScheduler : public DeterministicSchedulerInterface {
    // Implementation similar to RateMonotonicScheduler
};

/**
 * @brief Priority Inheritance Protocol
 * 
 * Implements priority inheritance to prevent priority inversion
 */
class PriorityInheritanceProtocol {
public:
    /**
     * @brief Constructor
     * @param rtos_interface RTOS system interface
     */
    explicit PriorityInheritanceProtocol(RTOSSystemInterface* rtos_interface);
    
    /**
     * @brief Create a mutex with priority inheritance
     * @param name Mutex name
     * @return true if mutex was created successfully
     */
    bool createMutex(const std::string& name);
    
    /**
     * @brief Take a mutex with priority inheritance
     * @param name Mutex name
     * @param timeout_ms Timeout in milliseconds
     * @return true if mutex was taken successfully
     */
    bool takeMutex(const std::string& name, uint32_t timeout_ms);
    
    /**
     * @brief Give a mutex with priority inheritance
     * @param name Mutex name
     * @return true if mutex was given successfully
     */
    bool giveMutex(const std::string& name);
    
    /**
     * @brief Get the current owner of a mutex
     * @param name Mutex name
     * @return Owner task name or empty string if not owned
     */
    std::string getMutexOwner(const std::string& name) const;
    
    /**
     * @brief Get the priority ceiling of a mutex
     * @param name Mutex name
     * @return Priority ceiling
     */
    RTOSPriority getPriorityCeiling(const std::string& name) const;

private:
    RTOSSystemInterface* rtos_;                              // RTOS system interface
    std::map<std::string, RTOSPriority> mutex_ceilings_;     // Priority ceilings for mutexes
    std::map<std::string, std::string> mutex_owners_;        // Current owners of mutexes
    std::map<std::string, RTOSPriority> original_priorities_; // Original priorities of tasks
    mutable std::mutex mutex_;                               // Mutex for thread safety
};

/**
 * @brief Deterministic Scheduler Factory
 * 
 * Factory for creating deterministic schedulers
 */
class DeterministicSchedulerFactory {
public:
    /**
     * @brief Get singleton instance
     * @return DeterministicSchedulerFactory instance
     */
    static DeterministicSchedulerFactory& getInstance();
    
    /**
     * @brief Create a deterministic scheduler
     * @param algorithm Scheduling algorithm
     * @param rtos_interface RTOS system interface
     * @return Deterministic scheduler interface
     */
    std::unique_ptr<DeterministicSchedulerInterface> createScheduler(
        SchedulingAlgorithm algorithm, 
        RTOSSystemInterface* rtos_interface);
        
    /**
     * @brief Get a priority inheritance protocol
     * @param rtos_interface RTOS system interface
     * @return Priority inheritance protocol
     */
    std::unique_ptr<PriorityInheritanceProtocol> createPriorityInheritanceProtocol(
        RTOSSystemInterface* rtos_interface);

private:
    DeterministicSchedulerFactory() = default;
    ~DeterministicSchedulerFactory() = default;
    DeterministicSchedulerFactory(const DeterministicSchedulerFactory&) = delete;
    DeterministicSchedulerFactory& operator=(const DeterministicSchedulerFactory&) = delete;
};

/**
 * @brief Deterministic Scheduling Manager
 * 
 * Manages deterministic scheduling for the autopilot system
 */
class DeterministicSchedulingManager {
public:
    /**
     * @brief Get singleton instance
     * @return DeterministicSchedulingManager instance
     */
    static DeterministicSchedulingManager& getInstance();
    
    /**
     * @brief Initialize the manager
     * @param rtos_interface RTOS system interface
     * @param algorithm Scheduling algorithm
     * @return true if initialization succeeded
     */
    bool initialize(RTOSSystemInterface* rtos_interface, SchedulingAlgorithm algorithm);
    
    /**
     * @brief Configure the task set for the autopilot system
     * @return true if tasks were configured successfully
     */
    bool configureTasks();
    
    /**
     * @brief Create autopilot tasks in the RTOS
     * @return true if tasks were created successfully
     */
    bool createAutopilotTasks();
    
    /**
     * @brief Analyze schedulability of the autopilot task set
     * @return Schedule analysis result
     */
    ScheduleAnalysisResult analyzeAutopilotSchedulability();
    
    /**
     * @brief Generate a deterministic scheduling report
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateSchedulingReport(const std::string& filename);
    
    /**
     * @brief Check if the scheduling meets DO-178C requirements
     * @return true if scheduling meets DO-178C requirements
     */
    bool checkDO178CCompliance();
    
    /**
     * @brief Get the scheduler interface
     * @return Deterministic scheduler interface
     */
    DeterministicSchedulerInterface* getScheduler();
    
    /**
     * @brief Get the priority inheritance protocol
     * @return Priority inheritance protocol
     */
    PriorityInheritanceProtocol* getPriorityInheritanceProtocol();

private:
    DeterministicSchedulingManager();
    ~DeterministicSchedulingManager() = default;
    DeterministicSchedulingManager(const DeterministicSchedulingManager&) = delete;
    DeterministicSchedulingManager& operator=(const DeterministicSchedulingManager&) = delete;
    
    /**
     * @brief Create FCC tasks
     */
    void createFCCTasks();
    
    /**
     * @brief Create sensor tasks
     */
    void createSensorTasks();
    
    /**
     * @brief Create protection tasks
     */
    void createProtectionTasks();
    
    /**
     * @brief Create mode management tasks
     */
    void createModeManagementTasks();
    
    /**
     * @brief Create monitoring tasks
     */
    void createMonitoringTasks();
    
    /**
     * @brief Create background tasks
     */
    void createBackgroundTasks();
    
    RTOSSystemInterface* rtos_;                        // RTOS system interface
    std::unique_ptr<DeterministicSchedulerInterface> scheduler_; // Deterministic scheduler
    std::unique_ptr<PriorityInheritanceProtocol> priority_inheritance_; // Priority inheritance protocol
    std::vector<DeterministicTask> task_configs_;      // Task configurations
};

} // namespace ap

#endif // AP_DETERMINISTIC_SCHEDULER_H
