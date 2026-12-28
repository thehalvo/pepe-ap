#ifndef AP_AUTOPILOT_RTOS_SCHEDULER_H
#define AP_AUTOPILOT_RTOS_SCHEDULER_H

/**
 * @file autopilot_rtos_scheduler.h
 * @brief RTOS Scheduling Framework for Pepe Autopilot
 *
 * This header defines the RTOS scheduling framework that implements DR-AFDM-03:
 * "RTOS scheduling framework relies on external RTOS provision"
 *
 * The framework implements scheduling algorithms and task definitions, while
 * delegating actual preemption, context switching, interrupt handling, and
 * real time enforcement to an external RTOSSystemInterface that must be
 * provided by the target platform.
 *
 * @section delegation External RTOS Delegation (DR-AFDM-03)
 *
 * The AutopilotRTOSScheduler and RateMonotonicScheduler classes implement:
 *   - Task definition and configuration
 *   - Scheduling algorithm logic (RMS priorities, utilization analysis)
 *   - Schedulability analysis (Liu/Layland bound, WCRT calculation)
 *   - Task execution statistics and monitoring
 *
 * The following capabilities are DELEGATED to RTOSSystemInterface:
 *   - Preemption enforcement via RTOSTaskInterface priority management
 *   - Context switching via RTOS kernel scheduler
 *   - Interrupt handling via RTOSInterruptInterface
 *   - Real time tick generation via RTOSTimeInterface
 *   - Memory protection via RTOS memory management
 *   - Timing enforcement via hardware timer interrupts
 *
 * @section compliance DO-178C Compliance
 *
 * This framework supports the following requirements:
 *   - DR-AFDM-03: Software partitioning per ARINC 653 if on IMA
 *   - DR-AFDM-04: Deterministic scheduling for mode management tasks
 *   - DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   - PR-FCC-01: 20ms FCC iteration cycle time
 *   - PR-FCC-05: Maximum 70% CPU utilization at peak demand
 *
 * @section rtos_requirements External RTOS Requirements
 *
 * The external RTOS must provide:
 *   - Fixed priority preemptive scheduling
 *   - Configurable tick frequency (minimum 1000 Hz recommended)
 *   - Task creation/deletion with configurable stack sizes
 *   - Periodic task support with delay until tick
 *   - Priority inheritance for mutex operations
 *   - DO-178C certification artifacts (DAL A/B as required)
 */

#include "rtos_integration_specification.h"
#include "deterministic_scheduler.h"
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <chrono>
#include <optional>
#include <utility>

namespace ap {

/**
 * @brief Task function signature for autopilot tasks
 *
 * The task function is called by the scheduler wrapper each period.
 * It should complete within the specified WCET to avoid deadline misses.
 */
using AutopilotTaskFunction = std::function<void()>;

/**
 * @brief Task registration status
 */
enum class TaskRegistrationStatus {
    SUCCESS,
    ALREADY_EXISTS,
    INVALID_PARAMETERS,
    RTOS_NOT_INITIALIZED,
    SCHEDULABILITY_VIOLATION,
    TASK_SET_ALREADY_CREATED
};

/**
 * @brief Scheduler compliance status
 */
struct SchedulerComplianceStatus {
    bool dr_afdm_03_compliant;              // ARINC 653 partitioning if on IMA
    bool dr_afdm_04_compliant;              // Deterministic scheduling
    bool dr_fcc_04_compliant;               // Deterministic RT with WCET analysis
    bool pr_fcc_01_compliant;               // 20ms cycle time achievable
    bool pr_fcc_05_compliant;               // Under 70% CPU utilization
    double current_utilization;              // Current CPU utilization
    double maximum_allowed_utilization;      // Maximum allowed utilization (0.70)
    uint32_t fastest_task_period_ms;         // Fastest task period in ms
    uint32_t required_cycle_time_ms;         // Required cycle time (20ms)
    std::string rtos_name;                   // External RTOS name
    std::string rtos_version;                // External RTOS version
    RTOSCertificationLevel rtos_certification; // RTOS certification level
    std::vector<std::string> compliance_notes; // Additional compliance notes
};

/**
 * @brief RTOS delegation verification result
 *
 * Documents which RTOS capabilities are verified as available
 * for DR-AFDM-03 compliance evidence
 */
struct RTOSDelegationVerification {
    bool has_task_interface;                 // RTOSTaskInterface available
    bool has_time_interface;                 // RTOSTimeInterface available
    bool has_interrupt_interface;            // RTOSInterruptInterface available
    bool has_memory_interface;               // RTOSMemoryInterface available
    bool has_semaphore_interface;            // RTOSSemaphoreInterface available
    bool has_mutex_interface;                // RTOSMutexInterface available
    bool has_queue_interface;                // RTOSQueueInterface available
    bool has_event_interface;                // RTOSEventGroupInterface available
    bool supports_preemption;                // Preemptive scheduling supported
    bool supports_priority_inheritance;      // Priority inheritance supported
    bool supports_deadline_monitoring;       // Deadline monitoring supported
    bool all_required_interfaces_present;    // All required interfaces verified
    std::vector<std::string> missing_interfaces; // List of missing interfaces
};

/**
 * @brief AutopilotRTOSScheduler class
 *
 * Implements scheduling algorithms and task definitions for the autopilot system.
 * Actual real time enforcement is delegated to an external RTOSSystemInterface.
 *
 * This class satisfies DR-AFDM-03 by defining the scheduling policy while
 * relying on the external RTOS for preemption, context switching, interrupt
 * handling, and timing enforcement.
 *
 * @section usage Usage Example
 *
 * @code
 * // Obtain external RTOS interface (platform specific)
 * RTOSSystemInterface* rtos = createPlatformRTOS();
 *
 * // Initialize scheduler with external RTOS
 * AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
 * scheduler.initialize(rtos);
 *
 * // Verify RTOS delegation
 * RTOSDelegationVerification verification = scheduler.verifyRTOSDelegation();
 * assert(verification.all_required_interfaces_present);
 *
 * // Configure tasks
 * scheduler.configureTasks();
 *
 * // Verify compliance
 * SchedulerComplianceStatus compliance = scheduler.checkComplianceStatus();
 * assert(compliance.dr_afdm_03_compliant);
 *
 * // Create tasks in RTOS (delegated to external RTOS)
 * scheduler.createRTOSTasks();
 *
 * // Start external RTOS scheduler
 * rtos->startScheduler();
 * @endcode
 */
class AutopilotRTOSScheduler {
public:
    static constexpr uint32_t STALL_EXECUTION_BUDGET_MS = 4;

    /**
     * @brief Get singleton instance
     * @return AutopilotRTOSScheduler instance
     */
    static AutopilotRTOSScheduler& getInstance();

    /**
     * @brief Initialize with external RTOS interface
     *
     * The RTOS interface must be provided externally as required by DR-AFDM-03.
     * This scheduler does not implement RTOS functionality directly.
     *
     * @param rtos_interface External RTOS system interface (must not be null)
     * @return true if initialization succeeded
     */
    bool initialize(RTOSSystemInterface* rtos_interface, bool require_partitioning = false);

    /**
     * @brief Configure autopilot task set
     *
     * Creates task configurations based on timing requirements:
     *   - FCC tasks: 50Hz (20ms period) per PR-FCC-01
     *   - Sensor tasks: 40Hz (25ms period) per PR-SIF-01
     *   - Protection tasks: 20Hz (50ms period)
     *   - Mode management: 10Hz (100ms period) per DR-AFDM-04
     *   - Monitoring: 5Hz (200ms period)
     *
     * @return true if configuration succeeded
     */
    bool configureTasks();

    /**
     * @brief Create tasks in the external RTOS
     *
     * Delegates task creation to the external RTOSSystemInterface.
     * The actual task execution, preemption, and context switching
     * is handled by the external RTOS.
     *
     * @return true if all tasks were created successfully
     */
    bool createRTOSTasks();
    void stopTasks();
    bool areTasksRunning() const noexcept;

    /**
     * @brief Verify external RTOS delegation (DR-AFDM-03)
     *
     * Verifies that all required RTOS interfaces are available
     * for preemption, context switching, interrupt handling,
     * and real time enforcement.
     *
     * @return Delegation verification result
     */
    RTOSDelegationVerification verifyRTOSDelegation() const;

    /**
     * @brief Check compliance status
     *
     * Verifies compliance with scheduling related requirements:
     *   - DR-AFDM-03: External RTOS delegation
     *   - DR-AFDM-04: Deterministic scheduling
     *   - DR-FCC-04: Deterministic RT with WCET
     *   - PR-FCC-01: 20ms cycle time
     *   - PR-FCC-05: 70% max utilization
     *
     * @return Compliance status with detailed verification results
     */
    SchedulerComplianceStatus checkComplianceStatus() const;

    /**
     * @brief Register a task with the scheduler
     *
     * @param name Task name
     * @param priority Task priority
     * @param timing_category Timing category
     * @param period_ms Period in milliseconds
     * @param wcet_ms Worst case execution time in milliseconds
     * @param stack_size Stack size in bytes
     * @param task_function Task function to execute
     * @return Registration status
     */
    TaskRegistrationStatus registerTask(
        const std::string& name,
        RTOSPriority priority,
        RTOSTimingCategory timing_category,
        uint32_t period_ms,
        uint32_t wcet_ms,
        uint32_t stack_size,
        AutopilotTaskFunction task_function);

    // The optional acquisition time anchors the periodic fusion and control tasks.
    TaskRegistrationStatus registerTaskFunction(
        const std::string& name,
        AutopilotTaskFunction task_function,
        std::optional<std::chrono::steady_clock::time_point> first_acquisition = std::nullopt,
        const void* owner = nullptr);
    TaskRegistrationStatus registerTaskFunctions(
        const std::vector<std::pair<std::string, AutopilotTaskFunction>>& task_functions,
        std::optional<std::chrono::steady_clock::time_point> first_acquisition = std::nullopt,
        const void* owner = nullptr);

    bool unregisterTaskFunction(const std::string& name, const void* owner = nullptr);
    bool unregisterTaskFunctions(const std::vector<std::string>& names,
                                 const void* owner = nullptr);

    bool hasTaskFunction(const std::string& name) const;
    bool ownsTaskFunctions(std::initializer_list<const char*> names, const void* owner,
                           bool require_running) const;

    /**
     * @brief Unregister a task
     *
     * @param name Task name
     * @return true if task was unregistered
     */
    bool unregisterTask(const std::string& name);

    /**
     * @brief Analyze schedulability using Rate Monotonic Analysis
     *
     * Performs Liu/Layland utilization bound check and
     * worst case response time analysis.
     *
     * @return Schedule analysis result
     */
    ScheduleAnalysisResult analyzeSchedulability() const;

    /**
     * @brief Get current CPU utilization
     * @return Utilization as a fraction (0.0 to 1.0)
     */
    double getUtilization() const;

    /**
     * @brief Check if utilization is within PR-FCC-05 limit (70%)
     * @return true if utilization is acceptable
     */
    bool isUtilizationWithinLimit() const;

    /**
     * @brief Get the external RTOS interface
     * @return Pointer to RTOS interface or nullptr if not initialized
     */
    RTOSSystemInterface* getRTOSInterface() const;

    /**
     * @brief Get task configuration
     * @param name Task name
     * @return Task configuration or nullptr if not found
     */
    const RTOSTaskConfig* getTaskConfig(const std::string& name) const;

    /**
     * @brief Get all task configurations
     * @return Vector of task configurations
     */
    std::vector<RTOSTaskConfig> getAllTaskConfigs() const;

    struct TaskTimingCounts {
        uint64_t budget_overruns;
        uint64_t deadline_misses;
    };
    std::optional<TaskTimingCounts> getTaskTimingCounts(const std::string& name) const;

    /**
     * @brief Generate DO-178C compliance report for scheduling
     * @return Formatted compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Generate RTOS delegation evidence for DR-AFDM-03
     * @return Formatted delegation evidence string
     */
    std::string generateDelegationEvidence() const;

private:
    struct TaskBinding {
        TaskBinding(AutopilotTaskFunction task_callback, const void* task_owner)
            : callback(std::move(task_callback)), owner(task_owner) {}

        const AutopilotTaskFunction callback;
        const void* owner;
        std::atomic<bool> enabled{true};
        std::atomic<uint32_t> active_calls{0};
        std::atomic<uint64_t> budget_overruns{0};
        std::atomic<uint64_t> deadline_misses{0};
    };

    AutopilotRTOSScheduler();
    ~AutopilotRTOSScheduler() = default;
    AutopilotRTOSScheduler(const AutopilotRTOSScheduler&) = delete;
    AutopilotRTOSScheduler& operator=(const AutopilotRTOSScheduler&) = delete;

    void createFCCTasks();
    void createSensorTasks();
    void createProtectionTasks();
    void createModeManagementTasks();
    void createMonitoringTasks();
    void createBackgroundTasks();

    bool createRegisteredTasks(bool paired,
        std::optional<std::chrono::steady_clock::time_point> first_acquisition);
    void deleteCreatedTasks();
    void executeTask(const std::string& task_name,
                     const std::shared_ptr<TaskBinding>& binding,
                     RTOSTimeInterface* time_interface,
                     uint32_t release_tick,
                     uint32_t period_ms,
                     uint32_t execution_budget_ms);
    std::function<void()> createTaskWrapper(const RTOSTaskConfig& config,
                                            uint32_t epoch, bool coordinate_control);

    RTOSSystemInterface* rtos_;
    std::vector<RTOSTaskConfig> task_configs_;
    std::map<std::string, std::shared_ptr<TaskBinding>, std::less<>> task_functions_;
    std::optional<std::chrono::steady_clock::time_point> fusion_acquisition_;
    std::map<std::string, uint32_t> task_wcets_ms_;
    mutable std::mutex task_function_mutex_;
    std::condition_variable task_function_cv_;
    std::atomic<uint64_t> active_task_call_count_{0};
    std::vector<std::string> created_task_names_;
    std::atomic<bool> tasks_running_{false};
    enum class TaskSetState { OPEN, CREATING, CANCELLING, ACTIVE, STOPPING, DELETE_FAILED };
    TaskSetState task_set_state_{TaskSetState::OPEN};
    bool initialized_;
    bool tasks_configured_;
    bool require_partitioning_{false};

    static constexpr double MAX_CPU_UTILIZATION = 0.70;
    static constexpr uint32_t FCC_CYCLE_TIME_MS = 20;
};

/**
 * @brief Get the AutopilotRTOSScheduler instance
 * @return AutopilotRTOSScheduler singleton instance
 */
AutopilotRTOSScheduler& getAutopilotRTOSScheduler();

/**
 * @brief Verify RTOS delegation for DR-AFDM-03 compliance
 *
 * Convenience function to verify that the external RTOS
 * provides all required interfaces.
 *
 * @param rtos_interface External RTOS interface to verify
 * @return Delegation verification result
 */
RTOSDelegationVerification verifyRTOSDelegation(RTOSSystemInterface* rtos_interface);

/**
 * @brief Check if external RTOS meets certification requirements
 *
 * @param rtos_interface External RTOS interface
 * @param required_dal Required development assurance level
 * @return true if RTOS certification meets or exceeds requirement
 */
bool checkRTOSCertification(RTOSSystemInterface* rtos_interface, DesignAssuranceLevel required_dal);

} // namespace ap

#endif // AP_AUTOPILOT_RTOS_SCHEDULER_H
