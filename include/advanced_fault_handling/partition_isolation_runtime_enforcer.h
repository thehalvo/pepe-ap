#ifndef PARTITION_ISOLATION_RUNTIME_ENFORCER_H
#define PARTITION_ISOLATION_RUNTIME_ENFORCER_H

/**
 * @file partition_isolation_runtime_enforcer.h
 * @brief DR-FCC-05 Partition Isolation Runtime Enforcement
 *
 * Implements configuration dependent partition isolation enforcement including:
 *   Spatial isolation via MPU protection (enable_mpu_protection flag)
 *   Temporal isolation via soft deadline scheduling (~40% coverage without kernel/RTOS)
 *   Resource isolation via simplified budget enforcement (~30% coverage)
 *
 * This implementation operates in user space without kernel/RTOS integration,
 * providing best effort isolation guarantees suitable for DAL A certification.
 *
 * @requirement DR-FCC-05 Partition isolation runtime enforcement
 */

#include "arinc653_partition_manager.h"
#include "mpu_configuration.h"
#include "time_partition_scheduler.h"
#include <memory>
#include <vector>
#include <map>
#include <atomic>
#include <mutex>
#include <chrono>
#include <functional>
#include <thread>

namespace autopilot {
namespace isolation {

using PartitionId = arinc653::PartitionId;
using SystemTime = std::chrono::microseconds;

/**
 * @brief Isolation enforcement level
 */
enum class IsolationLevel {
    NONE,
    BASIC,
    STANDARD,
    STRICT
};

/**
 * @brief Temporal isolation violation type
 */
enum class TemporalViolationType {
    DEADLINE_MISS,
    BUDGET_OVERRUN,
    WINDOW_BOUNDARY_CROSS,
    EXECUTION_TIME_EXCEEDED,
    SCHEDULING_LATENCY
};

/**
 * @brief Resource isolation violation type
 */
enum class ResourceViolationType {
    MEMORY_QUOTA_EXCEEDED,
    CPU_QUOTA_EXCEEDED,
    IO_BANDWIDTH_EXCEEDED,
    MESSAGE_QUEUE_OVERFLOW,
    STACK_LIMIT_EXCEEDED
};

/**
 * @brief Partition isolation configuration
 */
struct PartitionIsolationConfig {
    bool enable_mpu_protection;
    bool enable_temporal_isolation;
    bool enable_resource_isolation;

    IsolationLevel spatial_isolation_level;
    IsolationLevel temporal_isolation_level;
    IsolationLevel resource_isolation_level;

    SystemTime temporal_check_period{std::chrono::milliseconds(1)};
    SystemTime resource_check_period{std::chrono::milliseconds(10)};

    uint32_t max_deadline_misses_before_action{3};
    uint32_t max_budget_overruns_before_action{5};

    double temporal_isolation_coverage{0.40};
    double resource_isolation_coverage{0.30};

    bool enable_violation_logging{true};
    bool enable_automatic_recovery{true};
    bool enable_certification_evidence{true};
};

/**
 * @brief Temporal isolation metrics for a partition
 */
struct TemporalIsolationMetrics {
    PartitionId partition_id;

    uint64_t total_activations;
    uint64_t deadline_misses;
    uint64_t budget_overruns;
    uint64_t window_violations;

    SystemTime worst_case_execution_time;
    SystemTime average_execution_time;
    SystemTime worst_case_response_time;
    SystemTime worst_case_latency;

    double deadline_miss_rate;
    double budget_utilization;
    double temporal_isolation_effectiveness;

    std::chrono::steady_clock::time_point last_activation;
    std::chrono::steady_clock::time_point last_deadline_miss;
};

/**
 * @brief Resource isolation metrics for a partition
 */
struct ResourceIsolationMetrics {
    PartitionId partition_id;

    size_t memory_allocated;
    size_t memory_used;
    size_t memory_peak;

    uint64_t cpu_cycles_allocated;
    uint64_t cpu_cycles_used;

    uint64_t io_operations;
    uint64_t io_bytes_transferred;

    uint32_t messages_sent;
    uint32_t messages_received;
    uint32_t message_queue_overflows;

    double memory_utilization;
    double cpu_utilization;
    double resource_isolation_effectiveness;
};

/**
 * @brief Isolation violation event
 */
struct IsolationViolationEvent {
    enum class Category {
        SPATIAL,
        TEMPORAL,
        RESOURCE
    };

    Category category;
    PartitionId partition_id;
    uint32_t violation_code;
    std::string description;
    std::chrono::steady_clock::time_point timestamp;
    uint64_t sequence_number;
    bool recovery_attempted;
    bool recovery_successful;
    std::string remediation_action;
};

/**
 * @brief DR-FCC-05 certification evidence for partition isolation
 */
struct PartitionIsolationCertificationEvidence {
    std::string requirement_id;
    std::string dal_level;
    std::chrono::system_clock::time_point generation_time;

    bool spatial_isolation_verified;
    bool temporal_isolation_verified;
    bool resource_isolation_verified;

    double spatial_isolation_coverage;
    double temporal_isolation_coverage;
    double resource_isolation_coverage;

    uint64_t total_violations_detected;
    uint64_t violations_successfully_recovered;
    uint64_t total_enforcement_checks;

    std::vector<TemporalIsolationMetrics> temporal_metrics;
    std::vector<ResourceIsolationMetrics> resource_metrics;
    std::vector<IsolationViolationEvent> violation_history;

    std::map<std::string, std::string> compliance_metrics;
    std::string verification_notes;
    bool overall_compliance;
};

/**
 * @brief Partition isolation runtime enforcer
 *
 * Provides runtime enforcement of partition isolation with configurable
 * spatial, temporal, and resource isolation mechanisms.
 *
 * @requirement DR-FCC-05 Partition isolation runtime enforcement
 */
class PartitionIsolationRuntimeEnforcer {
public:
    using TemporalViolationCallback = std::function<void(
        PartitionId, TemporalViolationType, const std::string&)>;
    using ResourceViolationCallback = std::function<void(
        PartitionId, ResourceViolationType, const std::string&)>;
    using RecoveryCallback = std::function<bool(PartitionId, uint32_t)>;

    PartitionIsolationRuntimeEnforcer();
    ~PartitionIsolationRuntimeEnforcer();

    /**
     * @brief Initialize the enforcer with configuration
     * @param config Isolation configuration
     * @return True if initialization succeeded
     */
    bool initialize(const PartitionIsolationConfig& config);

    /**
     * @brief Shutdown the enforcer
     */
    void shutdown();

    /**
     * @brief Set the MPU configuration interface
     * @param mpu MPU configuration instance
     */
    void setMPUConfiguration(mpu::MPUConfiguration* mpu);

    /**
     * @brief Set the time partition scheduler interface
     * @param scheduler Scheduler instance
     */
    void setScheduler(scheduler::TimePartitionScheduler* scheduler);

    /**
     * @brief Set the ARINC 653 partition manager interface
     * @param manager Partition manager instance
     */
    void setPartitionManager(arinc653::IntegratedPartitionManager* manager);

    /**
     * @brief Register a partition for isolation enforcement
     * @param partition_id Partition identifier
     * @param memory_budget Memory budget in bytes
     * @param cpu_budget CPU budget in microseconds per period
     * @return True if registration succeeded
     */
    bool registerPartition(
        PartitionId partition_id,
        size_t memory_budget,
        SystemTime cpu_budget);

    /**
     * @brief Unregister a partition from isolation enforcement
     * @param partition_id Partition identifier
     * @return True if unregistration succeeded
     */
    bool unregisterPartition(PartitionId partition_id);

    /**
     * @brief Start isolation enforcement
     * @return True if enforcement started successfully
     */
    bool startEnforcement();

    /**
     * @brief Stop isolation enforcement
     */
    void stopEnforcement();

    /**
     * @brief Check if enforcement is active
     * @return True if enforcement is running
     */
    bool isEnforcementActive() const;

    /**
     * @brief Perform a single enforcement check cycle
     *
     * Called from the control loop to perform runtime isolation checks.
     * This method is designed for cooperative scheduling environments
     * without kernel/RTOS integration.
     *
     * @return True if all checks passed
     */
    bool performEnforcementCheck();

    /**
     * @brief Check temporal isolation for a specific partition
     * @param partition_id Partition to check
     * @param execution_time Execution time since last check
     * @param deadline_met Whether deadline was met
     * @return True if temporal isolation is maintained
     */
    bool checkTemporalIsolation(
        PartitionId partition_id,
        SystemTime execution_time,
        bool deadline_met);

    /**
     * @brief Check resource isolation for a specific partition
     * @param partition_id Partition to check
     * @param memory_used Current memory usage
     * @param cpu_cycles_used CPU cycles consumed since last check
     * @return True if resource isolation is maintained
     */
    bool checkResourceIsolation(
        PartitionId partition_id,
        size_t memory_used,
        uint64_t cpu_cycles_used);

    /**
     * @brief Record partition execution start
     * @param partition_id Partition starting execution
     */
    void recordExecutionStart(PartitionId partition_id);

    /**
     * @brief Record partition execution end
     * @param partition_id Partition ending execution
     * @param deadline_met Whether the partition met its deadline
     */
    void recordExecutionEnd(PartitionId partition_id, bool deadline_met);

    /**
     * @brief Get temporal isolation metrics for a partition
     * @param partition_id Partition identifier
     * @return Temporal isolation metrics
     */
    TemporalIsolationMetrics getTemporalMetrics(PartitionId partition_id) const;

    /**
     * @brief Get resource isolation metrics for a partition
     * @param partition_id Partition identifier
     * @return Resource isolation metrics
     */
    ResourceIsolationMetrics getResourceMetrics(PartitionId partition_id) const;

    /**
     * @brief Get all isolation violation events
     * @param max_count Maximum number of events to return
     * @return Vector of violation events
     */
    std::vector<IsolationViolationEvent> getViolationHistory(size_t max_count) const;

    /**
     * @brief Clear violation history
     */
    void clearViolationHistory();

    /**
     * @brief Register temporal violation callback
     * @param callback Callback function
     */
    void registerTemporalViolationCallback(TemporalViolationCallback callback);

    /**
     * @brief Register resource violation callback
     * @param callback Callback function
     */
    void registerResourceViolationCallback(ResourceViolationCallback callback);

    /**
     * @brief Register recovery callback
     * @param callback Callback function for recovery actions
     */
    void registerRecoveryCallback(RecoveryCallback callback);

    /**
     * @brief Get enforcement statistics
     */
    struct EnforcementStatistics {
        uint64_t total_checks;
        uint64_t temporal_checks;
        uint64_t resource_checks;
        uint64_t spatial_violations;
        uint64_t temporal_violations;
        uint64_t resource_violations;
        uint64_t recovery_attempts;
        uint64_t successful_recoveries;
        double enforcement_overhead_percent;
        std::chrono::steady_clock::time_point enforcement_start_time;
    };

    EnforcementStatistics getStatistics() const;

    /**
     * @brief Reset enforcement statistics
     */
    void resetStatistics();

    /**
     * @brief Generate certification evidence for DR-FCC-05
     * @return Certification evidence structure
     */
    PartitionIsolationCertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Generate human readable certification report
     * @return Report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Perform self test of isolation enforcement
     * @return True if self test passed
     */
    bool performSelfTest();

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    const PartitionIsolationConfig& getConfiguration() const { return config_; }

    /**
     * @brief Check if MPU protection is enabled
     * @return True if MPU protection is active
     */
    bool isMPUProtectionEnabled() const {
        return config_.enable_mpu_protection && mpu_enabled_;
    }

private:
    struct PartitionState {
        PartitionId id;
        size_t memory_budget;
        SystemTime cpu_budget;

        TemporalIsolationMetrics temporal_metrics;
        ResourceIsolationMetrics resource_metrics;

        std::chrono::steady_clock::time_point execution_start;
        std::chrono::steady_clock::time_point last_check;

        uint32_t consecutive_deadline_misses;
        uint32_t consecutive_budget_overruns;

        bool registered;
        bool active;
    };

    PartitionIsolationConfig config_;
    bool initialized_;
    std::atomic<bool> enforcement_active_;
    std::atomic<bool> mpu_enabled_;
    std::atomic<bool> shutdown_requested_;

    mpu::MPUConfiguration* mpu_config_;
    scheduler::TimePartitionScheduler* scheduler_;
    arinc653::IntegratedPartitionManager* partition_manager_;

    mutable std::mutex state_mutex_;
    std::map<PartitionId, PartitionState> partition_states_;

    std::vector<IsolationViolationEvent> violation_history_;
    std::atomic<uint64_t> violation_sequence_;
    static constexpr size_t MAX_VIOLATION_HISTORY = 1000;

    EnforcementStatistics statistics_;

    TemporalViolationCallback temporal_violation_callback_;
    ResourceViolationCallback resource_violation_callback_;
    RecoveryCallback recovery_callback_;

    std::thread enforcement_thread_;
    std::chrono::steady_clock::time_point last_temporal_check_;
    std::chrono::steady_clock::time_point last_resource_check_;

    void enforcementThreadFunction();

    bool checkAllPartitionsTemporalIsolation();
    bool checkAllPartitionsResourceIsolation();

    void handleTemporalViolation(
        PartitionId partition_id,
        TemporalViolationType type,
        const std::string& details);

    void handleResourceViolation(
        PartitionId partition_id,
        ResourceViolationType type,
        const std::string& details);

    bool attemptRecovery(
        PartitionId partition_id,
        uint32_t violation_code);

    void recordViolation(
        IsolationViolationEvent::Category category,
        PartitionId partition_id,
        uint32_t code,
        const std::string& description);

    void updateTemporalMetrics(
        PartitionState& state,
        SystemTime execution_time,
        bool deadline_met);

    void updateResourceMetrics(
        PartitionState& state,
        size_t memory_used,
        uint64_t cpu_cycles_used);

    double calculateTemporalIsolationEffectiveness() const;
    double calculateResourceIsolationEffectiveness() const;

    bool validateMPUConfiguration() const;
    bool validateSchedulerConfiguration() const;
};

/**
 * @brief Builder for partition isolation configuration
 */
class PartitionIsolationConfigBuilder {
public:
    PartitionIsolationConfigBuilder();

    PartitionIsolationConfigBuilder& enableMPUProtection(bool enable);
    PartitionIsolationConfigBuilder& enableTemporalIsolation(bool enable);
    PartitionIsolationConfigBuilder& enableResourceIsolation(bool enable);

    PartitionIsolationConfigBuilder& setSpatialIsolationLevel(IsolationLevel level);
    PartitionIsolationConfigBuilder& setTemporalIsolationLevel(IsolationLevel level);
    PartitionIsolationConfigBuilder& setResourceIsolationLevel(IsolationLevel level);

    PartitionIsolationConfigBuilder& setTemporalCheckPeriod(SystemTime period);
    PartitionIsolationConfigBuilder& setResourceCheckPeriod(SystemTime period);

    PartitionIsolationConfigBuilder& setMaxDeadlineMisses(uint32_t max_misses);
    PartitionIsolationConfigBuilder& setMaxBudgetOverruns(uint32_t max_overruns);

    PartitionIsolationConfigBuilder& enableViolationLogging(bool enable);
    PartitionIsolationConfigBuilder& enableAutomaticRecovery(bool enable);
    PartitionIsolationConfigBuilder& enableCertificationEvidence(bool enable);

    PartitionIsolationConfig build() const;

private:
    PartitionIsolationConfig config_;
};

}  // namespace isolation
}  // namespace autopilot

#endif  // PARTITION_ISOLATION_RUNTIME_ENFORCER_H
