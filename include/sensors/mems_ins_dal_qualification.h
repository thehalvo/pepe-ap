#ifndef MEMS_INS_DAL_QUALIFICATION_H
#define MEMS_INS_DAL_QUALIFICATION_H

#include "ins_sensor_interface.h"
#include "../ap_types.h"
#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>

namespace autopilot {
namespace sensors {

/**
 * @brief Sensor navigation role classification
 *
 * Defines the role a sensor plays in the navigation system to enforce
 * appropriate DAL qualification boundaries.
 *
 * @requirement [FR-SIF-04] At least two independent probes or validated alternative sources
 *              for each critical sensor type for DAL A applications
 * @requirement [SR-SIF-01] Software reading safety critical sensor data shall meet
 *              at least DO-178C DAL B
 * @requirement [SR-SIF-02] Software shall meet DO-178C DAL A for advanced corrections
 *              or functions with direct effect on safety
 */
enum class SensorNavigationRole {
    PRIMARY_NAVIGATION = 0,       // Primary source for flight control decisions
    SECONDARY_NAVIGATION = 1,     // Backup source when primary fails
    BACKUP_REFERENCE = 2,         // Tertiary backup for degraded mode
    MONITORING_ONLY = 3,          // Cross check and anomaly detection only
    NON_CRITICAL = 4              // Non safety critical applications
};

/**
 * @brief INS grade classification based on performance characteristics
 *
 * Maps sensor technology to performance grade for DAL qualification
 */
enum class INSGrade {
    NAVIGATION_GRADE = 0,         // RLG/FOG: gyro drift < 0.01 deg/hr, suitable for DAL A primary
    TACTICAL_GRADE = 1,           // High end MEMS: gyro drift < 1 deg/hr, suitable for DAL B
    INDUSTRIAL_GRADE = 2,         // Standard MEMS: gyro drift < 10 deg/hr, suitable for DAL C/D
    CONSUMER_GRADE = 3            // Low cost MEMS: gyro drift > 10 deg/hr, DAL E only
};

/**
 * @brief DAL qualification status for an INS sensor
 */
struct INSDALQualificationStatus {
    INSSensorType sensor_type;
    INSGrade sensor_grade;
    ap::DAL maximum_allowed_dal;
    ap::DAL current_assigned_dal;
    SensorNavigationRole allowed_role;
    SensorNavigationRole current_role;
    bool qualification_valid;
    std::string qualification_restriction_reason;

    struct PerformanceLimits {
        double max_gyro_drift_deg_per_hr;
        double max_accel_bias_mg;
        double max_position_drift_m_per_hr;
        double max_heading_drift_deg_per_hr;
        double min_alignment_accuracy_deg;
    } performance_limits;

    struct ComplianceStatus {
        bool meets_dal_a_requirements;
        bool meets_dal_b_requirements;
        bool meets_primary_nav_requirements;
        bool meets_backup_nav_requirements;
        std::vector<std::string> compliance_gaps;
    } compliance;

    std::chrono::steady_clock::time_point last_validation_time;
};

/**
 * @brief INS selection request for DAL qualification validation
 */
struct INSSelectionRequest {
    INSSensorType sensor_type;
    ap::DAL required_dal;
    SensorNavigationRole intended_role;
    std::string application_context;
    bool allow_degraded_operation;
};

/**
 * @brief INS selection result with qualification details
 */
struct INSSelectionResult {
    bool selection_approved;
    INSSensorType approved_sensor_type;
    INSGrade sensor_grade;
    ap::DAL assigned_dal;
    SensorNavigationRole assigned_role;
    std::string rejection_reason;
    std::vector<std::string> recommendations;

    struct AlternativeOptions {
        std::vector<INSSensorType> suitable_alternatives;
        INSSensorType recommended_alternative;
        std::string alternative_rationale;
    } alternatives;
};

/**
 * @brief Configuration for DAL qualification boundaries
 */
struct DALQualificationConfig {
    bool strict_enforcement;               // Reject any non compliant selection
    bool allow_backup_role_downgrade;      // Allow MEMS for backup if primary is RLG/FOG
    bool require_dual_redundancy_dal_a;    // Require two DAL A qualified units
    bool log_qualification_decisions;      // Log all qualification decisions
    double performance_margin_factor;      // Safety margin for performance limits (1.0 = no margin)

    struct MEMSRestrictions {
        bool allow_primary_navigation;     // Should be false for safety
        bool allow_secondary_navigation;   // Conditional based on primary type
        bool allow_backup_reference;       // Generally allowed
        ap::DAL maximum_allowed_dal;       // Maximum DAL for MEMS (typically DAL C)
    } mems_restrictions;

    struct HighGradeRequirements {
        ap::DAL minimum_dal_for_primary;   // DAL A typically
        double max_gyro_drift_for_dal_a;   // deg/hr
        double max_accel_bias_for_dal_a;   // mg
    } high_grade_requirements;
};

/**
 * @brief MEMS INS DAL Qualification Boundary Validator
 *
 * Enforces that MEMS sensors are only used in appropriate DAL contexts,
 * preventing MEMS from being selected for DAL A safety critical primary
 * navigation applications. Implements DO-178C DAL qualification boundaries
 * per ARP4754A system safety assessment guidelines.
 *
 * @requirement [SR-FCC-01] Dual redundant configuration for DAL A/B allocations
 * @requirement [DR-FCC-01] Software commanding primary flight controls meets DO-178C DAL A/B
 * @requirement [SR-SIF-02] DAL A for functions with direct effect on safety
 */
class MEMSINSDALQualificationValidator {
public:
    MEMSINSDALQualificationValidator();
    explicit MEMSINSDALQualificationValidator(const DALQualificationConfig& config);
    ~MEMSINSDALQualificationValidator() = default;

    /**
     * @brief Validate an INS sensor selection against DAL qualification boundaries
     *
     * @param request The INS selection request to validate
     * @return INSSelectionResult with approval status and details
     */
    INSSelectionResult validateSelection(const INSSelectionRequest& request) const;

    /**
     * @brief Get qualification status for a specific sensor type
     *
     * @param sensor_type The INS sensor type to check
     * @param intended_dal The intended DAL for the application
     * @return INSDALQualificationStatus with full qualification details
     */
    INSDALQualificationStatus getQualificationStatus(
        INSSensorType sensor_type,
        ap::DAL intended_dal) const;

    /**
     * @brief Check if a sensor type is qualified for a specific DAL
     *
     * @param sensor_type The INS sensor type
     * @param required_dal The required DAL level
     * @return true if sensor is qualified for the DAL
     */
    bool isSensorQualifiedForDAL(INSSensorType sensor_type, ap::DAL required_dal) const;

    /**
     * @brief Check if a sensor type can serve as primary navigation source
     *
     * @param sensor_type The INS sensor type
     * @param required_dal The required DAL for primary navigation
     * @return true if sensor can be used for primary navigation
     */
    bool canServePrimaryNavigation(INSSensorType sensor_type, ap::DAL required_dal) const;

    /**
     * @brief Check if MEMS can be used as backup given the primary INS type
     *
     * @param primary_type The primary INS sensor type
     * @param backup_dal The required DAL for the backup role
     * @return true if MEMS backup is acceptable
     */
    bool canMEMSServeBackup(INSSensorType primary_type, ap::DAL backup_dal) const;

    /**
     * @brief Get the maximum allowed DAL for a sensor type
     *
     * @param sensor_type The INS sensor type
     * @return Maximum allowed DAL level
     */
    ap::DAL getMaximumAllowedDAL(INSSensorType sensor_type) const;

    /**
     * @brief Get the allowed navigation role for a sensor type at a given DAL
     *
     * @param sensor_type The INS sensor type
     * @param required_dal The required DAL level
     * @return Maximum allowed navigation role
     */
    SensorNavigationRole getAllowedNavigationRole(
        INSSensorType sensor_type,
        ap::DAL required_dal) const;

    /**
     * @brief Classify INS sensor type to grade
     *
     * @param sensor_type The INS sensor type
     * @return INS grade classification
     */
    INSGrade classifySensorGrade(INSSensorType sensor_type) const;

    /**
     * @brief Get performance limits for an INS grade
     *
     * @param grade The INS grade
     * @return Performance limits structure
     */
    INSDALQualificationStatus::PerformanceLimits getPerformanceLimits(INSGrade grade) const;

    /**
     * @brief Validate sensor performance against DAL requirements
     *
     * @param sensor_type The INS sensor type
     * @param measured_drift Measured gyro drift in deg/hr
     * @param measured_bias Measured accelerometer bias in mg
     * @param required_dal Required DAL level
     * @return true if performance meets DAL requirements
     */
    bool validatePerformanceForDAL(
        INSSensorType sensor_type,
        double measured_drift,
        double measured_bias,
        ap::DAL required_dal) const;

    /**
     * @brief Get suitable sensor types for a given DAL and role
     *
     * @param required_dal Required DAL level
     * @param required_role Required navigation role
     * @return Vector of suitable sensor types
     */
    std::vector<INSSensorType> getSuitableSensorTypes(
        ap::DAL required_dal,
        SensorNavigationRole required_role) const;

    /**
     * @brief Generate compliance report for sensor configuration
     *
     * @param sensors Vector of sensor types in the configuration
     * @param roles Corresponding roles for each sensor
     * @param required_dal System level required DAL
     * @return Compliance report string
     */
    std::string generateComplianceReport(
        const std::vector<INSSensorType>& sensors,
        const std::vector<SensorNavigationRole>& roles,
        ap::DAL required_dal) const;

    /**
     * @brief Register a callback for qualification violation events
     *
     * @param callback Function to call when a qualification violation is detected
     */
    void registerViolationCallback(
        std::function<void(const INSSelectionRequest&, const std::string&)> callback);

    /**
     * @brief Get current configuration
     * @return Current DAL qualification configuration
     */
    const DALQualificationConfig& getConfiguration() const { return config_; }

    /**
     * @brief Update configuration
     * @param config New configuration to apply
     */
    void setConfiguration(const DALQualificationConfig& config);

    static constexpr double MEMS_MAX_DRIFT_RATE_DEG_PER_HR = 10.0;
    static constexpr double MEMS_MAX_BIAS_MG = 50.0;
    static constexpr double NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR = 0.01;
    static constexpr double TACTICAL_GRADE_MAX_DRIFT_DEG_PER_HR = 1.0;
    static constexpr double INDUSTRIAL_GRADE_MAX_DRIFT_DEG_PER_HR = 10.0;

private:
    DALQualificationConfig config_;
    std::vector<std::function<void(const INSSelectionRequest&, const std::string&)>>
        violation_callbacks_;
    mutable std::mutex callback_mutex_;

    void initializeDefaultConfig();
    void notifyViolation(const INSSelectionRequest& request, const std::string& reason) const;
    std::string dalToString(ap::DAL dal) const;
    std::string sensorTypeToString(INSSensorType type) const;
    std::string roleToString(SensorNavigationRole role) const;
    std::string gradeToString(INSGrade grade) const;
};

/**
 * @brief Factory for creating DAL qualified INS sensor configurations
 *
 * Provides pre configured sensor setups that meet specific DAL requirements
 * with appropriate redundancy and role assignments.
 */
class DALQualifiedINSFactory {
public:
    struct INSSensorConfiguration {
        INSSensorType sensor_type;
        SensorNavigationRole role;
        std::string unit_id;
        ap::DAL assigned_dal;
    };

    struct SystemConfiguration {
        std::vector<INSSensorConfiguration> sensors;
        ap::DAL system_dal;
        bool meets_redundancy_requirements;
        std::string configuration_rationale;
    };

    /**
     * @brief Create DAL A qualified primary navigation configuration
     *
     * Uses high grade INS (RLG/FOG) for primary with appropriate redundancy
     * @return System configuration meeting DAL A requirements
     */
    static SystemConfiguration createDALAConfiguration();

    /**
     * @brief Create DAL B qualified configuration
     *
     * Allows high grade INS for primary with MEMS backup if appropriate
     * @return System configuration meeting DAL B requirements
     */
    static SystemConfiguration createDALBConfiguration();

    /**
     * @brief Create configuration with MEMS as backup only
     *
     * MEMS restricted to backup/monitoring role
     * @return System configuration with MEMS in backup role
     */
    static SystemConfiguration createMEMSBackupConfiguration();

    /**
     * @brief Create high availability configuration
     *
     * Triple modular redundancy with mixed sensor grades
     * @return High availability system configuration
     */
    static SystemConfiguration createHighAvailabilityConfiguration();

    /**
     * @brief Validate a custom configuration against DAL requirements
     *
     * @param config The configuration to validate
     * @param validator The qualification validator to use
     * @return true if configuration meets stated DAL requirements
     */
    static bool validateConfiguration(
        const SystemConfiguration& config,
        const MEMSINSDALQualificationValidator& validator);
};

/**
 * @brief Runtime INS DAL qualification enforcer
 *
 * Monitors sensor selection at runtime and blocks invalid DAL assignments.
 * Integrates with the sensor selection process to enforce qualification
 * boundaries before sensors are activated for safety critical functions.
 *
 * @requirement [SR-FCC-03] Detect input data discrepancies within 100 ms
 * @requirement [SR-FCC-04] Automatically switch to fallback mode when sensor discrepancies detected
 */
class INSDALQualificationEnforcer {
public:
    struct EnforcementEvent {
        std::chrono::steady_clock::time_point timestamp;
        INSSensorType attempted_sensor;
        ap::DAL attempted_dal;
        SensorNavigationRole attempted_role;
        bool was_blocked;
        std::string enforcement_action;
        std::string rationale;
    };

    struct EnforcementStatistics {
        uint32_t total_requests;
        uint32_t approved_requests;
        uint32_t blocked_requests;
        uint32_t mems_primary_blocked;
        uint32_t dal_downgrade_applied;
        std::chrono::steady_clock::time_point first_event_time;
        std::chrono::steady_clock::time_point last_event_time;
    };

    INSDALQualificationEnforcer();
    explicit INSDALQualificationEnforcer(
        std::shared_ptr<MEMSINSDALQualificationValidator> validator);
    ~INSDALQualificationEnforcer() = default;

    /**
     * @brief Request approval for sensor activation with specified DAL/role
     *
     * @param sensor_type The sensor type to activate
     * @param requested_dal The requested DAL level
     * @param requested_role The requested navigation role
     * @param application Application context for logging
     * @return INSSelectionResult with approval or rejection details
     */
    INSSelectionResult requestSensorActivation(
        INSSensorType sensor_type,
        ap::DAL requested_dal,
        SensorNavigationRole requested_role,
        const std::string& application);

    /**
     * @brief Get enforcement event history
     * @return Vector of enforcement events
     */
    std::vector<EnforcementEvent> getEventHistory() const;

    /**
     * @brief Get enforcement statistics
     * @return Current enforcement statistics
     */
    EnforcementStatistics getStatistics() const;

    /**
     * @brief Clear event history and reset statistics
     */
    void resetHistory();

    /**
     * @brief Check if a sensor is currently blocked from a role
     *
     * @param sensor_type The sensor type
     * @param role The navigation role
     * @return true if sensor is blocked from the role
     */
    bool isSensorBlocked(INSSensorType sensor_type, SensorNavigationRole role) const;

    /**
     * @brief Register callback for enforcement events
     *
     * @param callback Function called when enforcement action occurs
     */
    void registerEnforcementCallback(
        std::function<void(const EnforcementEvent&)> callback);

    /**
     * @brief Generate DO-178C compliance evidence report
     * @return Compliance evidence report string
     */
    std::string generateComplianceEvidence() const;

private:
    std::shared_ptr<MEMSINSDALQualificationValidator> validator_;
    std::vector<EnforcementEvent> event_history_;
    EnforcementStatistics statistics_;
    std::vector<std::function<void(const EnforcementEvent&)>> enforcement_callbacks_;
    mutable std::mutex history_mutex_;
    mutable std::mutex callback_mutex_;

    void recordEvent(const EnforcementEvent& event);
    void notifyEnforcement(const EnforcementEvent& event);
};

} // namespace sensors
} // namespace autopilot

#endif // MEMS_INS_DAL_QUALIFICATION_H
