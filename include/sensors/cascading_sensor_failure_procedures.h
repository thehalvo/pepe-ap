#ifndef CASCADING_SENSOR_FAILURE_PROCEDURES_H
#define CASCADING_SENSOR_FAILURE_PROCEDURES_H

#include "../ap_types.h"
#include "../sensor_redundancy.h"
#include "../sensor_fallback_manager.h"
#include "../analytical_redundancy_models.h"
#include "formal_data_source_switching.h"
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <unordered_map>
#include <memory>
#include <optional>

namespace ap {

/**
 * @brief Cascading sensor failure procedure definitions
 *
 * Implements explicit documented procedures for handling multiple simultaneous
 * sensor failures (2+ sensors) as required by SR-SIF-04 and SR-SIF-05.
 *
 * This module provides:
 *   1. Explicit fallback sequences for each sensor combination failure
 *   2. Priority ordering for data source selection during cascading failures
 *   3. Certification evidence generation for DO-178C DAL A compliance
 *   4. Timing guarantees per PR-SIF-05 (200ms fault detection)
 *
 * Reference Requirements:
 *   SR-SIF-04: Sensor interface software shall run built in self tests at power up
 *   SR-SIF-05: System shall perform periodic built in tests including reasonableness checks
 *   SR-SIF-06: System shall implement sensor voting logic for redundant sensor inputs
 *   FR-SIF-04: System shall provide at least two independent probes or validated
 *              alternative sources for each critical sensor type for DAL A applications
 *   FR-SIF-07: System shall trigger fallback data sources or pilot alerts when
 *              invalid sensor data is detected
 *
 * DAL: A (catastrophic failure condition)
 */

/**
 * @brief Sensor identifier for cascading failure procedures
 */
enum class SensorId {
    PRIMARY = 0,
    SECONDARY = 1,
    TERTIARY = 2,
    ANALYTICAL_MODEL = 3,
    CROSS_CHANNEL = 4,
    LAST_KNOWN_GOOD = 5,
    DEFAULT_SAFE = 6
};

/**
 * @brief Sensor type categories for failure procedures
 */
enum class CriticalSensorType {
    AOA,                    // Angle of Attack sensors
    AIRSPEED,              // Airspeed sensors (pitot static)
    ALTITUDE,              // Altitude sensors (static pressure)
    ATTITUDE,              // Attitude sensors (INS/AHRS)
    GPS_POSITION,          // GPS position sensors
    VERTICAL_SPEED,        // Vertical speed sensors
    HEADING                // Heading sensors (magnetometers)
};

/**
 * @brief Individual sensor failure state
 */
struct SensorFailureState {
    std::string sensor_id;
    SensorId sensor_role;
    CriticalSensorType sensor_type;
    bool is_failed;
    SensorFallbackManager::FailureMode failure_mode;
    std::chrono::steady_clock::time_point failure_time;
    double last_valid_value;
    double confidence_before_failure;
};

/**
 * @brief Failure combination pattern for matching
 */
struct FailureCombinationPattern {
    CriticalSensorType sensor_type;
    std::vector<SensorId> failed_sensors;
    std::string pattern_id;                    // Unique identifier for tracing
    std::string description;                   // Human readable description
    std::optional<SensorFallbackManager::FailureMode> required_failure_mode;
};

/**
 * @brief Explicit fallback procedure definition
 */
struct FallbackProcedure {
    std::string procedure_id;                  // Unique identifier (e.g., "AOA-P-FAIL-01")
    std::string requirement_trace;             // Traced requirements (e.g., "SR-SIF-04, FR-SIF-07")
    FailureCombinationPattern trigger_pattern; // When to activate this procedure

    // Ordered list of data sources to try (first available healthy source is used)
    std::vector<SensorId> fallback_sequence;

    // Procedure metadata
    std::string rationale;                     // Why this procedure is appropriate
    double max_execution_time_ms;              // Maximum time for procedure execution
    bool requires_pilot_notification;          // Whether crew alert is mandatory
    DesignAssuranceLevel dal_level;       // DAL for this procedure

    // Constraints
    double min_confidence_threshold;           // Minimum confidence for fallback data
    double max_time_on_analytical_ms;          // Max duration using analytical models
    bool allow_last_known_good;                // Whether frozen values are permitted
    double max_last_known_good_age_ms;         // Max age for frozen values
};

/**
 * @brief Procedure execution result
 */
struct ProcedureExecutionResult {
    std::string procedure_id;
    bool procedure_found;                      // Whether matching procedure exists
    bool execution_successful;                 // Whether procedure executed successfully
    SensorId selected_source;                  // Data source selected by procedure
    std::string selected_source_id;            // Specific sensor/model identifier
    double output_value;                       // Final output value
    double output_confidence;                  // Confidence in output value

    // Timing metrics for certification
    std::chrono::steady_clock::time_point execution_start;
    std::chrono::steady_clock::time_point execution_end;
    double execution_time_ms;
    bool met_timing_requirement;               // Within 200ms per PR-SIF-05

    // Crew notification
    bool pilot_notification_required;
    std::string notification_message;

    // Traceability
    std::string requirement_trace;
    std::vector<std::string> decision_rationale;
    std::vector<std::string> sources_attempted;
    std::vector<std::string> sources_rejected;
};

/**
 * @brief Configuration for cascading failure procedures
 */
struct CascadingFailureConfig {
    // Timing constraints per PR-SIF-05
    double max_procedure_execution_ms = 200.0;
    double max_source_switch_time_ms = 50.0;

    // Confidence thresholds
    double min_analytical_model_confidence = 0.6;
    double min_cross_channel_confidence = 0.8;
    double min_last_known_good_confidence = 0.4;

    // Age limits for stale data
    double max_last_known_good_age_ms = 5000.0;     // 5 seconds
    double max_analytical_model_duration_ms = 60000.0; // 1 minute

    // Notification settings
    bool always_notify_on_degradation = true;
    bool notify_on_analytical_fallback = true;
    bool notify_on_multiple_failures = true;

    // DAL A requirements
    bool enforce_dal_a_constraints = true;
    bool require_two_independent_sources = true;
};

/**
 * @brief Certification evidence for cascading failure handling
 */
struct CascadingFailureCertificationEvidence {
    // Summary statistics
    uint32_t total_procedure_executions;
    uint32_t successful_executions;
    uint32_t failed_executions;
    uint32_t timing_violations;

    // Worst case metrics
    double worst_case_execution_time_ms;
    double average_execution_time_ms;
    std::string worst_case_procedure_id;

    // Coverage metrics
    std::unordered_map<std::string, uint32_t> procedure_execution_counts;
    std::unordered_map<std::string, double> procedure_success_rates;

    // Requirement compliance
    bool sr_sif_04_compliant;     // Built in self test requirement
    bool sr_sif_05_compliant;     // Periodic BIT requirement
    bool sr_sif_06_compliant;     // Sensor voting requirement
    bool fr_sif_04_compliant;     // Dual redundancy requirement
    bool fr_sif_07_compliant;     // Fallback trigger requirement
    bool pr_sif_05_compliant;     // 200ms timing requirement

    std::chrono::system_clock::time_point report_generation_time;
};

/**
 * @brief Manages cascading sensor failure procedures
 *
 * Provides explicit documented procedures for handling multiple simultaneous
 * sensor failures, ensuring deterministic fallback behavior for certification.
 */
class CascadingSensorFailureProcedures {
public:
    CascadingSensorFailureProcedures();
    ~CascadingSensorFailureProcedures();

    /**
     * @brief Initialize with configuration and analytical models
     * @param config Configuration parameters
     * @param analytical_models Analytical redundancy models for fallback
     * @return Status code
     */
    StatusCode initialize(
        const CascadingFailureConfig& config,
        std::shared_ptr<AnalyticalRedundancyModels> analytical_models);

    /**
     * @brief Register all standard failure procedures
     *
     * Initializes the procedure database with all documented fallback
     * procedures for each sensor type and failure combination.
     *
     * @requirement [SR-SIF-04] Built in self test capability
     * @requirement [SR-SIF-05] Periodic reasonableness checks
     * @return Status code
     */
    StatusCode registerStandardProcedures();

    /**
     * @brief Register a custom fallback procedure
     * @param procedure Procedure definition
     * @return Status code
     */
    StatusCode registerProcedure(const FallbackProcedure& procedure);

    /**
     * @brief Execute cascading failure procedure for given sensor failures
     *
     * Main entry point for handling multiple sensor failures. Matches the
     * failure pattern to a documented procedure and executes it.
     *
     * @param sensor_type Type of sensor experiencing failures
     * @param failed_sensors List of failed sensor states
     * @param current_state Current aircraft state
     * @param sensor_data Available sensor data
     * @return Procedure execution result
     *
     * @requirement [FR-SIF-07] Trigger fallback data sources or pilot alerts
     * @requirement [PR-SIF-05] Flag invalid sensor data within 200ms
     */
    ProcedureExecutionResult executeProcedure(
        CriticalSensorType sensor_type,
        const std::vector<SensorFailureState>& failed_sensors,
        const AircraftState& current_state,
        const SensorData& sensor_data);

    /**
     * @brief Get the fallback procedure for a specific failure combination
     * @param sensor_type Type of sensor
     * @param failed_sensors Which sensors have failed
     * @return Matching procedure or nullptr if none found
     */
    const FallbackProcedure* getProcedureForFailure(
        CriticalSensorType sensor_type,
        const std::vector<SensorId>& failed_sensors) const;

    /**
     * @brief Get all registered procedures for a sensor type
     * @param sensor_type Type of sensor
     * @return Vector of procedures
     */
    std::vector<FallbackProcedure> getProceduresForSensorType(
        CriticalSensorType sensor_type) const;

    /**
     * @brief Update sensor failure state
     * @param sensor_id Sensor identifier
     * @param failure_state New failure state
     */
    void updateSensorFailureState(
        const std::string& sensor_id,
        const SensorFailureState& failure_state);

    /**
     * @brief Get current failure states for a sensor type
     * @param sensor_type Type of sensor
     * @return Vector of failure states
     */
    std::vector<SensorFailureState> getCurrentFailureStates(
        CriticalSensorType sensor_type) const;

    /**
     * @brief Check if cascading failure condition exists
     * @param sensor_type Type of sensor
     * @return True if 2+ sensors of this type have failed
     */
    bool isCascadingFailure(CriticalSensorType sensor_type) const;

    /**
     * @brief Get count of failed sensors for a type
     * @param sensor_type Type of sensor
     * @return Number of failed sensors
     */
    size_t getFailedSensorCount(CriticalSensorType sensor_type) const;

    /**
     * @brief Generate certification evidence report
     * @return Certification evidence structure
     */
    CascadingFailureCertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Export certification report to file
     * @param filename Output filename
     * @return Status code
     */
    StatusCode exportCertificationReport(const std::string& filename) const;

    /**
     * @brief Set callback for procedure execution events
     * @param callback Function called on procedure execution
     */
    void setProcedureExecutionCallback(
        std::function<void(const ProcedureExecutionResult&)> callback);

    /**
     * @brief Set callback for pilot notifications
     * @param callback Function called when pilot alert is required
     */
    void setPilotNotificationCallback(
        std::function<void(const std::string&, CriticalSensorType)> callback);

    /**
     * @brief Get timing metrics for certification
     * @return Map of metric names to values
     */
    std::unordered_map<std::string, double> getTimingMetrics() const;

    /**
     * @brief Validate all registered procedures for completeness
     * @return True if all required procedures are registered
     */
    bool validateProcedureCompleteness() const;

    /**
     * @brief Get procedure traceability matrix for certification
     * @return Map of requirement IDs to procedure IDs
     */
    std::unordered_map<std::string, std::vector<std::string>>
    getRequirementTraceabilityMatrix() const;

private:
    // Configuration
    CascadingFailureConfig config_;

    // Analytical models for fallback
    std::shared_ptr<AnalyticalRedundancyModels> analytical_models_;

    // Registered procedures indexed by pattern
    std::unordered_map<std::string, FallbackProcedure> procedures_;

    // Current sensor failure states
    std::unordered_map<std::string, SensorFailureState> sensor_failure_states_;
    std::unordered_map<CriticalSensorType, std::vector<std::string>>
        sensors_by_type_;

    // Execution history for certification
    std::vector<ProcedureExecutionResult> execution_history_;
    mutable std::mutex history_mutex_;

    // Callbacks
    std::function<void(const ProcedureExecutionResult&)> execution_callback_;
    std::function<void(const std::string&, CriticalSensorType)>
        pilot_notification_callback_;

    // Statistics
    uint32_t total_executions_;
    uint32_t successful_executions_;
    uint32_t timing_violations_;
    double worst_case_execution_ms_;
    double total_execution_time_ms_;

    // Internal initialization status
    bool initialized_;

    /**
     * @brief Generate pattern key for procedure lookup
     */
    std::string generatePatternKey(
        CriticalSensorType sensor_type,
        const std::vector<SensorId>& failed_sensors) const;

    const FallbackProcedure* getProcedureForFailure(
        CriticalSensorType sensor_type,
        const std::vector<SensorFailureState>& failed_sensors) const;

    /**
     * @brief Register AoA sensor failure procedures
     */
    void registerAoAFailureProcedures();

    /**
     * @brief Register airspeed sensor failure procedures
     */
    void registerAirspeedFailureProcedures();

    /**
     * @brief Register altitude sensor failure procedures
     */
    void registerAltitudeFailureProcedures();

    /**
     * @brief Register attitude sensor failure procedures
     */
    void registerAttitudeFailureProcedures();

    /**
     * @brief Execute fallback to specific source
     */
    bool executeFallbackToSource(
        SensorId source,
        CriticalSensorType sensor_type,
        const AircraftState& state,
        const SensorData& sensor_data,
        double& output_value,
        double& output_confidence,
        std::string& source_id);

    /**
     * @brief Get analytical model estimate for sensor type
     */
    bool getAnalyticalEstimate(
        CriticalSensorType sensor_type,
        const AircraftState& state,
        const SensorData& sensor_data,
        double& estimate,
        double& confidence);

    /**
     * @brief Generate pilot notification message
     */
    std::string generatePilotNotification(
        CriticalSensorType sensor_type,
        const std::vector<SensorFailureState>& failures,
        SensorId fallback_source) const;

    /**
     * @brief Update statistics after procedure execution
     */
    void updateStatistics(const ProcedureExecutionResult& result);

    /**
     * @brief Convert sensor type to string
     */
    static std::string sensorTypeToString(CriticalSensorType type);

    /**
     * @brief Convert sensor ID to string
     */
    static std::string sensorIdToString(SensorId id);
};

/**
 * @brief Helper class for generating AoA specific fallback procedures
 */
class AoACascadingFailureProcedureBuilder {
public:
    /**
     * @brief Build procedure for primary + secondary AoA failure
     * Fallback sequence: Tertiary -> Analytical Model -> Cross Channel
     */
    static FallbackProcedure buildPrimarySecondaryFailure();

    /**
     * @brief Build procedure for primary + tertiary AoA failure
     * Fallback sequence: Secondary -> Analytical Model -> Cross Channel
     */
    static FallbackProcedure buildPrimaryTertiaryFailure();

    /**
     * @brief Build procedure for secondary + tertiary AoA failure
     * Fallback sequence: Primary -> Analytical Model -> Cross Channel
     */
    static FallbackProcedure buildSecondaryTertiaryFailure();

    /**
     * @brief Build procedure for all three AoA sensors failed
     * Fallback sequence: Analytical Model -> Cross Channel -> Last Known Good
     */
    static FallbackProcedure buildAllSensorsFailure();

    /**
     * @brief Build procedure for primary failure with degraded secondary
     * Uses tertiary as primary, secondary with reduced weight
     */
    static FallbackProcedure buildPrimaryFailedSecondaryDegraded();
};

/**
 * @brief Helper class for generating airspeed specific fallback procedures
 */
class AirspeedCascadingFailureProcedureBuilder {
public:
    /**
     * @brief Build procedure for dual pitot failure
     * Fallback: Tertiary pitot -> GPS derived -> Analytical model
     */
    static FallbackProcedure buildDualPitotFailure();

    /**
     * @brief Build procedure for complete pitot static failure
     * Fallback: Standby instruments -> GPS derived -> Analytical
     */
    static FallbackProcedure buildCompletePitotStaticFailure();

    /**
     * @brief Build procedure for frozen pitot condition
     * Fallback: Other pitot sources -> Analytical with altitude rate
     */
    static FallbackProcedure buildFrozenPitotCondition();
};

} // namespace ap

#endif // CASCADING_SENSOR_FAILURE_PROCEDURES_H
