#ifndef FEP_DEGRADED_MODE_CONTROLLER_H
#define FEP_DEGRADED_MODE_CONTROLLER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "certification.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Requirement traceability for SR-FEP-06
 *
 * SR-FEP-06: The system shall maintain protection capability in the presence of
 * single sensor failures.
 *
 * This implementation provides:
 * - Explicit degraded-mode logic for envelope protection
 * - Graceful continuation using remaining healthy sensors
 * - Automatic sensor selection based on validity
 * - DO-178C DAL A compliant implementation with full test coverage
 */

/**
 * @brief Sensor type enumeration for FEP critical sensors
 */
enum class FEPSensorType {
    AIRSPEED_PRIMARY,
    AIRSPEED_SECONDARY,
    AIRSPEED_STANDBY,
    AOA_PRIMARY,
    AOA_SECONDARY,
    AOA_TERTIARY,
    AOA_COMPUTED,
    BANK_ANGLE_PRIMARY,      // From AHRS channel A
    BANK_ANGLE_SECONDARY,    // From AHRS channel B
    PITCH_ANGLE_PRIMARY,
    PITCH_ANGLE_SECONDARY,
    LOAD_FACTOR_PRIMARY,
    LOAD_FACTOR_SECONDARY
};

/**
 * @brief Degraded mode severity levels
 */
enum class DegradedModeSeverity {
    NORMAL,             // All sensors operational
    MINOR,              // Single non-critical sensor failed, full protection available
    MODERATE,           // Single critical sensor failed, protection available with backup
    SEVERE,             // Multiple sensors failed, protection degraded
    CRITICAL            // Insufficient sensors for safe protection
};

/**
 * @brief Individual sensor health status for FEP
 */
struct FEPSensorHealth {
    FEPSensorType sensor_type;
    bool is_valid = true;               // Sensor currently providing valid data
    bool is_primary = false;            // Is this the primary sensor for its type
    bool is_in_use = false;             // Currently being used for protection
    double last_valid_value = 0.0;      // Last known good value
    double current_value = 0.0;         // Current sensor value (may be invalid)
    double confidence = 1.0;            // Confidence in the value (0.0-1.0)
    std::chrono::steady_clock::time_point last_valid_time;
    std::chrono::steady_clock::time_point failure_time;
    std::string failure_reason;
    uint32_t consecutive_failures = 0;
    uint32_t total_failures = 0;
};

/**
 * @brief Degraded mode state for FEP protection
 */
struct FEPDegradedModeState {
    DegradedModeSeverity severity = DegradedModeSeverity::NORMAL;
    bool is_degraded = false;
    bool protection_available = true;
    bool crew_alert_required = false;

    // Per-parameter degradation status
    bool airspeed_degraded = false;
    bool aoa_degraded = false;
    bool bank_angle_degraded = false;
    bool pitch_angle_degraded = false;
    bool load_factor_degraded = false;

    // Active sensor sources
    FEPSensorType active_airspeed_source = FEPSensorType::AIRSPEED_PRIMARY;
    FEPSensorType active_aoa_source = FEPSensorType::AOA_PRIMARY;
    FEPSensorType active_bank_source = FEPSensorType::BANK_ANGLE_PRIMARY;
    FEPSensorType active_pitch_source = FEPSensorType::PITCH_ANGLE_PRIMARY;
    FEPSensorType active_load_factor_source = FEPSensorType::LOAD_FACTOR_PRIMARY;

    // Summary of failed sensors
    std::vector<FEPSensorType> failed_sensors;
    std::vector<FEPSensorType> degraded_sensors;

    // Timing for certification
    std::chrono::steady_clock::time_point degraded_mode_entry_time;
    std::chrono::milliseconds time_in_degraded_mode{0};

    std::string summary;
};

/**
 * @brief Fused sensor values for FEP protection
 *
 * Contains the best available values for each critical parameter,
 * taking into account sensor failures and degradation.
 */
struct FEPFusedSensorValues {
    // Airspeed
    double airspeed_kts = 0.0;
    double airspeed_confidence = 1.0;
    bool airspeed_valid = true;
    FEPSensorType airspeed_source = FEPSensorType::AIRSPEED_PRIMARY;

    // Angle of Attack
    double aoa_deg = 0.0;
    double aoa_confidence = 1.0;
    bool aoa_valid = true;
    FEPSensorType aoa_source = FEPSensorType::AOA_PRIMARY;

    // Bank Angle
    double bank_angle_deg = 0.0;
    double bank_angle_confidence = 1.0;
    bool bank_angle_valid = true;
    FEPSensorType bank_source = FEPSensorType::BANK_ANGLE_PRIMARY;

    // Pitch Angle
    double pitch_angle_deg = 0.0;
    double pitch_angle_confidence = 1.0;
    bool pitch_valid = true;
    FEPSensorType pitch_source = FEPSensorType::PITCH_ANGLE_PRIMARY;

    // Load Factor
    double load_factor_g = 1.0;
    double load_factor_confidence = 1.0;
    bool load_factor_valid = true;
    FEPSensorType load_factor_source = FEPSensorType::LOAD_FACTOR_PRIMARY;

    // Overall validity
    bool all_critical_valid = true;     // All critical sensors valid
    bool protection_feasible = true;    // Sufficient sensors for protection

    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Configuration for degraded mode operation
 */
struct FEPDegradedModeConfig {
    // Sensor failure detection
    std::chrono::milliseconds max_sensor_age{100};          // Max age before stale
    uint32_t failure_count_threshold = 3;                    // Failures before declaring fault
    double min_confidence_threshold = 0.5;                   // Min confidence for valid sensor

    // Protection continuity
    int min_airspeed_sensors = 1;                           // Min airspeed sensors for protection
    int min_aoa_sensors = 1;                                // Min AOA sensors for protection
    int min_attitude_sensors = 1;                           // Min attitude sensors for protection

    // Alert configuration
    bool alert_on_single_failure = true;                    // Alert crew on first failure
    bool alert_on_degraded_protection = true;               // Alert when protection degraded
    std::chrono::milliseconds alert_debounce_time{500};     // Debounce alerts

    // Backup sensor configuration
    bool enable_computed_aoa = true;                        // Allow computed AOA as backup
    bool enable_sensor_averaging = true;                    // Average redundant sensors
    double sensor_averaging_threshold = 5.0;                // Max diff for averaging (knots/deg)

    // Timing requirements
    std::chrono::milliseconds max_switchover_time{100};     // Max time to switch sources
    std::chrono::milliseconds max_degraded_detection_time{200}; // Max time to detect degraded mode
};

/**
 * @brief Statistics for degraded mode operation
 */
struct FEPDegradedModeStatistics {
    // Failure counts
    uint64_t total_sensor_failures = 0;
    uint64_t airspeed_failures = 0;
    uint64_t aoa_failures = 0;
    uint64_t bank_angle_failures = 0;

    // Degraded operation counts
    uint64_t degraded_mode_entries = 0;
    uint64_t protection_continuations = 0;
    uint64_t successful_failovers = 0;
    uint64_t failed_failovers = 0;

    // Timing statistics
    double avg_switchover_time_ms = 0.0;
    double max_switchover_time_ms = 0.0;
    double avg_time_in_degraded_mode_ms = 0.0;
    double max_time_in_degraded_mode_ms = 0.0;

    // Protection availability
    double protection_availability_percent = 100.0;
    uint64_t protection_loss_events = 0;
    std::chrono::milliseconds total_protection_loss_time{0};

    // Certification tracking
    uint64_t timing_violations = 0;
};

/**
 * @brief Callback types for degraded mode events
 */
using DegradedModeCallback = std::function<void(const FEPDegradedModeState&)>;
using SensorFailureCallback = std::function<void(FEPSensorType, const std::string&)>;
using ProtectionStatusCallback = std::function<void(bool protection_available, const std::string& reason)>;

/**
 * @brief FEP Degraded Mode Controller
 *
 * Manages sensor failure detection and graceful degradation for Flight Envelope
 * Protection. This controller ensures FEP continues to function with single
 * sensor failures by automatically switching to backup sensors and adjusting
 * protection confidence accordingly.
 *
 * @requirement [SR-FEP-06] Maintain protection capability with single sensor failures
 * @requirement [FR-SIF-06] Flag invalid or spurious sensor data
 * @requirement [FR-SIF-07] Trigger fallback data sources or pilot alerts
 * @dal A (catastrophic failure condition)
 */
class FEPDegradedModeController {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param degraded_config Degraded mode configuration
     */
    FEPDegradedModeController(const AircraftConfiguration& config,
                              const FEPDegradedModeConfig& degraded_config = FEPDegradedModeConfig());

    ~FEPDegradedModeController() = default;

    /**
     * @brief Initialize the degraded mode controller
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update sensor status from aircraft state
     *
     * Processes the SensorStatus from AircraftState and updates internal
     * sensor health tracking. Automatically handles failover when sensors
     * become invalid.
     *
     * @param state Current aircraft state including sensor status
     * @return Status code indicating success or failure
     */
    StatusCode updateSensorStatus(const AircraftState& state);

    /**
     * @brief Get fused sensor values for FEP protection
     *
     * Returns the best available values for all FEP-critical parameters,
     * taking into account sensor failures and degradation.
     *
     * @return Fused sensor values with confidence indicators
     */
    FEPFusedSensorValues getFusedSensorValues() const;

    /**
     * @brief Get current degraded mode state
     * @return Current degraded mode state
     */
    FEPDegradedModeState getDegradedModeState() const;

    /**
     * @brief Check if protection is currently available
     *
     * Returns true if sufficient sensors are operational to provide
     * envelope protection.
     *
     * @return True if protection is available
     */
    bool isProtectionAvailable() const;

    /**
     * @brief Check if operating in degraded mode
     * @return True if any sensor has failed but protection continues
     */
    bool isInDegradedMode() const;

    /**
     * @brief Get health status for a specific sensor
     * @param sensor_type Sensor type to query
     * @return Sensor health status
     */
    FEPSensorHealth getSensorHealth(FEPSensorType sensor_type) const;

    /**
     * @brief Get all sensor health statuses
     * @return Vector of all sensor health statuses
     */
    std::vector<FEPSensorHealth> getAllSensorHealth() const;

    /**
     * @brief Get degraded mode statistics
     * @return Statistics for certification
     */
    FEPDegradedModeStatistics getStatistics() const;

    /**
     * @brief Set callback for degraded mode state changes
     * @param callback Function called when degraded mode state changes
     */
    void setDegradedModeCallback(DegradedModeCallback callback);

    /**
     * @brief Set callback for sensor failures
     * @param callback Function called when a sensor fails
     */
    void setSensorFailureCallback(SensorFailureCallback callback);

    /**
     * @brief Set callback for protection status changes
     * @param callback Function called when protection availability changes
     */
    void setProtectionStatusCallback(ProtectionStatusCallback callback);

    /**
     * @brief Force a sensor failure for testing
     * @param sensor_type Sensor to fail
     * @param reason Reason for failure
     */
    void forceSensorFailure(FEPSensorType sensor_type, const std::string& reason);

    /**
     * @brief Restore a failed sensor for testing
     * @param sensor_type Sensor to restore
     * @return Status code indicating success
     */
    StatusCode restoreSensor(FEPSensorType sensor_type);

    /**
     * @brief Run built-in self-test
     * @return Status code indicating test result
     */
    StatusCode runSelfTest();

    /**
     * @brief Generate DO-178C certification report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check if timing requirements are met
     * @return True if all operations meet timing constraints
     */
    bool meetsTimingRequirements() const;

private:
    /**
     * @brief Update airspeed sensor health from state
     */
    void updateAirspeedSensorHealth(const AircraftState& state);

    /**
     * @brief Update AOA sensor health from state
     */
    void updateAOASensorHealth(const AircraftState& state);

    /**
     * @brief Update attitude sensor health from state
     */
    void updateAttitudeSensorHealth(const AircraftState& state);

    /**
     * @brief Select best available airspeed source
     */
    void selectBestAirspeedSource();

    /**
     * @brief Select best available AOA source
     */
    void selectBestAOASource();

    /**
     * @brief Select best available bank angle source
     */
    void selectBestBankAngleSource();

    /**
     * @brief Update degraded mode state
     */
    void updateDegradedModeState();

    /**
     * @brief Update fused sensor values
     */
    void updateFusedSensorValues(const AircraftState& state);

    /**
     * @brief Calculate degraded mode severity
     */
    DegradedModeSeverity calculateSeverity() const;

    /**
     * @brief Count valid sensors for a parameter type
     */
    int countValidSensors(const std::vector<FEPSensorType>& sensors) const;

    /**
     * @brief Mark sensor as failed
     */
    void markSensorFailed(FEPSensorType sensor_type, const std::string& reason);

    /**
     * @brief Update statistics after state change
     */
    void updateStatistics();

    /**
     * @brief Invoke callbacks for state changes
     */
    void invokeCallbacks();

    // Configuration
    AircraftConfiguration aircraft_config_;
    FEPDegradedModeConfig degraded_config_;

    // Sensor health tracking
    std::unordered_map<FEPSensorType, FEPSensorHealth> sensor_health_;

    // Current state
    FEPDegradedModeState degraded_state_;
    FEPFusedSensorValues fused_values_;
    bool protection_available_;

    // Previous state for change detection
    FEPDegradedModeState previous_state_;
    bool previous_protection_available_;

    // Statistics
    FEPDegradedModeStatistics statistics_;

    // Callbacks
    DegradedModeCallback degraded_mode_callback_;
    SensorFailureCallback sensor_failure_callback_;
    ProtectionStatusCallback protection_status_callback_;

    // Timing tracking
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_switchover_time_;
    std::atomic<uint64_t> timing_violations_{0};

    mutable std::mutex mutex_;
    mutable std::mutex stats_mutex_;
};

/**
 * @brief Get string representation of sensor type
 */
std::string sensorTypeToString(FEPSensorType type);

/**
 * @brief Get string representation of degraded mode severity
 */
std::string severityToString(DegradedModeSeverity severity);

/**
 * @brief Factory function to create degraded mode controller
 * @param config Aircraft configuration
 * @return Unique pointer to FEPDegradedModeController instance
 */
std::unique_ptr<FEPDegradedModeController> createDegradedModeController(
    const AircraftConfiguration& config);

} // namespace ap

// DO-178C requirement traceability annotations
AP_REQUIREMENT_TRACE("SR-FEP-06", "Maintain protection capability with single sensor failures");
AP_REQUIREMENT_TRACE("FR-SIF-06", "Flag invalid or spurious sensor data");
AP_REQUIREMENT_TRACE("FR-SIF-07", "Trigger fallback data sources or pilot alerts");
AP_REQUIREMENT_TRACE("SR-FEP-05", "System shall not produce false protection activations");
AP_REQUIREMENT_TRACE("PR-FEP-01", "200ms envelope exceedance detection and override");

#endif // FEP_DEGRADED_MODE_CONTROLLER_H
