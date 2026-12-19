#ifndef AFDM_SENSOR_INPUT_VALIDATOR_H
#define AFDM_SENSOR_INPUT_VALIDATOR_H

#include "ap_types.h"
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Independent sensor input validation for Autopilot Flight Director Mode Manager
 *
 * Implements IR-AFDM-06: Independent cross-check and reasonableness validation of
 * sensor inputs within AFDM before using them for mode logic and flight director
 * guidance computations.
 *
 * This validator performs independent validation of the pre-fused AircraftState
 * data received from the sensor fusion subsystem. While the sensor fusion subsystem
 * performs primary validation and fusion, this validator provides an independent
 * cross-check layer within AFDM per DO-178C DAL B defense-in-depth requirements.
 *
 * Validation Categories:
 * - Range validation: Checks all critical parameters against physical limits
 * - Rate-of-change validation: Detects physically impossible rate changes
 * - Consistency cross-checks: Physics-based validation between related parameters
 * - Temporal continuity: Detects data freezing or discontinuities
 *
 * Timing Requirements:
 * - SR-FCC-03: Detect input data discrepancies within 100 ms
 * - PR-SIF-05: Flag invalid or spurious sensor data within 200 ms
 *
 * @requirement IR-AFDM-06 Receive aircraft state information from sensor fusion
 * @requirement SR-FCC-03 Detect input data discrepancies within 100 ms
 * @requirement SR-FCC-04 Switch to fallback mode or alert pilot on discrepancies
 * @requirement DR-SIF-01 Input data validation with range, rate, and cross-checks
 *
 * DAL: B (hazardous failure condition)
 */
class AFDMSensorInputValidator {
public:
    /**
     * @brief Validation result for a single parameter
     */
    struct ParameterValidationResult {
        bool valid{true};
        double value{0.0};
        double confidence{1.0};  // 0.0 to 1.0
        std::string failure_reason;
        std::chrono::steady_clock::time_point validation_time;
    };

    /**
     * @brief Validation failure type enumeration
     */
    enum class ValidationFailureType {
        NONE,
        RANGE_EXCEEDED,              // Value outside physical limits
        RATE_EXCEEDED,               // Rate of change physically impossible
        CONSISTENCY_FAILED,          // Cross-check between related parameters failed
        DATA_FROZEN,                 // Value not changing when expected
        DATA_DISCONTINUITY,          // Unexpected jump in value
        STALE_DATA,                  // Timestamp indicates data is too old
        PHYSICS_VIOLATION,           // Aerodynamic or physics relationship violated
        SENSOR_STATUS_INVALID        // Critical sensor sources are unavailable
    };

    /**
     * @brief Validation result structure for complete AircraftState validation
     *
     * @requirement SR-FCC-03 Detect input data discrepancies within 100 ms
     */
    struct ValidationResult {
        bool all_valid{true};                           // True if all checks passed
        bool critical_valid{true};                      // True if flight-critical parameters valid
        double overall_confidence{1.0};                 // Combined confidence score
        std::chrono::steady_clock::time_point validation_timestamp;
        double validation_latency_ms{0.0};              // Time to complete validation

        // Individual parameter validation results
        ParameterValidationResult airspeed_validation;
        ParameterValidationResult altitude_validation;
        ParameterValidationResult attitude_pitch_validation;
        ParameterValidationResult attitude_roll_validation;
        ParameterValidationResult attitude_yaw_validation;
        ParameterValidationResult angle_of_attack_validation;
        ParameterValidationResult pitch_rate_validation;
        ParameterValidationResult roll_rate_validation;
        ParameterValidationResult yaw_rate_validation;
        ParameterValidationResult vertical_speed_validation;
        ParameterValidationResult ground_speed_validation;
        ParameterValidationResult heading_validation;

        // Cross-check validation results
        bool airspeed_altitude_consistent{true};        // IAS consistent with pressure altitude
        bool attitude_rate_consistent{true};            // Attitude consistent with angular rates
        bool vertical_speed_pitch_consistent{true};     // VS consistent with pitch angle
        bool ground_track_heading_consistent{true};     // Ground track consistent with heading
        bool energy_balance_valid{true};                // Total energy balance check

        // Failure summary
        std::vector<ValidationFailureType> failures;
        std::vector<std::string> failure_descriptions;

        // Timing compliance per SR-FCC-03
        bool timing_compliant{true};                    // Validation completed within 100ms
    };

    /**
     * @brief Configuration for sensor input validation
     */
    struct ValidationConfig {
        // Airspeed validation bounds (knots)
        double min_airspeed_kts{0.0};
        double max_airspeed_kts{600.0};
        double max_airspeed_rate_kts_per_s{50.0};       // Maximum acceleration

        // Altitude validation bounds (feet)
        double min_altitude_ft{-2000.0};                // Below sea level
        double max_altitude_ft{65000.0};                // Service ceiling
        double max_altitude_rate_ft_per_s{10000.0 / 60.0}; // Max climb rate

        // Attitude validation bounds (degrees)
        double max_pitch_deg{90.0};
        double max_roll_deg{90.0};
        double max_pitch_rate_deg_per_s{30.0};
        double max_roll_rate_deg_per_s{60.0};
        double max_yaw_rate_deg_per_s{30.0};

        // Angle of attack bounds (degrees)
        double min_aoa_deg{-20.0};
        double max_aoa_deg{45.0};
        double max_aoa_rate_deg_per_s{15.0};

        // Vertical speed bounds (feet per minute)
        double max_vertical_speed_fpm{10000.0};
        double max_vertical_speed_rate_fpm_per_s{2000.0};

        // Cross-check tolerances
        double airspeed_altitude_tolerance{0.15};       // 15% deviation tolerance
        double attitude_rate_tolerance{0.20};           // 20% deviation tolerance
        double vs_pitch_tolerance{0.25};                // 25% deviation tolerance
        double track_heading_tolerance_deg{45.0};       // Max difference with wind
        double energy_balance_tolerance{0.15};          // 15% energy deviation

        // Temporal validation
        double frozen_threshold_s{2.0};                 // Time before declaring frozen
        double max_data_age_ms{200.0};                  // Maximum acceptable data age
        double min_update_interval_ms{10.0};            // Minimum expected update interval

        // Timing constraints per SR-FCC-03
        double max_validation_time_ms{100.0};           // Must complete within 100ms

        // History buffer size
        size_t history_size{50};                        // Samples to maintain
    };

    /**
     * @brief Sensor input validation statistics for certification
     */
    struct ValidationStatistics {
        uint64_t total_validations{0};
        uint64_t successful_validations{0};
        uint64_t failed_validations{0};
        uint64_t timing_violations{0};

        // Failure counts by type
        uint64_t range_failures{0};
        uint64_t rate_failures{0};
        uint64_t consistency_failures{0};
        uint64_t frozen_failures{0};
        uint64_t physics_failures{0};
        uint64_t sensor_status_failures{0};

        // Timing metrics
        double average_validation_time_ms{0.0};
        double max_validation_time_ms{0.0};
        double min_validation_time_ms{std::numeric_limits<double>::max()};

        // Compliance metrics
        double sr_fcc_03_compliance_rate{100.0};        // Percentage within 100ms
    };

    /**
     * @brief Callback type for validation failure notifications
     *
     * @requirement SR-FCC-04 Alert pilot when sensor discrepancies detected
     */
    using ValidationFailureCallback = std::function<void(const ValidationResult&)>;

    /**
     * @brief Default constructor
     */
    AFDMSensorInputValidator();

    /**
     * @brief Constructor with configuration
     * @param config Validation configuration
     */
    explicit AFDMSensorInputValidator(const ValidationConfig& config);

    /**
     * @brief Destructor
     */
    ~AFDMSensorInputValidator() = default;

    /**
     * @brief Initialize the validator
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Validate AircraftState data before use in mode logic
     *
     * Performs independent cross-check and reasonableness validation of the
     * pre-fused sensor data from the sensor fusion subsystem before AFDM uses
     * it for mode logic and flight director guidance computations.
     *
     * @param state AircraftState from sensor fusion subsystem
     * @return ValidationResult with detailed validation status
     *
     * @requirement IR-AFDM-06 Independent validation of aircraft state
     * @requirement SR-FCC-03 Detect discrepancies within 100 ms
     * @requirement DR-SIF-01 Range, rate, and cross-sensor validation
     *
     * AP_REQUIREMENT_TRACE: IR-AFDM-06, SR-FCC-03, DR-SIF-01
     */
    ValidationResult validateAircraftState(const AircraftState& state);

    bool isSampleCurrent(
        const AircraftState& state,
        TimePoint now = std::chrono::steady_clock::now()) const;

    /**
     * @brief Check if the current state is valid for autopilot operations
     *
     * Quick check that can be used before mode engagement decisions.
     *
     * @param state AircraftState to validate
     * @return true if state is valid for autopilot operations
     */
    bool isStateValidForAutopilot(const AircraftState& state);

    /**
     * @brief Get confidence score for sensor data
     *
     * Returns a confidence score (0.0 to 1.0) indicating the reliability
     * of the sensor data based on validation history and current state.
     *
     * @param state Current AircraftState
     * @return Confidence score between 0.0 and 1.0
     */
    double getSensorDataConfidence(const AircraftState& state);

    /**
     * @brief Register callback for validation failure notifications
     *
     * The callback will be invoked whenever validation fails, allowing
     * AFDM to trigger pilot alerts per SR-FCC-04.
     *
     * @param callback Function to call on validation failure
     *
     * @requirement SR-FCC-04 Alert pilot on sensor discrepancies
     */
    void registerFailureCallback(ValidationFailureCallback callback);

    /**
     * @brief Get current configuration
     * @return Current validation configuration
     */
    const ValidationConfig& getConfig() const;

    /**
     * @brief Update configuration
     * @param config New validation configuration
     */
    void setConfig(const ValidationConfig& config);

    /**
     * @brief Get validation statistics for certification
     * @return Current validation statistics
     *
     * @requirement VR-AFDM-01 Requirement-based testing evidence
     */
    ValidationStatistics getStatistics() const;

    /**
     * @brief Reset validation statistics
     */
    void resetStatistics();

    /**
     * @brief Generate certification compliance report
     * @return Formatted compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Get last validation result
     * @return Most recent validation result
     */
    ValidationResult getLastValidationResult() const;

    /**
     * @brief Check if validation is healthy (no recent failures)
     * @return true if validation system is healthy
     */
    bool isValidationHealthy() const;

private:
    /**
     * @brief Validate individual parameter against range limits
     */
    ParameterValidationResult validateRange(
        const std::string& param_name,
        double value,
        double min_value,
        double max_value);

    /**
     * @brief Validate rate of change against physical limits
     */
    ParameterValidationResult validateRateOfChange(
        const std::string& param_name,
        double current_value,
        double previous_value,
        double dt_seconds,
        double max_rate);

    /**
     * @brief Check for frozen sensor data
     */
    bool checkForFrozenData(
        const std::string& param_name,
        double current_value,
        double previous_value,
        double dt_seconds);

    /**
     * @brief Validate airspeed vs altitude consistency
     *
     * Checks that indicated airspeed is consistent with pressure altitude
     * using standard atmosphere model.
     */
    bool validateAirspeedAltitudeConsistency(
        double airspeed_kts,
        double altitude_ft,
        double temperature_c);

    /**
     * @brief Validate attitude vs angular rate consistency
     *
     * Checks that current attitude is consistent with integrated angular rates.
     */
    bool validateAttitudeRateConsistency(
        const Attitude& attitude,
        double pitch_rate,
        double roll_rate,
        double yaw_rate,
        double dt_seconds);

    /**
     * @brief Validate vertical speed vs pitch angle consistency
     *
     * Checks that vertical speed is consistent with pitch angle and airspeed.
     */
    bool validateVerticalSpeedPitchConsistency(
        double vertical_speed_fpm,
        double pitch_deg,
        double airspeed_kts);

    /**
     * @brief Validate ground track vs heading consistency
     *
     * Checks that ground track and magnetic heading are consistent
     * considering potential wind effects.
     */
    bool validateTrackHeadingConsistency(
        double track_deg,
        double heading_deg,
        double ground_speed_kts,
        double airspeed_kts);

    /**
     * @brief Validate energy balance (kinetic + potential energy)
     *
     * Checks that total energy changes are consistent with thrust and drag.
     */
    bool validateEnergyBalance(
        double airspeed_kts,
        double altitude_ft,
        double vertical_speed_fpm,
        double previous_airspeed_kts,
        double previous_altitude_ft,
        double dt_seconds);

    /**
     * @brief Update state history buffer
     */
    void updateStateHistory(const AircraftState& state);

    bool isSampleCurrentUnlocked(const AircraftState& state, TimePoint now) const;

    /**
     * @brief Update validation statistics
     */
    void updateStatistics(const ValidationResult& result);

    /**
     * @brief Convert failure type to string
     */
    std::string failureTypeToString(ValidationFailureType type) const;

    // Configuration
    ValidationConfig config_;

    // State history for rate and consistency checks
    struct StateHistoryEntry {
        AircraftState state;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::deque<StateHistoryEntry> state_history_;

    // Last validation result
    ValidationResult last_result_;

    // Statistics
    ValidationStatistics statistics_;

    // Failure callback
    ValidationFailureCallback failure_callback_;

    // Consecutive failure tracking for alerting
    int consecutive_failures_{0};
    static constexpr int MAX_CONSECUTIVE_FAILURES_BEFORE_ALERT{3};

    // Thread safety
    mutable std::mutex mutex_;

    // Initialization flag
    bool initialized_{false};
};

} // namespace ap

#endif // AFDM_SENSOR_INPUT_VALIDATOR_H
