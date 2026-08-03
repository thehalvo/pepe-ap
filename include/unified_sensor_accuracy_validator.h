/**
 * @file unified_sensor_accuracy_validator.h
 * @brief Unified Sensor Accuracy Validator per DR-SIF-01
 *
 * This module provides a centralized entry point for systematic validation of
 * all sensor accuracy requirements with consolidated compliance report generation.
 *
 * Integrates accuracy validation for:
 * - Airspeed: ±3 knots (PR-SIF-02)
 * - GPS Position: ±10 meters horizontal (PR-SIF-03)
 * - Altitude: ±50 feet (PR-FCC-03)
 * - Heading: ±1 degree (PR-SIF-07)
 * - Roll: ±0.5 degrees (PR-SIF-06)
 * - Pitch: ±0.5 degrees (PR-SIF-06)
 * - AoA: ±0.5 degrees (PR-FEP-02)
 *
 * Requirements Traceability:
 * - DR-SIF-01: Unified sensor accuracy validation with consolidated reporting
 * - PR-SIF-02: Airspeed measurement accuracy ±3 knots
 * - PR-SIF-03: GPS positional accuracy ±10m horizontal
 * - PR-SIF-06: Attitude estimation accuracy ±0.5 degrees roll/pitch
 * - PR-SIF-07: Heading estimation accuracy ±1 degree
 * - PR-FCC-03: Altitude hold accuracy ±50 feet
 * - PR-FEP-02: AoA control accuracy ±0.5 degrees
 * - CR-SW-03: Verification artifacts tracing to requirements
 *
 * DAL: B (hazardous failure condition for sensor data affecting flight control)
 */

#ifndef UNIFIED_SENSOR_ACCURACY_VALIDATOR_H
#define UNIFIED_SENSOR_ACCURACY_VALIDATOR_H

#include "ap_types.h"
#include "sensor_accuracy_validation.h"
#include "sensor_validation_manager.h"
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <functional>
#include <atomic>
#include <optional>

namespace ap {

/**
 * @brief Sensor accuracy requirement identifiers per DO-178C traceability
 */
enum class AccuracyRequirement {
    PR_SIF_02_AIRSPEED,          // ±3 knots
    PR_SIF_03_GPS_POSITION,      // ±10 meters horizontal
    PR_SIF_06_ROLL,              // ±0.5 degrees
    PR_SIF_06_PITCH,             // ±0.5 degrees
    PR_SIF_07_HEADING,           // ±1 degree
    PR_FCC_03_ALTITUDE_HOLD,     // ±50 feet
    PR_FCC_04_HEADING_HOLD,      // ±2 degrees (heading hold mode)
    PR_FEP_02_AOA,               // ±0.5 degrees
    PR_SP_06_STALL_WARNING       // ±1 degree AoA threshold
};

/**
 * @brief Accuracy validation result for a single requirement
 */
struct AccuracyValidationResult {
    AccuracyRequirement requirement;
    std::string requirement_id;
    bool is_valid;
    double measured_value;
    double reference_value;
    double error_value;
    double tolerance;
    double margin_percentage;           // How much margin remains before violation
    std::chrono::steady_clock::time_point timestamp;
    std::string sensor_id;
    std::string validation_context;     // Flight phase, configuration, etc.
};

/**
 * @brief Per requirement compliance statistics
 */
struct RequirementComplianceStats {
    AccuracyRequirement requirement;
    std::string requirement_id;
    double tolerance;

    // Validation statistics
    size_t total_validations;
    size_t validations_within_tolerance;
    size_t validations_out_of_tolerance;
    double compliance_percentage;

    // Error statistics
    double mean_error;
    double std_deviation;
    double max_error;
    double min_error;
    double rms_error;
    double percentile_95_error;

    // Trend analysis
    double error_trend;                 // Positive indicates degrading accuracy
    bool degrading_trend;

    // Worst case tracking
    double worst_case_error;
    std::chrono::steady_clock::time_point worst_case_timestamp;

    // Certification evidence
    size_t certification_sample_count;
    bool sufficient_samples_for_certification;
    static constexpr size_t MIN_CERTIFICATION_SAMPLES = 10000;
};

/**
 * @brief Consolidated compliance report structure
 */
struct ConsolidatedComplianceReport {
    // Report metadata
    std::string report_id;
    std::chrono::system_clock::time_point generation_time;
    std::string aircraft_id;
    std::string software_version;
    std::chrono::steady_clock::duration validation_period;

    // Overall compliance status
    bool all_requirements_met;
    size_t total_requirements_checked;
    size_t requirements_passed;
    size_t requirements_failed;
    double overall_compliance_percentage;

    // Per requirement statistics
    std::map<AccuracyRequirement, RequirementComplianceStats> requirement_stats;

    // Summary statistics
    size_t total_validations_performed;
    size_t total_violations_detected;
    double system_uptime_hours;

    // Certification readiness
    bool certification_ready;
    std::vector<std::string> certification_gaps;

    // DO-178C traceability
    std::map<std::string, std::vector<std::string>> requirement_to_test_trace;
    std::vector<std::string> verification_artifacts;
};

/**
 * @brief Configuration for unified sensor accuracy validation
 */
struct UnifiedValidatorConfig {
    // Accuracy tolerances per requirement
    double airspeed_tolerance_knots = 3.0;
    double gps_position_tolerance_meters = 10.0;
    double roll_tolerance_degrees = 0.5;
    double pitch_tolerance_degrees = 0.5;
    double heading_tolerance_degrees = 1.0;
    double altitude_hold_tolerance_feet = 50.0;
    double heading_hold_tolerance_degrees = 2.0;
    double aoa_tolerance_degrees = 0.5;
    double stall_warning_tolerance_degrees = 1.0;

    // Validation parameters
    double validation_rate_hz = 40.0;       // Per PR-SIF-01
    size_t history_window_samples = 10000;
    size_t certification_sample_target = 100000;

    // Compliance thresholds
    double min_compliance_percentage = 95.0;
    double trend_warning_threshold = 0.1;   // 10% increase triggers warning

    // Reporting parameters
    bool generate_continuous_reports = true;
    std::chrono::seconds report_interval{3600};     // Hourly by default
    std::string report_output_path = "/var/log/autopilot/accuracy_reports/";

    // Callback configuration
    bool enable_violation_callbacks = true;
    bool enable_trend_warnings = true;
};

/**
 * @brief Unified Sensor Accuracy Validator
 *
 * Provides centralized sensor accuracy validation with consolidated compliance
 * reporting per DR-SIF-01. Integrates with existing specialized validators while
 * providing a single entry point for systematic accuracy verification.
 */
class UnifiedSensorAccuracyValidator {
public:
    explicit UnifiedSensorAccuracyValidator(const UnifiedValidatorConfig& config = {});
    ~UnifiedSensorAccuracyValidator() = default;

    /**
     * @brief Initialize the unified validator
     * @return Status code indicating initialization success
     */
    StatusCode initialize();

    /**
     * @brief Validate all sensor accuracy parameters from sensor data
     * @param sensor_data Current sensor readings
     * @param reference_data Optional reference data for cross validation
     * @return Vector of validation results for all checked requirements
     */
    std::vector<AccuracyValidationResult> validateAllAccuracy(
        const SensorData& sensor_data,
        const SensorData* reference_data = nullptr
    );

    /**
     * @brief Validate airspeed accuracy per PR-SIF-02
     * @param measured_airspeed Measured airspeed in knots
     * @param reference_airspeed Reference airspeed in knots
     * @param sensor_id Identifier of sensor being validated
     * @return Validation result
     */
    AccuracyValidationResult validateAirspeedAccuracy(
        Knots measured_airspeed,
        Knots reference_airspeed,
        const std::string& sensor_id = "PITOT_PRIMARY"
    );

    /**
     * @brief Validate GPS position accuracy per PR-SIF-03
     * @param measured_lat Measured latitude in degrees
     * @param measured_lon Measured longitude in degrees
     * @param reference_lat Reference latitude in degrees
     * @param reference_lon Reference longitude in degrees
     * @param sensor_id Identifier of GPS receiver
     * @return Validation result
     */
    AccuracyValidationResult validateGPSPositionAccuracy(
        double measured_lat,
        double measured_lon,
        double reference_lat,
        double reference_lon,
        const std::string& sensor_id = "GPS_PRIMARY"
    );

    /**
     * @brief Validate roll accuracy per PR-SIF-06
     * @param measured_roll Measured roll angle in degrees
     * @param reference_roll Reference roll angle in degrees
     * @param sensor_id Identifier of attitude sensor
     * @return Validation result
     */
    AccuracyValidationResult validateRollAccuracy(
        Degrees measured_roll,
        Degrees reference_roll,
        const std::string& sensor_id = "INS_PRIMARY"
    );

    /**
     * @brief Validate pitch accuracy per PR-SIF-06
     * @param measured_pitch Measured pitch angle in degrees
     * @param reference_pitch Reference pitch angle in degrees
     * @param sensor_id Identifier of attitude sensor
     * @return Validation result
     */
    AccuracyValidationResult validatePitchAccuracy(
        Degrees measured_pitch,
        Degrees reference_pitch,
        const std::string& sensor_id = "INS_PRIMARY"
    );

    /**
     * @brief Validate heading accuracy per PR-SIF-07
     * @param measured_heading Measured heading in degrees
     * @param reference_heading Reference heading in degrees
     * @param sensor_id Identifier of heading sensor
     * @return Validation result
     */
    AccuracyValidationResult validateHeadingAccuracy(
        Degrees measured_heading,
        Degrees reference_heading,
        const std::string& sensor_id = "INS_PRIMARY"
    );

    /**
     * @brief Validate altitude hold accuracy per PR-FCC-03
     * @param target_altitude Target altitude in feet
     * @param actual_altitude Actual altitude in feet
     * @param flight_phase Current flight phase
     * @return Validation result
     */
    AccuracyValidationResult validateAltitudeHoldAccuracy(
        Feet target_altitude,
        Feet actual_altitude,
        FlightPhase flight_phase = FlightPhase::CRUISE
    );

    /**
     * @brief Validate heading hold accuracy per PR-FCC-04
     * @param target_heading Target heading in degrees
     * @param actual_heading Actual heading in degrees
     * @param flight_phase Current flight phase
     * @return Validation result
     */
    AccuracyValidationResult validateHeadingHoldAccuracy(
        Degrees target_heading,
        Degrees actual_heading,
        FlightPhase flight_phase = FlightPhase::CRUISE
    );

    /**
     * @brief Validate angle of attack accuracy per PR-FEP-02
     * @param measured_aoa Measured angle of attack in degrees
     * @param reference_aoa Reference angle of attack in degrees
     * @param sensor_id Identifier of AoA sensor
     * @return Validation result
     */
    AccuracyValidationResult validateAoAAccuracy(
        Degrees measured_aoa,
        Degrees reference_aoa,
        const std::string& sensor_id = "AOA_PRIMARY"
    );

    /**
     * @brief Validate stall warning threshold accuracy per PR-SP-06
     * @param measured_stall_aoa Measured stall warning AoA threshold
     * @param actual_stall_aoa Actual stall AoA from flight test
     * @return Validation result
     */
    AccuracyValidationResult validateStallWarningThresholdAccuracy(
        Degrees measured_stall_aoa,
        Degrees actual_stall_aoa
    );

    /**
     * @brief Generate consolidated compliance report
     * @return Consolidated compliance report for all requirements
     */
    ConsolidatedComplianceReport generateComplianceReport() const;

    /**
     * @brief Export compliance report to file
     * @param filename Output filename
     * @param format Output format (XML, JSON, or HTML)
     * @return true if export successful
     */
    bool exportComplianceReport(
        const std::string& filename,
        const std::string& format = "XML"
    ) const;

    /**
     * @brief Get compliance statistics for specific requirement
     * @param requirement Requirement identifier
     * @return Compliance statistics for the requirement
     */
    RequirementComplianceStats getRequirementStats(AccuracyRequirement requirement) const;

    /**
     * @brief Get compliance statistics for all requirements
     * @return Map of requirement to compliance statistics
     */
    std::map<AccuracyRequirement, RequirementComplianceStats> getAllRequirementStats() const;

    /**
     * @brief Check if all accuracy requirements are currently met
     * @return true if all requirements are within tolerance
     */
    bool allRequirementsMet() const;

    /**
     * @brief Get current overall compliance percentage
     * @return Compliance percentage across all requirements
     */
    double getOverallCompliancePercentage() const;

    /**
     * @brief Check certification readiness
     * @return Pair of readiness flag and list of gaps if not ready
     */
    std::pair<bool, std::vector<std::string>> checkCertificationReadiness() const;

    /**
     * @brief Register callback for accuracy violation events
     * @param callback Function to call when violation detected
     */
    void registerViolationCallback(
        std::function<void(const AccuracyValidationResult&)> callback
    );

    /**
     * @brief Register callback for degrading trend warnings
     * @param callback Function to call when degrading trend detected
     */
    void registerTrendWarningCallback(
        std::function<void(AccuracyRequirement, double trend_value)> callback
    );

    /**
     * @brief Get DO-178C requirement traceability matrix
     * @return Map of requirement ID to verification evidence
     */
    std::map<std::string, std::vector<std::string>> getRequirementTraceability() const;

    /**
     * @brief Reset all validation statistics
     */
    void resetStatistics();

    /**
     * @brief Get validation history for specific requirement
     * @param requirement Requirement identifier
     * @param max_samples Maximum samples to return
     * @return Vector of recent validation results
     */
    std::vector<AccuracyValidationResult> getValidationHistory(
        AccuracyRequirement requirement,
        size_t max_samples = 100
    ) const;

    /**
     * @brief Perform self test of validation algorithms
     * @return true if self test passes
     */
    bool performSelfTest();

    /**
     * @brief Get requirement ID string from enum
     * @param requirement Requirement enum value
     * @return Requirement ID string
     */
    static std::string getRequirementId(AccuracyRequirement requirement);

    /**
     * @brief Get tolerance value for requirement
     * @param requirement Requirement enum value
     * @return Tolerance value with units
     */
    double getTolerance(AccuracyRequirement requirement) const;

    std::pair<bool, std::vector<std::string>> checkCertificationReadinessUnlocked() const;

private:
    UnifiedValidatorConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};

    // Underlying validators
    std::unique_ptr<SensorAccuracyValidation> core_validator_;
    std::unique_ptr<SensorValidationManager> validation_manager_;

    // Per requirement validation history
    std::map<AccuracyRequirement, std::deque<AccuracyValidationResult>> validation_history_;

    // Compliance tracking
    std::map<AccuracyRequirement, RequirementComplianceStats> compliance_stats_;

    // Callbacks
    std::vector<std::function<void(const AccuracyValidationResult&)>> violation_callbacks_;
    std::vector<std::function<void(AccuracyRequirement, double)>> trend_callbacks_;

    // Certification tracking
    std::chrono::steady_clock::time_point validation_start_time_;
    std::atomic<size_t> total_validations_{0};
    std::atomic<size_t> total_violations_{0};

    /**
     * @brief Update compliance statistics for a requirement
     * @param result Validation result to process
     */
    void updateComplianceStats(const AccuracyValidationResult& result);

    /**
     * @brief Calculate error trend for requirement
     * @param requirement Requirement identifier
     * @return Trend value (positive indicates increasing error)
     */
    double calculateErrorTrend(AccuracyRequirement requirement) const;

    /**
     * @brief Calculate statistical metrics for requirement
     * @param requirement Requirement identifier
     */
    void calculateStatistics(AccuracyRequirement requirement);

    /**
     * @brief Invoke violation callbacks
     * @param result Violation result
     */
    void invokeViolationCallbacks(const AccuracyValidationResult& result);

    /**
     * @brief Invoke trend warning callbacks
     * @param requirement Requirement with degrading trend
     * @param trend_value Current trend value
     */
    void invokeTrendCallbacks(AccuracyRequirement requirement, double trend_value);

    /**
     * @brief Calculate great circle distance between two positions
     * @param lat1 First latitude in degrees
     * @param lon1 First longitude in degrees
     * @param lat2 Second latitude in degrees
     * @param lon2 Second longitude in degrees
     * @return Distance in meters
     */
    double calculateGPSDistance(double lat1, double lon1, double lat2, double lon2) const;

    /**
     * @brief Normalize heading difference to range within 180 degrees
     * @param heading_diff Raw heading difference
     * @return Normalized heading difference
     */
    double normalizeHeadingDifference(double heading_diff) const;

    /**
     * @brief Generate XML format compliance report
     * @param report Report to format
     * @return XML formatted string
     */
    std::string generateXMLReport(const ConsolidatedComplianceReport& report) const;

    /**
     * @brief Generate JSON format compliance report
     * @param report Report to format
     * @return JSON formatted string
     */
    std::string generateJSONReport(const ConsolidatedComplianceReport& report) const;

    /**
     * @brief Generate HTML format compliance report
     * @param report Report to format
     * @return HTML formatted string
     */
    std::string generateHTMLReport(const ConsolidatedComplianceReport& report) const;

    /**
     * @brief Initialize compliance statistics for all requirements
     */
    void initializeComplianceStats();

    /**
     * @brief Build requirement traceability matrix
     * @return Traceability matrix
     */
    std::map<std::string, std::vector<std::string>> buildTraceabilityMatrix() const;
};

/**
 * @brief Factory for creating preconfigured unified validators
 */
class UnifiedValidatorFactory {
public:
    /**
     * @brief Create validator configured for DAL A certification
     * @return Preconfigured validator for DAL A
     */
    static std::unique_ptr<UnifiedSensorAccuracyValidator> createDALAValidator();

    /**
     * @brief Create validator configured for DAL B certification
     * @return Preconfigured validator for DAL B
     */
    static std::unique_ptr<UnifiedSensorAccuracyValidator> createDALBValidator();

    /**
     * @brief Create validator for flight test data collection
     * @return Preconfigured validator for flight test
     */
    static std::unique_ptr<UnifiedSensorAccuracyValidator> createFlightTestValidator();

    /**
     * @brief Create validator for HIL testing
     * @return Preconfigured validator for HIL
     */
    static std::unique_ptr<UnifiedSensorAccuracyValidator> createHILValidator();
};

} // namespace ap

#endif // UNIFIED_SENSOR_ACCURACY_VALIDATOR_H
