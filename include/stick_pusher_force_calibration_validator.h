#ifndef STICK_PUSHER_FORCE_CALIBRATION_VALIDATOR_H
#define STICK_PUSHER_FORCE_CALIBRATION_VALIDATOR_H

#include "ap_types.h"
#include "stick_pusher_force_calibration.h"
#include "aircraft_configuration.h"
#include "stall_protection.h"
#include <vector>
#include <string>
#include <memory>
#include <map>

namespace ap {

/**
 * @brief Stick Pusher Force Calibration Validator
 *
 * Provides comprehensive validation of stick pusher force calibration and
 * force feedback accuracy across the complete flight envelope.
 *
 * Validates:
 * - Force calibration accuracy across flight conditions
 * - Force feedback sensor accuracy and linearity
 * - Calibration stability and drift detection
 * - Force application timing and dynamics
 * - Hardware-in-the-loop force measurements
 * - Compliance with DO-178C DAL A requirements
 *
 * Per Section 5.2: "Stick pusher force calibration validation - Interface
 * exists but force feedback calibration validation could be more comprehensive"
 *
 * DAL: A (critical to stall protection effectiveness)
 */
class StickPusherForceCalibrationValidator {
public:
    /**
     * @brief Flight envelope test point
     */
    struct EnvelopeTestPoint {
        double altitude_ft;               // Pressure altitude
        double temperature_c;             // Outside air temperature
        double weight_lbs;                // Aircraft weight
        double cg_position_mac;           // CG position
        double flap_position_deg;         // Flap setting
        bool gear_extended;               // Gear state
        ForceSchedulePhase flight_phase;  // Flight phase
        double aoa_margin_deg;            // AoA margin to stall
        std::string test_point_name;      // Descriptive name

        EnvelopeTestPoint()
            : altitude_ft(10000.0)
            , temperature_c(15.0)
            , weight_lbs(160000.0)
            , cg_position_mac(0.25)
            , flap_position_deg(0.0)
            , gear_extended(false)
            , flight_phase(ForceSchedulePhase::CRUISE)
            , aoa_margin_deg(2.0)
            , test_point_name("Default") {}
    };

    /**
     * @brief Force feedback accuracy measurement
     */
    struct ForceFeedbackMeasurement {
        double commanded_force;           // Commanded force value
        double measured_force;            // Measured force from sensor
        double force_error;               // Error (measured - commanded)
        double percent_error;             // Percentage error
        double sensor_noise_rms;          // RMS noise level
        double sensor_drift_rate;         // Force drift per second
        bool within_tolerance;            // Meets accuracy requirement
        std::chrono::steady_clock::time_point measurement_time;

        ForceFeedbackMeasurement()
            : commanded_force(0.0)
            , measured_force(0.0)
            , force_error(0.0)
            , percent_error(0.0)
            , sensor_noise_rms(0.0)
            , sensor_drift_rate(0.0)
            , within_tolerance(false) {}
    };

    /**
     * @brief Force calibration validation result
     */
    struct CalibrationValidationResult {
        EnvelopeTestPoint test_point;                    // Test conditions
        ForceCalibrationPoint calculated_calibration;    // Calculated values
        ForceFeedbackMeasurement force_measurement;      // Measured force
        double force_application_time_ms;                // Time to apply force
        double force_ramp_linearity;                     // Ramp linearity (0-1)
        double modulation_accuracy;                      // Buffet modulation accuracy
        bool calibration_valid;                          // Overall validation status
        bool timing_compliant;                           // Meets timing requirements
        bool accuracy_compliant;                         // Meets accuracy requirements
        std::string validation_notes;                    // Additional notes
        std::vector<std::string> failures;               // List of failures
    };

    /**
     * @brief Force sensor linearity test result
     */
    struct LinearityTestResult {
        std::vector<double> commanded_forces;       // Test force levels
        std::vector<double> measured_forces;        // Measured responses
        std::vector<double> errors;                 // Individual errors
        double max_error;                           // Maximum error
        double rms_error;                           // RMS error
        double linearity_coefficient;               // R-squared value
        double hysteresis;                          // Hysteresis percentage
        bool meets_linearity_spec;                  // Passes linearity test
        std::string failure_reason;                 // Failure reason if any
    };

    /**
     * @brief Force calibration drift test result
     */
    struct DriftTestResult {
        double test_duration_sec;                   // Duration of drift test
        double initial_force;                       // Initial force reading
        double final_force;                         // Final force reading
        double total_drift;                         // Total drift
        double drift_rate_per_hour;                 // Drift rate per hour
        double max_allowable_drift;                 // Maximum allowed drift
        bool within_drift_spec;                     // Passes drift test
        std::vector<double> drift_samples;          // Drift measurements
    };

    /**
     * @brief Complete validation statistics
     */
    struct ValidationStatistics {
        size_t total_test_points;                   // Total tests performed
        size_t passed_tests;                        // Tests meeting requirements
        size_t failed_tests;                        // Tests failing requirements
        double pass_percentage;                     // Pass rate
        double average_force_error;                 // Average force error
        double max_force_error;                     // Maximum error observed
        double average_timing_ms;                   // Average application time
        LinearityTestResult linearity_result;       // Linearity test results
        DriftTestResult drift_result;               // Drift test results
        std::vector<CalibrationValidationResult> all_results;  // All results
        std::map<ForceSchedulePhase, double> phase_accuracy;   // Accuracy by phase
        std::map<std::string, double> envelope_coverage;       // Coverage metrics
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit StickPusherForceCalibrationValidator(const AircraftConfiguration& config);

    /**
     * @brief Validate force calibration at a single test point
     * @param calibration Force calibration system
     * @param test_point Flight envelope test point
     * @return Validation result for test point
     */
    CalibrationValidationResult validateTestPoint(
        StickPusherForceCalibration* calibration,
        const EnvelopeTestPoint& test_point);

    /**
     * @brief Validate force calibration across complete flight envelope
     * @param calibration Force calibration system
     * @return Complete validation statistics
     */
    ValidationStatistics validateFlightEnvelope(
        StickPusherForceCalibration* calibration);

    /**
     * @brief Validate force calibration with custom test points
     * @param calibration Force calibration system
     * @param test_points Vector of custom test points
     * @return Validation statistics
     */
    ValidationStatistics validateCustomTestPoints(
        StickPusherForceCalibration* calibration,
        const std::vector<EnvelopeTestPoint>& test_points);

    /**
     * @brief Perform force sensor linearity test
     * @param calibration Force calibration system
     * @param test_forces Vector of force levels to test
     * @return Linearity test results
     */
    LinearityTestResult performLinearityTest(
        StickPusherForceCalibration* calibration,
        const std::vector<double>& test_forces);

    /**
     * @brief Perform force calibration drift test
     * @param calibration Force calibration system
     * @param duration_sec Duration of drift test
     * @param sample_interval_sec Sampling interval
     * @return Drift test results
     */
    DriftTestResult performDriftTest(
        StickPusherForceCalibration* calibration,
        double duration_sec,
        double sample_interval_sec);

    /**
     * @brief Validate force feedback accuracy under dynamic conditions
     * @param calibration Force calibration system
     * @param test_point Test conditions
     * @return Force feedback measurement
     */
    ForceFeedbackMeasurement validateForceFeedbackAccuracy(
        StickPusherForceCalibration* calibration,
        const EnvelopeTestPoint& test_point);

    /**
     * @brief Generate DO-178C DAL A certification report
     * @param stats Validation statistics
     * @return Formatted certification report
     */
    std::string generateCertificationReport(const ValidationStatistics& stats) const;

    /**
     * @brief Generate HIL test report
     * @param stats Validation statistics
     * @return Formatted HIL test report
     */
    std::string generateHILTestReport(const ValidationStatistics& stats) const;

    /**
     * @brief Generate detailed validation log
     * @param result Individual validation result
     * @return Formatted validation log
     */
    std::string generateValidationLog(const CalibrationValidationResult& result) const;

    /**
     * @brief Set force accuracy tolerance (default 5%)
     * @param tolerance_percent Tolerance as percentage
     */
    void setForceAccuracyTolerance(double tolerance_percent) {
        force_accuracy_tolerance_ = tolerance_percent;
    }

    /**
     * @brief Set timing requirement for force application (default 1000ms)
     * @param timing_ms Maximum time in milliseconds
     */
    void setForceApplicationTiming(double timing_ms) {
        max_force_application_time_ms_ = timing_ms;
    }

    /**
     * @brief Set linearity requirement (default 0.95 R-squared)
     * @param r_squared Minimum R-squared value
     */
    void setLinearityRequirement(double r_squared) {
        min_linearity_coefficient_ = r_squared;
    }

    /**
     * @brief Set maximum allowable drift (default 1% per hour)
     * @param drift_percent_per_hour Maximum drift
     */
    void setMaxDrift(double drift_percent_per_hour) {
        max_drift_percent_per_hour_ = drift_percent_per_hour;
    }

    /**
     * @brief Enable verbose logging
     * @param enabled true to enable verbose output
     */
    void setVerboseLogging(bool enabled) {
        verbose_logging_ = enabled;
    }

    /**
     * @brief Create standard flight envelope test grid
     * @return Vector of test points covering flight envelope
     */
    static std::vector<EnvelopeTestPoint> createStandardEnvelopeGrid();

    /**
     * @brief Create altitude sweep test points
     * @param altitudes Vector of altitudes to test
     * @return Vector of test points
     */
    static std::vector<EnvelopeTestPoint> createAltitudeSweep(
        const std::vector<double>& altitudes);

    /**
     * @brief Create configuration sweep test points
     * @return Vector of test points with different configurations
     */
    static std::vector<EnvelopeTestPoint> createConfigurationSweep();

    /**
     * @brief Create weight/CG sweep test points
     * @param weights Vector of weights to test
     * @param cg_positions Vector of CG positions to test
     * @return Vector of test points
     */
    static std::vector<EnvelopeTestPoint> createWeightCGSweep(
        const std::vector<double>& weights,
        const std::vector<double>& cg_positions);

    /**
     * @brief Create flight phase sweep test points
     * @return Vector of test points for all flight phases
     */
    static std::vector<EnvelopeTestPoint> createFlightPhaseSweep();

private:
    AircraftConfiguration aircraft_config_;

    // Validation tolerances and requirements
    double force_accuracy_tolerance_;          // Force accuracy tolerance (%)
    double max_force_application_time_ms_;     // Max time to apply force (ms)
    double min_linearity_coefficient_;         // Minimum R-squared for linearity
    double max_drift_percent_per_hour_;        // Maximum drift rate
    bool verbose_logging_;                     // Enable verbose output

    /**
     * @brief Measure force feedback from hardware
     * @param calibration Force calibration system
     * @param conditions Flight conditions
     * @param commanded_force Commanded force value
     * @return Force feedback measurement
     */
    ForceFeedbackMeasurement measureForceFeedback(
        StickPusherForceCalibration* calibration,
        const FlightConditionParameters& conditions,
        double commanded_force,
        bool include_measurement_noise = true);

    /**
     * @brief Validate force application timing
     * @param calibration Force calibration system
     * @param target_force Target force to apply
     * @return Time to reach 90% of target force
     */
    double validateForceApplicationTiming(
        StickPusherForceCalibration* calibration,
        double target_force);

    /**
     * @brief Validate force ramp linearity
     * @param force_samples Vector of force samples during ramp
     * @return Linearity coefficient (0-1)
     */
    double validateRampLinearity(const std::vector<double>& force_samples);

    /**
     * @brief Validate buffet modulation accuracy
     * @param calibration Force calibration system
     * @param expected_modulation Expected modulation parameters
     * @return Modulation accuracy (0-1)
     */
    double validateModulationAccuracy(
        StickPusherForceCalibration* calibration,
        const ForceCalibrationPoint& expected_modulation);

    /**
     * @brief Calculate R-squared for linearity
     * @param x Input values
     * @param y Output values
     * @return R-squared coefficient
     */
    double calculateRSquared(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    /**
     * @brief Calculate hysteresis from force sweep
     * @param up_forces Forces during increasing sweep
     * @param down_forces Forces during decreasing sweep
     * @return Hysteresis percentage
     */
    double calculateHysteresis(
        const std::vector<double>& up_forces,
        const std::vector<double>& down_forces) const;

    /**
     * @brief Convert test point to flight conditions
     * @param test_point Envelope test point
     * @return Flight condition parameters
     */
    FlightConditionParameters convertToFlightConditions(
        const EnvelopeTestPoint& test_point) const;

    /**
     * @brief Calculate envelope coverage metrics
     * @param test_points Test points executed
     * @return Coverage metrics by dimension
     */
    std::map<std::string, double> calculateEnvelopeCoverage(
        const std::vector<EnvelopeTestPoint>& test_points) const;

    /**
     * @brief Calculate accuracy by flight phase
     * @param results Validation results
     * @return Map of phase to average accuracy
     */
    std::map<ForceSchedulePhase, double> calculatePhaseAccuracy(
        const std::vector<CalibrationValidationResult>& results) const;

    /**
     * @brief Calculate validation statistics from results
     * @param results Vector of individual results
     * @return Complete validation statistics
     */
    ValidationStatistics calculateStatistics(
        const std::vector<CalibrationValidationResult>& results) const;

    /**
     * @brief Log progress message (if verbose enabled)
     * @param message Log message
     */
    void logProgress(const std::string& message) const;

    /**
     * @brief Format percentage for reports
     * @param value Percentage value
     * @return Formatted string
     */
    std::string formatPercentage(double value) const;

    /**
     * @brief Format force value for reports
     * @param force Force value (0-1)
     * @return Formatted string
     */
    std::string formatForce(double force) const;

    /**
     * @brief Get phase name as string
     * @param phase Flight phase
     * @return Phase name string
     */
    std::string getPhaseNameString(ForceSchedulePhase phase) const;

    /**
     * @brief Get current timestamp string
     * @return Timestamp string
     */
    std::string getCurrentTimestamp() const;
};

/**
 * @brief Factory function to create validator
 * @param config Aircraft configuration
 * @return Unique pointer to validator
 */
std::unique_ptr<StickPusherForceCalibrationValidator> createForceCalibrationValidator(
    const AircraftConfiguration& config);

} // namespace ap

#endif // STICK_PUSHER_FORCE_CALIBRATION_VALIDATOR_H
