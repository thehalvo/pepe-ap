#ifndef SPS_WARNING_THRESHOLD_ACCURACY_VALIDATOR_H
#define SPS_WARNING_THRESHOLD_ACCURACY_VALIDATOR_H

#include "ap_types.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <string>
#include <memory>
#include <functional>

namespace ap {

/**
 * @brief SPS Warning Threshold Accuracy Validator
 *
 * Provides explicit validation of stall warning threshold accuracy per PR-SP-06:
 * "Stall warning threshold accuracy of +/- 1 degree angle-of-attack."
 *
 * This validator ensures that the computed warning threshold matches the actual
 * stall AoA within the required 1 degree tolerance across varying flight
 * conditions and aircraft configurations.
 *
 * Requirement Traceability:
 * - [PR-SP-06]: Stall warning threshold accuracy of +/- 1 degree AOA
 * - [VR-SP-03]: Tests shall verify measured AoA at warning onset versus
 *               actual stall AoA matches design margin
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSWarningThresholdAccuracyValidator {
public:
    /**
     * @brief Stall warning threshold accuracy tolerance per PR-SP-06
     *
     * The stall warning threshold must activate within +/- 1 degree AOA
     * of the specified threshold across all configurations and conditions.
     */
    static constexpr double STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES = 1.0;

    /**
     * @brief Flight configuration for testing
     */
    struct FlightConfiguration {
        double flap_position_deg;        // Flap position in degrees
        bool gear_extended;              // Gear position
        double weight_fraction;          // Weight as fraction of MTOW (0.5 - 1.0)
        double cg_position_mac;          // CG position as MAC fraction (0.15 - 0.35)
        std::string config_name;         // Configuration description

        FlightConfiguration()
            : flap_position_deg(0.0)
            , gear_extended(false)
            , weight_fraction(0.85)
            , cg_position_mac(0.25)
            , config_name("Clean") {}
    };

    /**
     * @brief Flight condition envelope point
     */
    struct FlightCondition {
        double altitude_ft;              // Altitude MSL
        double mach_number;              // Mach number
        double bank_angle_deg;           // Bank angle
        double load_factor_g;            // Load factor
        double temperature_deviation_c;  // ISA deviation
        std::string condition_name;      // Condition description

        FlightCondition()
            : altitude_ft(10000.0)
            , mach_number(0.3)
            , bank_angle_deg(0.0)
            , load_factor_g(1.0)
            , temperature_deviation_c(0.0)
            , condition_name("Standard") {}
    };

    /**
     * @brief Individual threshold accuracy measurement
     */
    struct ThresholdAccuracyMeasurement {
        FlightConfiguration configuration;
        FlightCondition condition;
        double specified_warning_aoa_deg;    // Design/specified warning AoA threshold
        double actual_warning_aoa_deg;       // Measured AoA at warning activation
        double actual_stall_aoa_deg;         // Measured actual stall AoA
        double threshold_error_deg;          // Difference from specified threshold
        double design_margin_deg;            // Design margin (stall - warning)
        double actual_margin_deg;            // Actual margin at warning
        bool within_tolerance;               // Whether within +/- 1 deg tolerance
        bool warning_activated;              // Whether warning was activated
        std::chrono::steady_clock::time_point timestamp;
        std::string notes;                   // Additional observations
    };

    /**
     * @brief Validation result for a single test point
     */
    struct ValidationResult {
        ThresholdAccuracyMeasurement measurement;
        bool requirement_met;                // PR-SP-06 compliance
        double tolerance_margin_deg;         // How much margin within tolerance
        std::string failure_reason;          // Reason if requirement not met
    };

    /**
     * @brief Validation statistics across all test points
     */
    struct ValidationStatistics {
        size_t total_test_points;            // Total points tested
        size_t compliant_points;             // Points meeting +/- 1 deg requirement
        size_t non_compliant_points;         // Points failing requirement
        double compliance_percentage;        // Overall compliance rate
        double mean_threshold_error_deg;     // Average absolute threshold error
        double max_threshold_error_deg;      // Maximum threshold error observed
        double min_threshold_error_deg;      // Minimum threshold error observed
        double std_dev_threshold_error_deg;  // Standard deviation of errors
        std::vector<ValidationResult> all_results;  // All individual results
        std::vector<ValidationResult> failed_results;  // Only failing results
        bool overall_compliant;              // Overall PR-SP-06 compliance
    };

    /**
     * @brief Test configuration
     */
    struct TestConfiguration {
        double aoa_sweep_rate_deg_sec;       // Rate of AoA increase
        double aoa_start_offset_deg;         // Start offset from warning threshold
        double stabilization_time_sec;       // Time to stabilize at each point
        double measurement_window_sec;       // Duration of measurement window
        double sample_rate_hz;               // Measurement sample rate
        bool log_raw_data;                   // Log raw measurement data
        std::string test_name;               // Test identifier

        TestConfiguration()
            : aoa_sweep_rate_deg_sec(0.5)
            , aoa_start_offset_deg(5.0)
            , stabilization_time_sec(2.0)
            , measurement_window_sec(10.0)
            , sample_rate_hz(100.0)
            , log_raw_data(false)
            , test_name("PR-SP-06_Validation") {}
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit SPSWarningThresholdAccuracyValidator(const AircraftConfiguration& config);

    ~SPSWarningThresholdAccuracyValidator() = default;

    /**
     * @brief Validate warning threshold accuracy at a single test point
     * @param sps Stall Protection System under test
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @param test_config Test configuration parameters
     * @return Validation result for this test point
     */
    ValidationResult validateAtTestPoint(
        StallProtectionSystem* sps,
        const FlightConfiguration& flight_config,
        const FlightCondition& condition,
        const TestConfiguration& test_config);

    /**
     * @brief Validate warning threshold accuracy across configuration envelope
     * @param sps Stall Protection System under test
     * @param test_config Test configuration parameters
     * @return Validation statistics across all configurations
     */
    ValidationStatistics validateAcrossConfigurations(
        StallProtectionSystem* sps,
        const TestConfiguration& test_config);

    /**
     * @brief Validate warning threshold accuracy across flight envelope
     * @param sps Stall Protection System under test
     * @param flight_config Flight configuration to test
     * @param test_config Test configuration parameters
     * @return Validation statistics across flight conditions
     */
    ValidationStatistics validateAcrossFlightEnvelope(
        StallProtectionSystem* sps,
        const FlightConfiguration& flight_config,
        const TestConfiguration& test_config);

    /**
     * @brief Validate warning threshold accuracy with custom test matrix
     * @param sps Stall Protection System under test
     * @param configurations Vector of configurations to test
     * @param conditions Vector of conditions to test
     * @param test_config Test configuration parameters
     * @return Validation statistics across all test combinations
     */
    ValidationStatistics validateCustomMatrix(
        StallProtectionSystem* sps,
        const std::vector<FlightConfiguration>& configurations,
        const std::vector<FlightCondition>& conditions,
        const TestConfiguration& test_config);

    /**
     * @brief Get specified warning AoA threshold for configuration
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @return Specified warning AoA threshold in degrees
     */
    double getSpecifiedWarningThreshold(
        const FlightConfiguration& flight_config,
        const FlightCondition& condition) const;

    /**
     * @brief Get expected stall AoA for configuration
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @return Expected stall AoA in degrees
     */
    double getExpectedStallAoA(
        const FlightConfiguration& flight_config,
        const FlightCondition& condition) const;

    /**
     * @brief Generate DO-178C certification report
     * @param stats Validation statistics
     * @return Formatted certification report
     */
    std::string generateCertificationReport(const ValidationStatistics& stats) const;

    /**
     * @brief Generate detailed test log for individual result
     * @param result Individual validation result
     * @return Formatted test log
     */
    std::string generateDetailedLog(const ValidationResult& result) const;

    /**
     * @brief Generate requirements traceability matrix
     * @param stats Validation statistics
     * @return Formatted traceability matrix
     */
    std::string generateTraceabilityMatrix(const ValidationStatistics& stats) const;

    /**
     * @brief Set monitoring callback for real-time tracking
     * @param callback Function called for each measurement
     */
    void setMonitoringCallback(
        std::function<void(const ThresholdAccuracyMeasurement&)> callback) {
        monitoring_callback_ = callback;
    }

    /**
     * @brief Enable verbose logging
     * @param enabled true to enable verbose output
     */
    void setVerboseLogging(bool enabled) {
        verbose_logging_ = enabled;
    }

    /**
     * @brief Create standard configuration test set per DO-178C
     * @return Vector of standard flight configurations
     */
    static std::vector<FlightConfiguration> createStandardConfigurations();

    /**
     * @brief Create standard flight condition test set
     * @return Vector of standard flight conditions
     */
    static std::vector<FlightCondition> createStandardConditions();

    /**
     * @brief Create corner case configurations for boundary testing
     * @return Vector of corner case configurations
     */
    static std::vector<FlightConfiguration> createCornerCaseConfigurations();

    /**
     * @brief Create critical flight conditions for boundary testing
     * @return Vector of critical flight conditions
     */
    static std::vector<FlightCondition> createCriticalConditions();

private:
    AircraftConfiguration aircraft_config_;
    bool verbose_logging_;
    std::function<void(const ThresholdAccuracyMeasurement&)> monitoring_callback_;

    /**
     * @brief Create aircraft state from configuration and condition
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @param aoa_deg Current angle of attack
     * @return Aircraft state
     */
    AircraftState createStateFromConfig(
        const FlightConfiguration& flight_config,
        const FlightCondition& condition,
        double aoa_deg) const;

    /**
     * @brief Detect warning activation point through AoA sweep
     * @param sps Stall Protection System
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @param test_config Test configuration
     * @return Measured AoA at warning activation (-1.0 if no warning)
     */
    double detectWarningActivationAoA(
        StallProtectionSystem* sps,
        const FlightConfiguration& flight_config,
        const FlightCondition& condition,
        const TestConfiguration& test_config) const;

    /**
     * @brief Detect actual stall AoA through AoA sweep
     * @param sps Stall Protection System
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @param test_config Test configuration
     * @return Measured actual stall AoA
     */
    double detectActualStallAoA(
        StallProtectionSystem* sps,
        const FlightConfiguration& flight_config,
        const FlightCondition& condition,
        const TestConfiguration& test_config) const;

    /**
     * @brief Calculate configuration-adjusted stall AoA
     * @param flight_config Flight configuration
     * @param condition Flight condition
     * @return Adjusted stall AoA in degrees
     */
    double calculateConfigurationStallAoA(
        const FlightConfiguration& flight_config,
        const FlightCondition& condition) const;

    /**
     * @brief Calculate design warning margin for configuration
     * @param flight_config Flight configuration
     * @return Design warning margin in degrees
     */
    double calculateDesignWarningMargin(
        const FlightConfiguration& flight_config) const;

    /**
     * @brief Log validation progress
     * @param message Log message
     */
    void logProgress(const std::string& message) const;

    /**
     * @brief Calculate statistics from results vector
     * @param results Vector of validation results
     * @return Calculated statistics
     */
    ValidationStatistics calculateStatistics(
        const std::vector<ValidationResult>& results) const;
};

} // namespace ap

#endif // SPS_WARNING_THRESHOLD_ACCURACY_VALIDATOR_H
