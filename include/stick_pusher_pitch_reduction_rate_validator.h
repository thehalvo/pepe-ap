#ifndef STICK_PUSHER_PITCH_REDUCTION_RATE_VALIDATOR_H
#define STICK_PUSHER_PITCH_REDUCTION_RATE_VALIDATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "stall_protection.h"
#include "actuator_interface.h"
#include <chrono>
#include <memory>
#include <vector>
#include <string>
#include <map>

namespace ap {

/**
 * @brief Stick Pusher Pitch Reduction Rate Validator
 *
 * Validates that the stick pusher mechanism achieves the required minimum
 * pitch reduction rate of 2 degrees per second from approach-to-stall conditions.
 *
 * @requirement [PR-SP-04] The stick pusher shall command pitch reduction sufficient
 *              to decrease angle-of-attack by at least 2 degrees per second from
 *              approach-to-stall condition.
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce angle-of-attack
 *              by at least 2 degrees per second from approach-to-stall condition.
 *
 * This validator performs hardware-in-the-loop validation of:
 * - Actual achieved pitch reduction rate from stick pusher activation
 * - Pitch rate response time from command to aircraft response
 * - Sustained pitch reduction rate over time
 * - Pitch reduction rate across various approach-to-stall conditions
 *
 * DAL: A (catastrophic failure condition - inadequate stall protection)
 */
class StickPusherPitchReductionRateValidator {
public:
    /**
     * @brief Minimum required pitch reduction rate per PR-SP-04
     */
    static constexpr double MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC = 2.0;

    /**
     * @brief Tolerance for pitch reduction rate measurement
     */
    static constexpr double PITCH_RATE_TOLERANCE_DEG_SEC = 0.1;

    /**
     * @brief Maximum time allowed to achieve target rate after activation
     */
    static constexpr double MAX_RESPONSE_TIME_MS = 500.0;

    /**
     * @brief Minimum sustained rate duration for compliance
     */
    static constexpr double MIN_SUSTAINED_DURATION_SEC = 2.0;

    /**
     * @brief Approach-to-stall test condition
     */
    struct ApproachToStallCondition {
        double initial_aoa_deg;           // Initial angle of attack
        double stall_aoa_deg;             // Stall angle of attack
        double aoa_margin_deg;            // Margin to stall
        double airspeed_kts;              // Airspeed in knots
        double altitude_ft;               // Altitude in feet
        double weight_lbs;                // Aircraft weight
        double cg_position_mac;           // CG position as % MAC
        double flap_position_deg;         // Flap position
        bool gear_extended;               // Gear state
        double pitch_rate_deg_sec;        // Initial pitch rate
        double bank_angle_deg;            // Bank angle
        std::string condition_name;       // Descriptive name

        ApproachToStallCondition()
            : initial_aoa_deg(14.0)
            , stall_aoa_deg(15.0)
            , aoa_margin_deg(1.0)
            , airspeed_kts(120.0)
            , altitude_ft(5000.0)
            , weight_lbs(160000.0)
            , cg_position_mac(0.25)
            , flap_position_deg(0.0)
            , gear_extended(false)
            , pitch_rate_deg_sec(0.0)
            , bank_angle_deg(0.0)
            , condition_name("Default") {}
    };

    /**
     * @brief Pitch reduction rate measurement sample
     */
    struct PitchRateSample {
        std::chrono::steady_clock::time_point timestamp;
        double aoa_deg;                   // Angle of attack
        double pitch_deg;                 // Pitch angle
        double pitch_rate_deg_sec;        // Pitch rate
        double aoa_rate_deg_sec;          // AoA rate
        double elevator_command;          // Normalized elevator command (-1 to 1)
        double pusher_force;              // Normalized pusher force command (0 to 1)
        bool pusher_active;               // Pusher active status
    };

    /**
     * @brief Validation result for a single test condition
     */
    struct ValidationResult {
        ApproachToStallCondition test_condition;
        std::vector<PitchRateSample> samples;

        // Timing metrics
        double response_time_ms;          // Time to achieve target rate
        double time_to_90_percent_rate_ms;// Time to 90% of target rate
        double pusher_activation_time_ms; // Time from critical AoA to pusher activation

        // Rate metrics
        double peak_pitch_reduction_rate; // Maximum achieved reduction rate
        double average_pitch_reduction_rate;// Average reduction rate
        double sustained_rate_duration_sec;// Duration rate was sustained
        double initial_pitch_rate;        // Pitch rate at activation
        double final_pitch_rate;          // Pitch rate at end of test

        // AoA metrics
        double initial_aoa;               // AoA at start
        double final_aoa;                 // AoA at end
        double total_aoa_reduction;       // Total AoA reduced
        double average_aoa_reduction_rate;// Average AoA reduction rate

        // Compliance status
        bool meets_2_deg_sec_requirement; // Meets PR-SP-04 requirement
        bool meets_response_time;         // Response time compliance
        bool meets_sustained_duration;    // Sustained rate compliance
        bool overall_compliant;           // Overall compliance

        // Failure analysis
        std::vector<std::string> failures;
        std::vector<std::string> warnings;
        std::string compliance_notes;

        ValidationResult()
            : response_time_ms(0.0)
            , time_to_90_percent_rate_ms(0.0)
            , pusher_activation_time_ms(0.0)
            , peak_pitch_reduction_rate(0.0)
            , average_pitch_reduction_rate(0.0)
            , sustained_rate_duration_sec(0.0)
            , initial_pitch_rate(0.0)
            , final_pitch_rate(0.0)
            , initial_aoa(0.0)
            , final_aoa(0.0)
            , total_aoa_reduction(0.0)
            , average_aoa_reduction_rate(0.0)
            , meets_2_deg_sec_requirement(false)
            , meets_response_time(false)
            , meets_sustained_duration(false)
            , overall_compliant(false) {}
    };

    /**
     * @brief Aggregate validation statistics
     */
    struct ValidationStatistics {
        size_t total_conditions_tested;
        size_t conditions_passed;
        size_t conditions_failed;
        double pass_rate_percentage;

        // Rate statistics
        double min_achieved_rate;
        double max_achieved_rate;
        double average_achieved_rate;
        double rate_std_deviation;

        // Response time statistics
        double min_response_time_ms;
        double max_response_time_ms;
        double average_response_time_ms;

        // Compliance summary
        double rate_compliance_percentage;
        double timing_compliance_percentage;
        double sustained_compliance_percentage;

        // All results
        std::vector<ValidationResult> all_results;

        // Configuration coverage
        std::map<std::string, double> configuration_coverage;

        // Certification status
        bool meets_certification_requirements;
        std::string certification_status;
        std::vector<std::string> open_issues;

        ValidationStatistics()
            : total_conditions_tested(0)
            , conditions_passed(0)
            , conditions_failed(0)
            , pass_rate_percentage(0.0)
            , min_achieved_rate(0.0)
            , max_achieved_rate(0.0)
            , average_achieved_rate(0.0)
            , rate_std_deviation(0.0)
            , min_response_time_ms(0.0)
            , max_response_time_ms(0.0)
            , average_response_time_ms(0.0)
            , rate_compliance_percentage(0.0)
            , timing_compliance_percentage(0.0)
            , sustained_compliance_percentage(0.0)
            , meets_certification_requirements(false)
            , certification_status("NOT VALIDATED") {}
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit StickPusherPitchReductionRateValidator(const AircraftConfiguration& config);

    /**
     * @brief Destructor
     */
    ~StickPusherPitchReductionRateValidator() = default;

    /**
     * @brief Validate pitch reduction rate for a single approach-to-stall condition
     * @param sps Stall Protection System instance
     * @param pusher_interface Stick pusher hardware interface (optional for HIL)
     * @param condition Approach-to-stall test condition
     * @return Validation result
     */
    ValidationResult validateCondition(
        StallProtectionSystem* sps,
        StickPusherInterface* pusher_interface,
        const ApproachToStallCondition& condition);

    /**
     * @brief Validate pitch reduction rate across standard approach-to-stall conditions
     * @param sps Stall Protection System instance
     * @param pusher_interface Stick pusher hardware interface (optional)
     * @return Aggregate validation statistics
     */
    ValidationStatistics validateStandardConditions(
        StallProtectionSystem* sps,
        StickPusherInterface* pusher_interface = nullptr);

    /**
     * @brief Validate pitch reduction rate with custom conditions
     * @param sps Stall Protection System instance
     * @param pusher_interface Stick pusher hardware interface (optional)
     * @param conditions Vector of approach-to-stall conditions
     * @return Aggregate validation statistics
     */
    ValidationStatistics validateCustomConditions(
        StallProtectionSystem* sps,
        StickPusherInterface* pusher_interface,
        const std::vector<ApproachToStallCondition>& conditions);

    /**
     * @brief Generate DO-178C certification report
     * @param stats Validation statistics
     * @return Formatted certification report
     */
    std::string generateCertificationReport(const ValidationStatistics& stats) const;

    /**
     * @brief Generate detailed test report
     * @param result Individual validation result
     * @return Formatted test report
     */
    std::string generateTestReport(const ValidationResult& result) const;

    /**
     * @brief Generate HIL test report
     * @param stats Validation statistics
     * @return Formatted HIL test report
     */
    std::string generateHILTestReport(const ValidationStatistics& stats) const;

    /**
     * @brief Create standard approach-to-stall conditions for testing
     * @return Vector of standard test conditions
     */
    static std::vector<ApproachToStallCondition> createStandardConditions();

    /**
     * @brief Create configuration-specific approach-to-stall conditions
     * @return Vector of configuration test conditions
     */
    static std::vector<ApproachToStallCondition> createConfigurationConditions();

    /**
     * @brief Create altitude sweep approach-to-stall conditions
     * @param altitudes Vector of altitudes to test
     * @return Vector of altitude test conditions
     */
    static std::vector<ApproachToStallCondition> createAltitudeSweepConditions(
        const std::vector<double>& altitudes);

    /**
     * @brief Create bank angle sweep conditions
     * @param bank_angles Vector of bank angles to test
     * @return Vector of bank angle test conditions
     */
    static std::vector<ApproachToStallCondition> createBankAngleSweepConditions(
        const std::vector<double>& bank_angles);

    /**
     * @brief Enable verbose logging
     * @param enabled True to enable verbose output
     */
    void setVerboseLogging(bool enabled) { verbose_logging_ = enabled; }

    /**
     * @brief Set sample rate for data collection
     * @param rate_hz Sample rate in Hz
     */
    void setSampleRate(double rate_hz) { sample_rate_hz_ = rate_hz; }

    /**
     * @brief Set test duration
     * @param duration_sec Test duration in seconds
     */
    void setTestDuration(double duration_sec) { test_duration_sec_ = duration_sec; }

private:
    AircraftConfiguration aircraft_config_;
    bool verbose_logging_;
    double sample_rate_hz_;
    double test_duration_sec_;

    /**
     * @brief Create aircraft state from approach-to-stall condition
     * @param condition Test condition
     * @return Aircraft state
     */
    AircraftState createStateFromCondition(const ApproachToStallCondition& condition) const;

    /**
     * @brief Simulate pitch response to pusher activation
     * @param sps Stall Protection System
     * @param pusher_interface Stick pusher interface (optional)
     * @param state Current aircraft state
     * @param commands Protected commands
     * @param dt Time step
     * @return Updated aircraft state
     */
    AircraftState simulatePitchResponse(
        StallProtectionSystem* sps,
        StickPusherInterface* pusher_interface,
        const AircraftState& state,
        const ControlCommands& commands,
        double dt) const;

    /**
     * @brief Calculate pitch rate from samples
     * @param samples Pitch rate samples
     * @return Calculated pitch reduction rate
     */
    double calculatePitchReductionRate(const std::vector<PitchRateSample>& samples) const;

    /**
     * @brief Calculate AoA reduction rate from samples
     * @param samples Pitch rate samples
     * @return Calculated AoA reduction rate
     */
    double calculateAoAReductionRate(const std::vector<PitchRateSample>& samples) const;

    /**
     * @brief Calculate response time from samples
     * @param samples Pitch rate samples
     * @param target_rate Target pitch reduction rate
     * @return Response time in milliseconds
     */
    double calculateResponseTime(
        const std::vector<PitchRateSample>& samples,
        double target_rate) const;

    /**
     * @brief Calculate sustained rate duration
     * @param samples Pitch rate samples
     * @param min_rate Minimum rate threshold
     * @return Duration rate was sustained
     */
    double calculateSustainedDuration(
        const std::vector<PitchRateSample>& samples,
        double min_rate) const;

    /**
     * @brief Analyze validation result for compliance
     * @param result Validation result to analyze
     */
    void analyzeCompliance(ValidationResult& result) const;

    /**
     * @brief Calculate aggregate statistics from results
     * @param results Vector of validation results
     * @return Aggregate statistics
     */
    ValidationStatistics calculateStatistics(
        const std::vector<ValidationResult>& results) const;

    /**
     * @brief Log progress message
     * @param message Message to log
     */
    void logProgress(const std::string& message) const;

    /**
     * @brief Format rate value for reports
     * @param rate Rate value in deg/sec
     * @return Formatted string
     */
    std::string formatRate(double rate) const;

    /**
     * @brief Format time value for reports
     * @param time_ms Time value in milliseconds
     * @return Formatted string
     */
    std::string formatTime(double time_ms) const;

    /**
     * @brief Get current timestamp string
     * @return Formatted timestamp
     */
    std::string getCurrentTimestamp() const;
};

/**
 * @brief Factory function to create pitch reduction rate validator
 * @param config Aircraft configuration
 * @return Unique pointer to validator
 */
std::unique_ptr<StickPusherPitchReductionRateValidator> createPitchReductionRateValidator(
    const AircraftConfiguration& config);

} // namespace ap

#endif // STICK_PUSHER_PITCH_REDUCTION_RATE_VALIDATOR_H
