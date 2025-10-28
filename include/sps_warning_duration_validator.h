#ifndef SPS_WARNING_DURATION_VALIDATOR_H
#define SPS_WARNING_DURATION_VALIDATOR_H

#include "ap_types.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <string>
#include <memory>

namespace ap {

/**
 * @brief SPS Warning Duration Validator
 *
 * Provides explicit validation of the 3-second warning duration requirement
 * under nominal flight conditions per Section 5.2:
 * "The system shall maintain at least a 3-second warning prior to entering
 * a fully stalled condition, under nominal flight conditions."
 *
 * This validator runs approach-to-stall scenarios under nominal conditions
 * and measures the actual warning duration to ensure certification compliance.
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSWarningDurationValidator {
public:
    /**
     * @brief Nominal flight conditions definition
     */
    struct NominalConditions {
        double altitude_ft;             // Altitude in feet (MSL)
        double temperature_c;           // Temperature in Celsius
        double turbulence_level;        // Turbulence level (0.0 = none, 1.0 = severe)
        double wind_speed_kts;          // Wind speed in knots
        double ice_contamination;       // Ice contamination factor (0.0 = none)
        double thrust_asymmetry;        // Thrust asymmetry factor (0.0 = symmetric)

        // Default nominal conditions
        NominalConditions()
            : altitude_ft(10000.0)
            , temperature_c(15.0)
            , turbulence_level(0.0)
            , wind_speed_kts(0.0)
            , ice_contamination(0.0)
            , thrust_asymmetry(0.0) {}

        bool isNominal() const {
            return (turbulence_level < 0.1) &&
                   (ice_contamination < 0.1) &&
                   (thrust_asymmetry < 0.1) &&
                   (wind_speed_kts < 10.0);
        }
    };

    /**
     * @brief Approach-to-stall scenario configuration
     */
    struct ApproachScenario {
        double initial_airspeed_kts;     // Starting airspeed
        double deceleration_rate_kts_sec; // Rate of speed reduction
        double initial_aoa_deg;          // Starting angle of attack
        double aoa_rate_deg_sec;         // Rate of AoA increase
        NominalConditions conditions;    // Flight conditions
        std::string scenario_name;       // Descriptive name

        ApproachScenario()
            : initial_airspeed_kts(150.0)
            , deceleration_rate_kts_sec(2.0)
            , initial_aoa_deg(5.0)
            , aoa_rate_deg_sec(1.0)
            , scenario_name("Default") {}
    };

    /**
     * @brief Warning duration measurement result
     */
    struct WarningDurationResult {
        std::string scenario_name;                        // Scenario identifier
        bool warning_activated;                           // Whether warning was activated
        std::chrono::steady_clock::time_point warning_start;  // When warning started
        std::chrono::steady_clock::time_point stall_entry;    // When stall was entered
        double warning_duration_sec;                      // Actual warning duration
        double required_duration_sec;                     // Required duration (3.0s)
        bool meets_requirement;                           // Whether requirement is met
        double margin_sec;                                // Margin above/below requirement
        NominalConditions conditions;                     // Conditions during test
        double warning_airspeed_kts;                      // Airspeed when warning activated
        double stall_airspeed_kts;                        // Airspeed at stall entry
        double warning_aoa_deg;                           // AoA when warning activated
        double stall_aoa_deg;                             // AoA at stall entry
        std::string failure_reason;                       // Reason for failure (if any)
    };

    /**
     * @brief Validation statistics across multiple scenarios
     */
    struct ValidationStatistics {
        size_t total_scenarios;              // Total scenarios tested
        size_t passed_scenarios;             // Scenarios meeting requirement
        size_t failed_scenarios;             // Scenarios failing requirement
        double pass_percentage;              // Pass rate percentage
        double average_duration_sec;         // Average warning duration
        double min_duration_sec;             // Minimum duration observed
        double max_duration_sec;             // Maximum duration observed
        double average_margin_sec;           // Average margin above requirement
        std::vector<WarningDurationResult> all_results;  // All test results
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit SPSWarningDurationValidator(const AircraftConfiguration& config);

    /**
     * @brief Validate warning duration for a specific scenario
     * @param sps Stall Protection System to test
     * @param scenario Approach-to-stall scenario
     * @return Warning duration measurement result
     */
    WarningDurationResult validateScenario(
        StallProtectionSystem* sps,
        const ApproachScenario& scenario);

    /**
     * @brief Validate warning duration across multiple nominal scenarios
     * @param sps Stall Protection System to test
     * @return Validation statistics
     */
    ValidationStatistics validateMultipleScenarios(StallProtectionSystem* sps);

    /**
     * @brief Validate warning duration with custom scenarios
     * @param sps Stall Protection System to test
     * @param scenarios Vector of scenarios to test
     * @return Validation statistics
     */
    ValidationStatistics validateCustomScenarios(
        StallProtectionSystem* sps,
        const std::vector<ApproachScenario>& scenarios);

    /**
     * @brief Generate certification report
     * @param stats Validation statistics
     * @return Formatted certification report
     */
    std::string generateCertificationReport(const ValidationStatistics& stats) const;

    /**
     * @brief Generate detailed test log
     * @param result Individual test result
     * @return Formatted test log
     */
    std::string generateTestLog(const WarningDurationResult& result) const;

    /**
     * @brief Set required warning duration (default 3.0 seconds)
     * @param duration_sec Required duration in seconds
     */
    void setRequiredDuration(double duration_sec) {
        required_duration_sec_ = duration_sec;
    }

    /**
     * @brief Set simulation time step (default 100ms)
     * @param step_sec Time step in seconds
     */
    void setTimeStep(double step_sec) {
        time_step_sec_ = step_sec;
    }

    /**
     * @brief Set maximum simulation time (default 30 seconds)
     * @param max_time_sec Maximum time in seconds
     */
    void setMaxSimulationTime(double max_time_sec) {
        max_simulation_time_sec_ = max_time_sec;
    }

    /**
     * @brief Enable verbose logging
     * @param enabled true to enable verbose output
     */
    void setVerboseLogging(bool enabled) {
        verbose_logging_ = enabled;
    }

    /**
     * @brief Create standard nominal scenario set
     * @return Vector of standard approach scenarios
     */
    static std::vector<ApproachScenario> createStandardNominalScenarios();

    /**
     * @brief Create altitude sweep scenarios
     * @param altitudes Vector of altitudes to test
     * @return Vector of scenarios at different altitudes
     */
    static std::vector<ApproachScenario> createAltitudeSweepScenarios(
        const std::vector<double>& altitudes);

    /**
     * @brief Create configuration sweep scenarios (flaps/gear)
     * @return Vector of scenarios with different configurations
     */
    static std::vector<ApproachScenario> createConfigurationSweepScenarios();

private:
    AircraftConfiguration aircraft_config_;
    double required_duration_sec_;      // Required warning duration (3.0s)
    double time_step_sec_;              // Simulation time step
    double max_simulation_time_sec_;    // Maximum simulation time
    bool verbose_logging_;              // Enable verbose output

    /**
     * @brief Create aircraft state from scenario parameters
     * @param scenario Approach scenario
     * @param elapsed_time Time elapsed in scenario
     * @return Aircraft state
     */
    AircraftState createStateFromScenario(
        const ApproachScenario& scenario,
        double elapsed_time) const;

    /**
     * @brief Check if state represents stalled condition
     * @param sps Stall Protection System
     * @param state Aircraft state
     * @return true if stalled
     */
    bool isStalled(StallProtectionSystem* sps, const AircraftState& state) const;

    /**
     * @brief Check if warning is active
     * @param sps Stall Protection System
     * @return true if warning active
     */
    bool isWarningActive(StallProtectionSystem* sps) const;

    /**
     * @brief Log scenario progress (if verbose enabled)
     * @param message Log message
     */
    void logProgress(const std::string& message) const;

    /**
     * @brief Calculate statistics from results
     * @param results Vector of individual results
     * @return Validation statistics
     */
    ValidationStatistics calculateStatistics(
        const std::vector<WarningDurationResult>& results) const;
};

} // namespace ap

#endif // SPS_WARNING_DURATION_VALIDATOR_H
