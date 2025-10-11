#ifndef SPS_FLIGHT_TEST_ENVIRONMENT_H
#define SPS_FLIGHT_TEST_ENVIRONMENT_H

#include "ap_types.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "atmospheric_conditions.h"
#include "stall_protection_metrics.h"
#include "issue_anomaly_tracker.h"
#include <vector>
#include <memory>
#include <chrono>
#include <functional>
#include <map>
#include <string>

namespace ap {
namespace test {

/**
 * @brief Stall protection test scenario types
 *
 * These scenarios test SPS behavior in various flight conditions
 * per DO-178C/ARP4754A certification requirements
 */
enum class SPSTestScenarioType {
    // Basic stall approach scenarios
    STRAIGHT_AND_LEVEL_STALL,      // Clean configuration stall
    TURNING_STALL,                  // Accelerated stall in turn
    APPROACH_TO_STALL,              // Slow deceleration to stall
    POWER_ON_STALL,                 // High power setting stall
    POWER_OFF_STALL,                // Idle power stall

    // Configuration-specific scenarios
    LANDING_CONFIG_STALL,           // Full flaps/gear down
    TAKEOFF_CONFIG_STALL,           // Takeoff flaps/gear up
    CLEAN_CONFIG_STALL,             // Clean configuration

    // Environmental conditions
    HIGH_ALTITUDE_STALL,            // Reduced stall margin
    TURBULENCE_STALL,              // Stall in turbulence
    WINDSHEAR_STALL,               // Windshear encounter
    ICING_CONDITIONS_STALL,        // Performance degradation

    // Multi-engine scenarios
    ASYMMETRIC_THRUST_STALL,       // Engine failure
    VMC_APPROACH,                  // Minimum control speed

    // Special conditions
    T_TAIL_DEEP_STALL,             // T-tail specific
    DYNAMIC_STALL,                 // Rapid pitch rate
    SECONDARY_STALL,               // Post-recovery stall

    // Edge cases for nuisance testing
    NORMAL_MANEUVERING,            // Should not activate
    TURBULENCE_ENCOUNTER,          // Should filter properly
    CONFIGURATION_TRANSITION,      // Flap/gear changes
    GO_AROUND_MANEUVER,           // Rapid power/config change
    MOUNTAIN_WAVE,                // Vertical gusts
    GROUND_EFFECT_LANDING         // Near ground operations
};

/**
 * @brief Test scenario configuration for stall protection
 */
struct SPSTestScenarioConfig {
    SPSTestScenarioType type;
    std::string name;
    std::string description;

    // Initial flight conditions
    double initial_altitude_ft;
    double initial_airspeed_kts;
    double initial_aoa_deg;
    double initial_pitch_deg;
    double initial_bank_deg;
    double initial_power_setting;  // 0.0 to 1.0

    // Aircraft configuration
    double flap_position_deg;
    double weight_lbs;
    double cg_percent_mac;
    bool gear_extended;
    int engines_operating;

    // Environmental conditions
    AtmosphericConditions atmospheric;
    double wind_speed_kts;
    double wind_direction_deg;
    double turbulence_intensity;    // 0.0 to 1.0
    bool icing_conditions;
    double ice_accumulation_factor; // 0.0 to 1.0

    // Test execution parameters
    std::vector<std::pair<double, ControlCommands>> pilot_inputs;
    double test_duration_seconds;
    double data_rate_hz;

    // Expected outcomes for validation
    double expected_warning_aoa_deg;
    double expected_pusher_aoa_deg;
    double expected_warning_lead_time_sec;
    double expected_recovery_time_sec;
    bool expect_nuisance_activation;

    // Safety limits for test
    double max_aoa_deg;
    double min_airspeed_kts;
    double max_bank_deg;
    double min_altitude_agl_ft;
};

/**
 * @brief Test execution data point
 */
struct SPSTestDataPoint {
    double time_seconds;
    AircraftState aircraft_state;
    ControlCommands pilot_commands;
    ControlCommands protected_commands;
    StallProtectionState sps_state;
    StickShakerStatus stick_shaker;
    StickPusherStatus stick_pusher;
    double aoa_margin_deg;
    double speed_margin_kts;
    double response_time_ms;
    bool requirements_met;
    std::string validation_notes;
};

/**
 * @brief Test execution result
 */
struct SPSTestResult {
    SPSTestScenarioConfig scenario;
    std::vector<SPSTestDataPoint> data_points;

    // Performance metrics
    double actual_warning_aoa_deg;
    double actual_pusher_aoa_deg;
    double actual_warning_lead_time_sec;
    double actual_recovery_time_sec;
    double max_response_time_ms;
    double avg_response_time_ms;

    // Compliance metrics
    bool warning_margin_met;         // 5-knot margin requirement
    bool warning_duration_met;       // 3-second warning requirement
    bool pusher_timing_met;         // 1-second activation requirement
    bool aoa_reduction_rate_met;    // 2°/sec reduction requirement

    // Nuisance metrics
    bool nuisance_activation_occurred;
    int false_activations;
    double nuisance_score;          // 0.0 (good) to 1.0 (bad)

    // Overall assessment
    bool test_passed;
    std::vector<std::string> failures;
    std::vector<std::string> warnings;
    std::string certification_evidence_path;
};

/**
 * @brief Safe flight test environment for stall protection
 *
 * Provides controlled simulation environment for testing stall protection
 * system behavior without actual flight risks
 *
 * DAL: A (critical for certification)
 */
class SPSFlightTestEnvironment {
public:
    SPSFlightTestEnvironment();
    ~SPSFlightTestEnvironment();

    /**
     * @brief Initialize the test environment
     * @param config Aircraft configuration
     * @param sps Stall protection system instance
     * @param metrics Metrics collection instance
     * @return Success status
     */
    bool initialize(const AircraftConfiguration& config,
                   std::shared_ptr<StallProtectionSystem> sps,
                   std::shared_ptr<StallProtectionMetrics> metrics);

    /**
     * @brief Execute a single test scenario
     * @param scenario Test scenario configuration
     * @return Test execution result
     */
    SPSTestResult executeScenario(const SPSTestScenarioConfig& scenario);

    /**
     * @brief Execute all certification test scenarios
     * @return Vector of test results
     */
    std::vector<SPSTestResult> executeAllCertificationScenarios();

    /**
     * @brief Generate standard test scenarios
     * @return Vector of test configurations
     */
    std::vector<SPSTestScenarioConfig> generateCertificationScenarios();

    /**
     * @brief Generate nuisance testing scenarios
     * @return Vector of test configurations for nuisance validation
     */
    std::vector<SPSTestScenarioConfig> generateNuisanceTestScenarios();

    /**
     * @brief Set safety monitor callback
     * @param callback Function called if safety limits exceeded
     */
    void setSafetyMonitorCallback(
        std::function<void(const SPSTestDataPoint&)> callback);

    /**
     * @brief Set real-time monitoring callback
     * @param callback Function called for each data point
     */
    void setMonitoringCallback(
        std::function<void(const SPSTestDataPoint&)> callback);

    /**
     * @brief Enable flight dynamics model
     * @param model_type Type of dynamics model to use
     */
    void enableFlightDynamicsModel(const std::string& model_type);

    /**
     * @brief Validate test results against requirements
     * @param results Test results to validate
     * @return Certification compliance report
     */
    std::map<std::string, bool> validateCertificationRequirements(
        const std::vector<SPSTestResult>& results);

    /**
     * @brief Generate certification evidence package
     * @param results Test results
     * @param output_path Path for evidence files
     * @return Success status
     */
    bool generateCertificationEvidence(
        const std::vector<SPSTestResult>& results,
        const std::string& output_path);

    /**
     * @brief Set anomaly tracker for issue reporting
     * @param tracker Anomaly tracker instance
     */
    void setAnomalyTracker(
        std::shared_ptr<certification::IssueAnomalyTracker> tracker);

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;

    // Internal simulation methods
    AircraftState simulateAerodynamics(
        const AircraftState& current,
        const ControlCommands& commands,
        const SPSTestScenarioConfig& scenario,
        double dt);

    void applyEnvironmentalEffects(
        AircraftState& state,
        const SPSTestScenarioConfig& scenario,
        double time_seconds);

    void injectTurbulence(
        AircraftState& state,
        double intensity,
        double time_seconds);

    void applyIcingEffects(
        AircraftState& state,
        double ice_factor);

    bool checkSafetyLimits(
        const AircraftState& state,
        const SPSTestScenarioConfig& scenario);

    void recordTestPoint(
        SPSTestDataPoint& point,
        const AircraftState& state,
        const ControlCommands& pilot_cmd,
        const ControlCommands& protected_cmd,
        const StallProtectionSystem& sps);

    void analyzeTestResults(
        SPSTestResult& result,
        const std::vector<SPSTestDataPoint>& data_points);

    void detectNuisanceActivations(
        SPSTestResult& result,
        const std::vector<SPSTestDataPoint>& data_points);
};

/**
 * @brief Factory for creating standard test scenarios
 */
class SPSTestScenarioFactory {
public:
    // Basic stall scenarios
    static SPSTestScenarioConfig createStraightAndLevelStall();
    static SPSTestScenarioConfig createTurningStall();
    static SPSTestScenarioConfig createApproachToStall();
    static SPSTestScenarioConfig createPowerOnStall();
    static SPSTestScenarioConfig createPowerOffStall();

    // Configuration scenarios
    static SPSTestScenarioConfig createLandingConfigStall();
    static SPSTestScenarioConfig createTakeoffConfigStall();
    static SPSTestScenarioConfig createCleanConfigStall();

    // Environmental scenarios
    static SPSTestScenarioConfig createHighAltitudeStall();
    static SPSTestScenarioConfig createTurbulenceStall();
    static SPSTestScenarioConfig createWindshearStall();
    static SPSTestScenarioConfig createIcingStall();

    // Multi-engine scenarios
    static SPSTestScenarioConfig createAsymmetricThrustStall();
    static SPSTestScenarioConfig createVMCApproach();

    // Special scenarios
    static SPSTestScenarioConfig createTTailDeepStall();
    static SPSTestScenarioConfig createDynamicStall();
    static SPSTestScenarioConfig createSecondaryStall();

    // Nuisance test scenarios
    static SPSTestScenarioConfig createNormalManeuvering();
    static SPSTestScenarioConfig createTurbulenceEncounter();
    static SPSTestScenarioConfig createConfigurationTransition();
    static SPSTestScenarioConfig createGoAroundManeuver();
    static SPSTestScenarioConfig createMountainWave();
    static SPSTestScenarioConfig createGroundEffectLanding();

    // Comprehensive test suites
    static std::vector<SPSTestScenarioConfig> createAllCertificationScenarios();
    static std::vector<SPSTestScenarioConfig> createAllNuisanceScenarios();
};

/**
 * @brief Test result analyzer for certification compliance
 */
class SPSTestResultAnalyzer {
public:
    /**
     * @brief Analyze warning margin compliance (5-knot requirement)
     * @param result Test result to analyze
     * @return Detailed compliance report
     */
    static std::map<std::string, double> analyzeWarningMarginCompliance(
        const SPSTestResult& result);

    /**
     * @brief Analyze warning duration compliance (3-second requirement)
     * @param result Test result to analyze
     * @return Detailed compliance report
     */
    static std::map<std::string, double> analyzeWarningDurationCompliance(
        const SPSTestResult& result);

    /**
     * @brief Analyze pusher timing compliance (1-second requirement)
     * @param result Test result to analyze
     * @return Detailed compliance report
     */
    static std::map<std::string, double> analyzePusherTimingCompliance(
        const SPSTestResult& result);

    /**
     * @brief Analyze AoA reduction rate (2°/second requirement)
     * @param result Test result to analyze
     * @return Detailed compliance report
     */
    static std::map<std::string, double> analyzeAoAReductionCompliance(
        const SPSTestResult& result);

    /**
     * @brief Generate DO-178C compliance evidence
     * @param results All test results
     * @return Compliance evidence document
     */
    static std::string generateDO178CEvidence(
        const std::vector<SPSTestResult>& results);
};

} // namespace test
} // namespace ap

#endif // SPS_FLIGHT_TEST_ENVIRONMENT_H