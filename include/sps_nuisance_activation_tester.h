#ifndef SPS_NUISANCE_ACTIVATION_TESTER_H
#define SPS_NUISANCE_ACTIVATION_TESTER_H

#include "ap_types.h"
#include "stall_protection.h"
#include "stall_protection_metrics.h"
#include "sps_flight_test_environment.h"
#include <vector>
#include <memory>
#include <chrono>
#include <map>
#include <functional>
#include <string>

namespace ap {
namespace test {

/**
 * @brief Nuisance activation test categories
 */
enum class NuisanceTestCategory {
    TURBULENCE_FILTERING,        // Tests filter effectiveness in turbulence
    MANEUVER_SUPPRESSION,        // Tests suppression during normal maneuvers
    SENSOR_NOISE_REJECTION,      // Tests handling of noisy sensors
    CONFIGURATION_TRANSITIONS,   // Tests during flap/gear changes
    ATMOSPHERIC_DISTURBANCES,    // Tests in wind shear, gusts
    GROUND_PROXIMITY,            // Tests near ground effects
    RAPID_CONTROL_INPUTS,        // Tests pilot-induced oscillations
    FALSE_STALL_CONDITIONS       // Tests edge cases that look like stalls
};

/**
 * @brief Nuisance test configuration
 */
struct NuisanceTestConfig {
    NuisanceTestCategory category;
    std::string test_name;
    std::string description;

    // Test parameters
    double duration_seconds;
    double sampling_rate_hz;

    // Environmental parameters
    double turbulence_intensity;      // 0.0 to 1.0
    double sensor_noise_level;        // 0.0 to 1.0
    double gust_magnitude_kts;
    double wind_shear_gradient;       // kts per 100ft

    // Maneuver parameters
    std::vector<std::pair<double, ControlCommands>> control_sequence;
    double max_control_rate;          // Control surface rate limits

    // Expected behavior
    bool expect_activation;           // Should SPS activate?
    double acceptable_nuisance_rate;  // Max acceptable false positive rate
    double max_activation_duration;   // Max time SPS should be active
};

/**
 * @brief Nuisance test result
 */
struct NuisanceTestResult {
    NuisanceTestConfig config;

    // Activation statistics
    int total_samples;
    int activation_samples;
    double activation_rate;
    double max_continuous_activation_sec;
    double total_activation_time_sec;

    // False positive analysis
    int false_positives;
    int true_negatives;
    double false_positive_rate;
    double specificity;

    // Timing analysis
    double avg_activation_delay_ms;
    double avg_deactivation_delay_ms;
    double activation_flapping_rate;  // State changes per minute

    // Performance metrics
    double filter_effectiveness;      // 0.0 to 1.0
    double suppression_quality;       // 0.0 to 1.0
    double overall_score;            // 0.0 to 1.0 (1.0 is best)

    // Detailed timeline
    std::vector<std::pair<double, StallProtectionState>> state_timeline;
    std::vector<std::pair<double, std::string>> event_log;

    // Test verdict
    bool passed;
    std::vector<std::string> failures;
    std::vector<std::string> warnings;
};

/**
 * @brief Comprehensive nuisance activation testing system
 *
 * Tests SPS behavior in conditions that should NOT trigger activation
 * to minimize pilot annoyance and maintain system credibility
 *
 * DAL: B (important for pilot acceptance and safety)
 */
class SPSNuisanceActivationTester {
public:
    SPSNuisanceActivationTester();
    ~SPSNuisanceActivationTester();

    /**
     * @brief Initialize the tester
     * @param sps Stall protection system to test
     * @param metrics Metrics collection system
     * @param test_env Flight test environment
     * @return Success status
     */
    bool initialize(std::shared_ptr<StallProtectionSystem> sps,
                   std::shared_ptr<StallProtectionMetrics> metrics,
                   std::shared_ptr<SPSFlightTestEnvironment> test_env);

    /**
     * @brief Execute single nuisance test
     * @param config Test configuration
     * @return Test result
     */
    NuisanceTestResult executeTest(const NuisanceTestConfig& config);

    /**
     * @brief Execute comprehensive nuisance test suite
     * @return Vector of test results
     */
    std::vector<NuisanceTestResult> executeComprehensiveSuite();

    /**
     * @brief Generate standard nuisance test configurations
     * @return Vector of test configs
     */
    std::vector<NuisanceTestConfig> generateStandardTests();

    /**
     * @brief Analyze nuisance activation patterns
     * @param results Test results to analyze
     * @return Analysis report
     */
    std::map<std::string, double> analyzeNuisancePatterns(
        const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Generate nuisance mitigation recommendations
     * @param results Test results
     * @return Recommendations for filter tuning
     */
    std::vector<std::string> generateMitigationRecommendations(
        const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Calculate overall nuisance score
     * @param results All test results
     * @return Score from 0.0 (worst) to 1.0 (best)
     */
    double calculateOverallNuisanceScore(
        const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Set real-time monitoring callback
     * @param callback Function called during test execution
     */
    void setMonitoringCallback(
        std::function<void(double time, StallProtectionState state, const std::string& event)> callback);

    /**
     * @brief Export test results to file
     * @param results Test results
     * @param filepath Output file path
     * @return Success status
     */
    bool exportResults(const std::vector<NuisanceTestResult>& results,
                      const std::string& filepath);

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;

    // Test execution helpers
    AircraftState generateTestState(const NuisanceTestConfig& config,
                                   double time_seconds);

    void injectSensorNoise(AircraftState& state,
                          double noise_level,
                          double time_seconds);

    void simulateTurbulence(AircraftState& state,
                           double intensity,
                           double time_seconds);

    void applyControlSequence(ControlCommands& commands,
                             const NuisanceTestConfig& config,
                             double time_seconds);

    void analyzeActivationPattern(NuisanceTestResult& result,
                                 const std::vector<std::pair<double, StallProtectionState>>& timeline);

    double calculateFilterEffectiveness(const NuisanceTestResult& result);

    double calculateSuppressionQuality(const NuisanceTestResult& result);
};

/**
 * @brief Factory for creating nuisance test configurations
 */
class NuisanceTestFactory {
public:
    // Turbulence tests
    static NuisanceTestConfig createLightTurbulenceTest();
    static NuisanceTestConfig createModerateTurbulenceTest();
    static NuisanceTestConfig createSevereTurbulenceTest();
    static NuisanceTestConfig createMountainWaveTest();

    // Maneuver tests
    static NuisanceTestConfig createNormalTurnTest();
    static NuisanceTestConfig createRapidRollReversalTest();
    static NuisanceTestConfig createPullUpPushOverTest();
    static NuisanceTestConfig createAerobaticManeuverTest();

    // Configuration change tests
    static NuisanceTestConfig createFlapExtensionTest();
    static NuisanceTestConfig createGearExtensionTest();
    static NuisanceTestConfig createGoAroundTest();
    static NuisanceTestConfig createSpeedbrakeDeploymentTest();

    // Sensor noise tests
    static NuisanceTestConfig createAoASensorNoiseTest();
    static NuisanceTestConfig createPitotStaticNoiseTest();
    static NuisanceTestConfig createIMUSensorDriftTest();
    static NuisanceTestConfig createIntermittentSensorFailureTest();

    // Atmospheric tests
    static NuisanceTestConfig createWindShearTest();
    static NuisanceTestConfig createMicroburstTest();
    static NuisanceTestConfig createWakeVortexTest();
    static NuisanceTestConfig createGroundEffectTest();

    // Combined scenarios
    static NuisanceTestConfig createTurbulentApproachTest();
    static NuisanceTestConfig createGustyLandingTest();
    static NuisanceTestConfig createHighAltitudeCruiseTest();
    static NuisanceTestConfig createLowLevelFlightTest();

    // Comprehensive test suite
    static std::vector<NuisanceTestConfig> createComprehensiveSuite();
};

/**
 * @brief Nuisance metric calculator
 */
class NuisanceMetricCalculator {
public:
    /**
     * @brief Calculate nuisance index
     * @param activation_rate Rate of activations
     * @param false_positive_rate Rate of false positives
     * @param flapping_rate Rate of state changes
     * @return Nuisance index (0.0 = no nuisance, 1.0 = maximum nuisance)
     */
    static double calculateNuisanceIndex(double activation_rate,
                                       double false_positive_rate,
                                       double flapping_rate);

    /**
     * @brief Calculate pilot acceptance score
     * @param nuisance_index Overall nuisance index
     * @param activation_duration Average activation duration
     * @param warning_lead_time Average warning lead time
     * @return Acceptance score (0.0 = unacceptable, 1.0 = excellent)
     */
    static double calculatePilotAcceptanceScore(double nuisance_index,
                                               double activation_duration,
                                               double warning_lead_time);

    /**
     * @brief Determine if nuisance level meets requirements
     * @param results Test results
     * @return True if requirements met
     */
    static bool meetsNuisanceRequirements(const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Generate nuisance report summary
     * @param results Test results
     * @return Summary report
     */
    static std::string generateNuisanceSummary(const std::vector<NuisanceTestResult>& results);
};

/**
 * @brief Advanced nuisance pattern analyzer
 */
class NuisancePatternAnalyzer {
public:
    /**
     * @brief Identify common nuisance triggers
     * @param results Multiple test results
     * @return Map of trigger patterns to occurrence counts
     */
    static std::map<std::string, int> identifyCommonTriggers(
        const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Analyze temporal patterns
     * @param result Single test result
     * @return Temporal pattern analysis
     */
    static std::map<std::string, double> analyzeTemporalPatterns(
        const NuisanceTestResult& result);

    /**
     * @brief Correlate nuisance with flight conditions
     * @param results Test results
     * @return Correlation coefficients
     */
    static std::map<std::string, double> correlateWithConditions(
        const std::vector<NuisanceTestResult>& results);

    /**
     * @brief Machine learning-based pattern detection
     * @param training_data Historical test data
     * @param current_result Current test to analyze
     * @return Detected patterns and confidence scores
     */
    static std::vector<std::pair<std::string, double>> detectMLPatterns(
        const std::vector<NuisanceTestResult>& training_data,
        const NuisanceTestResult& current_result);
};

} // namespace test
} // namespace ap

#endif // SPS_NUISANCE_ACTIVATION_TESTER_H