#ifndef FEP_SIMULATOR_TEST_FRAMEWORK_H
#define FEP_SIMULATOR_TEST_FRAMEWORK_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "issue_anomaly_tracker.h"
#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <functional>
#include <map>

namespace ap {
namespace test {

/**
 * @brief Edge-of-envelope test scenario types
 *
 * These scenarios test FEP behavior at the limits of the flight envelope
 * per DO-178C certification requirements
 */
enum class EdgeScenarioType {
    COFFIN_CORNER_HIGH_ALTITUDE,     // VMO/MMO vs stall convergence
    WINDSHEAR_APPROACH,              // Rapid energy loss during approach
    WAKE_TURBULENCE_UPSET,           // Extreme attitude recovery
    DUAL_SENSOR_FAILURE,             // Degraded mode operation
    RAPID_CONFIG_CHANGE,             // Go-around configuration changes
    MACH_TUCK_RECOVERY,              // High-speed pitch instability
    ASYMMETRIC_CONFIGURATION,        // Split flaps/asymmetric thrust
    ICING_ENCOUNTER,                 // Performance degradation
    MOUNTAIN_WAVE_TURBULENCE,        // Extreme vertical gusts
    ENGINE_FAILURE_VMIN,             // Single engine minimum speed
    HIGH_ALTITUDE_STALL,             // Reduced stall margin
    LOW_LEVEL_WINDSHEAR,             // Microburst encounter
    CROSSWIND_LIMIT,                 // Maximum crosswind landing
    WEIGHT_AND_BALANCE_LIMIT,        // CG limit operation
    HIGH_DENSITY_ALTITUDE            // Reduced performance
};

/**
 * @brief Test scenario configuration
 */
struct EdgeScenarioConfig {
    EdgeScenarioType type;
    std::string name;
    std::string description;

    // Initial conditions
    double initial_altitude_ft;
    double initial_airspeed_kts;
    double initial_mach;
    double initial_aoa_deg;
    double initial_bank_deg;
    double initial_pitch_deg;

    // Environmental conditions
    double wind_speed_kts;
    double wind_direction_deg;
    double wind_shear_rate_kts_per_100ft;
    double turbulence_intensity;  // 0-1 scale
    double temperature_deviation_c;

    // Aircraft configuration
    double flap_position_deg;
    double weight_lbs;
    double cg_percent_mac;
    bool gear_extended;
    int engines_operating;

    // Failure conditions
    std::vector<std::string> failed_sensors;
    std::vector<std::string> degraded_systems;

    // Test parameters
    double duration_seconds;
    double data_rate_hz;
    std::vector<std::pair<double, ControlCommands>> pilot_inputs;
};

/**
 * @brief Test result data point
 */
struct EdgeTestDataPoint {
    double time_seconds;
    AircraftState aircraft_state;
    ControlCommands pilot_commands;
    ControlCommands protected_commands;
    std::vector<EnvelopeLimit> active_limits;
    std::map<LimitType, ProtectionAction> protection_actions;
    double response_time_ms;
    bool timing_requirement_met;
};

/**
 * @brief Test execution result
 */
struct EdgeTestResult {
    EdgeScenarioConfig scenario;
    std::vector<EdgeTestDataPoint> data_points;

    // Performance metrics
    double max_response_time_ms;
    double avg_response_time_ms;
    double p99_response_time_ms;
    int timing_violations;

    // Safety metrics
    bool envelope_exceeded;
    std::vector<std::string> limit_violations;
    bool recovery_successful;
    double recovery_time_seconds;

    // Certification evidence
    bool requirements_met;
    std::vector<std::string> failed_requirements;
    std::string certification_evidence_path;
};

/**
 * @brief Simulator-based FEP test framework
 *
 * Implements edge-of-envelope test scenarios for DO-178C certification
 *
 * DAL: A (required for certification evidence)
 */
class FEPSimulatorTestFramework {
public:
    FEPSimulatorTestFramework();
    ~FEPSimulatorTestFramework();

    /**
     * @brief Initialize the test framework
     * @param config Aircraft configuration
     * @param fep Flight envelope protection instance
     * @return Success status
     */
    bool initialize(const AircraftConfiguration& config,
                   std::shared_ptr<FlightEnvelopeProtection> fep);

    /**
     * @brief Execute a single edge-of-envelope scenario
     * @param scenario Scenario configuration
     * @return Test execution result
     */
    EdgeTestResult executeScenario(const EdgeScenarioConfig& scenario);

    /**
     * @brief Execute all certification test scenarios
     * @return Vector of test results
     */
    std::vector<EdgeTestResult> executeAllCertificationScenarios();

    /**
     * @brief Generate predefined edge-of-envelope scenarios
     * @return Vector of scenario configurations
     */
    std::vector<EdgeScenarioConfig> generateCertificationScenarios();

    /**
     * @brief Validate test results against requirements
     * @param results Test results to validate
     * @return Certification compliance status
     */
    bool validateCertificationCompliance(const std::vector<EdgeTestResult>& results);

    /**
     * @brief Generate certification report
     * @param results Test results
     * @param output_path Report output path
     * @return Success status
     */
    bool generateCertificationReport(const std::vector<EdgeTestResult>& results,
                                   const std::string& output_path);

    /**
     * @brief Register callback for real-time monitoring
     * @param callback Monitoring callback function
     */
    void registerMonitoringCallback(
        std::function<void(const EdgeTestDataPoint&)> callback);

    /**
     * @brief Set anomaly tracker for issue reporting
     * @param tracker Anomaly tracker instance
     */
    void setAnomalyTracker(
        std::shared_ptr<certification::IssueAnomalyTracker> tracker);

private:
    struct SimulatorState;
    std::unique_ptr<SimulatorState> state_;

    // Internal methods
    AircraftState simulateEnvironment(const AircraftState& current,
                                     const EdgeScenarioConfig& scenario,
                                     double time_seconds);

    void injectSensorFailures(AircraftState& state,
                             const std::vector<std::string>& failures);

    void applyWindEffects(AircraftState& state,
                         const EdgeScenarioConfig& scenario,
                         double time_seconds);

    void applyTurbulence(AircraftState& state,
                        double intensity,
                        double time_seconds);

    bool checkEnvelopeLimits(const AircraftState& state,
                            std::vector<std::string>& violations);

    bool detectRecovery(const std::vector<EdgeTestDataPoint>& data_points,
                       double& recovery_time);

    void recordAnomaly(const std::string& scenario_name,
                      const std::string& issue_description,
                      certification::IssueSeverity severity);
};

/**
 * @brief Factory for creating standard test scenarios
 */
class EdgeScenarioFactory {
public:
    static EdgeScenarioConfig createCoffinCornerScenario();
    static EdgeScenarioConfig createWindshearApproachScenario();
    static EdgeScenarioConfig createWakeTurbulenceScenario();
    static EdgeScenarioConfig createDualSensorFailureScenario();
    static EdgeScenarioConfig createRapidConfigChangeScenario();
    static EdgeScenarioConfig createMachTuckScenario();
    static EdgeScenarioConfig createAsymmetricConfigScenario();
    static EdgeScenarioConfig createIcingEncounterScenario();
    static EdgeScenarioConfig createMountainWaveScenario();
    static EdgeScenarioConfig createEngineFailureScenario();

    static std::vector<EdgeScenarioConfig> createAllCertificationScenarios();
};

} // namespace test
} // namespace ap

#endif // FEP_SIMULATOR_TEST_FRAMEWORK_H