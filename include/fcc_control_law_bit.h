#ifndef FCC_CONTROL_LAW_BIT_H
#define FCC_CONTROL_LAW_BIT_H

#include "ap_types.h"
#include "control_laws.h"
#include "aircraft_configuration.h"
#include "certification.h"
#include <chrono>
#include <memory>
#include <string>
#include <map>
#include <vector>
#include <array>
#include <functional>

namespace ap {

/**
 * @brief Control law BIT test result classification
 */
enum class ControlLawBITStatus {
    PASS,              // Test passed all criteria
    FAIL,              // Test failed one or more criteria
    WARNING,           // Test passed but with marginal results
    INCONCLUSIVE,      // Test could not complete
    NOT_EXECUTED       // Test was not run
};

/**
 * @brief Individual control law test result
 */
struct ControlLawTestResult {
    std::string test_name;
    std::string test_category;
    ControlLawBITStatus status = ControlLawBITStatus::NOT_EXECUTED;
    std::string description;
    double measured_value = 0.0;
    double expected_value = 0.0;
    double tolerance = 0.0;
    bool within_tolerance = false;
    std::chrono::steady_clock::time_point timestamp;
    std::string requirement_trace;
    std::string failure_detail;
};

/**
 * @brief Control law gain verification result
 */
struct GainVerificationResult {
    std::string gain_name;
    FlightPhase phase;
    double configured_value = 0.0;
    double expected_value = 0.0;
    double deviation_percent = 0.0;
    bool within_bounds = false;
    std::string requirement;
};

/**
 * @brief Control law stability metrics
 */
struct StabilityMetrics {
    double phase_margin_deg = 0.0;         // Phase margin in degrees
    double gain_margin_db = 0.0;           // Gain margin in dB
    double bandwidth_hz = 0.0;             // Control bandwidth in Hz
    double damping_ratio = 0.0;            // Damping ratio (zeta)
    double natural_frequency_hz = 0.0;     // Natural frequency (omega_n)
    double settling_time_sec = 0.0;        // 2% settling time
    double overshoot_percent = 0.0;        // Peak overshoot percentage
    double steady_state_error = 0.0;       // Steady state error
    bool meets_requirements = false;
};

/**
 * @brief Rate limiting test result
 */
struct RateLimitTestResult {
    double commanded_rate = 0.0;           // Commanded rate (deg/sec)
    double actual_rate = 0.0;              // Measured rate (deg/sec)
    double configured_limit = 0.0;         // Configured rate limit
    bool rate_limited_correctly = false;
    bool no_overshoot = false;
    std::string axis;
};

/**
 * @brief Anti-windup test result
 */
struct AntiWindupTestResult {
    double saturation_time_sec = 0.0;      // Duration at saturation
    double integrator_value_at_saturation = 0.0;
    double integrator_limit = 0.0;
    double recovery_time_sec = 0.0;        // Time to recover from saturation
    bool integrator_bounded = false;
    bool clean_recovery = false;
    std::string axis;
};

/**
 * @brief Cross-coupling verification result
 */
struct CrossCouplingResult {
    std::string primary_axis;
    std::string coupled_axis;
    double primary_input = 0.0;
    double coupled_output = 0.0;
    double coupling_ratio = 0.0;
    double max_acceptable_coupling = 0.0;
    bool within_specification = false;
};

/**
 * @brief Mode transition test result
 */
struct ModeTransitionTestResult {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    FlightPhase flight_phase;
    double transition_time_ms = 0.0;
    double max_transient_deg = 0.0;        // Maximum transient during transition
    bool smooth_transition = false;
    bool bumpless_transfer = false;
    std::string requirement;
};

/**
 * @brief Control law linearity test result
 */
struct LinearityTestResult {
    std::string axis;
    std::vector<double> input_values;
    std::vector<double> output_values;
    double linearity_error_percent = 0.0;
    double correlation_coefficient = 0.0;
    bool meets_linearity_spec = false;
};

/**
 * @brief Complete BIT test suite result
 */
struct ControlLawBITReport {
    std::chrono::system_clock::time_point report_timestamp;
    std::string report_id;
    DevelopmentAssuranceLevel dal = DevelopmentAssuranceLevel::DAL_A;

    // Overall status
    ControlLawBITStatus overall_status = ControlLawBITStatus::NOT_EXECUTED;
    size_t total_tests = 0;
    size_t passed_tests = 0;
    size_t failed_tests = 0;
    size_t warning_tests = 0;
    double execution_time_ms = 0.0;

    // Detailed results by category
    std::vector<ControlLawTestResult> all_results;
    std::vector<GainVerificationResult> gain_results;
    std::map<std::string, StabilityMetrics> stability_results;  // axis to metrics
    std::vector<RateLimitTestResult> rate_limit_results;
    std::vector<AntiWindupTestResult> anti_windup_results;
    std::vector<CrossCouplingResult> cross_coupling_results;
    std::vector<ModeTransitionTestResult> mode_transition_results;
    std::vector<LinearityTestResult> linearity_results;

    // Certification compliance
    bool meets_dal_requirements = false;
    std::vector<std::string> non_compliant_requirements;
    std::string certification_summary;
};

/**
 * @brief Configuration for control law BIT test suite
 */
struct ControlLawBITConfig {
    // Test enable flags
    bool enable_gain_verification = true;
    bool enable_stability_analysis = true;
    bool enable_rate_limit_tests = true;
    bool enable_anti_windup_tests = true;
    bool enable_cross_coupling_tests = true;
    bool enable_mode_transition_tests = true;
    bool enable_linearity_tests = true;
    bool enable_response_time_tests = true;
    bool enable_envelope_integration_tests = true;

    // Test parameters
    double stability_phase_margin_min_deg = 45.0;   // Minimum phase margin
    double stability_gain_margin_min_db = 6.0;      // Minimum gain margin
    double max_overshoot_percent = 10.0;            // Maximum overshoot
    double max_settling_time_sec = 3.0;             // Maximum settling time
    double max_cross_coupling_percent = 5.0;        // Maximum coupling
    double max_transition_transient_deg = 5.0;      // PR-AFDM-02: ±5 degree limit
    double max_linearity_error_percent = 2.0;       // Maximum linearity error

    // Test vector configuration
    size_t test_points_per_axis = 10;
    double test_dt = 0.02;  // 50Hz control loop
    size_t stability_test_samples = 500;

    // Tolerance multipliers
    double gain_tolerance_percent = 0.1;
    double rate_tolerance_percent = 5.0;

    // Flight conditions for testing
    std::vector<FlightPhase> test_phases = {
        FlightPhase::TAKEOFF,
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhase::LANDING,
        FlightPhase::GO_AROUND
    };

    std::vector<AutopilotMode> test_modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };

    static ControlLawBITConfig getDefaultConfig();
    static ControlLawBITConfig getDAL_A_Config();
};

/**
 * @brief FCC Control Law Built In Test System
 *
 * Implements deep verification of control law implementations
 * per DR-FCC-06 requirements for power up and continuous monitoring.
 *
 * Provides verification of:
 * 1. Control law gain tables and coefficient integrity
 * 2. Stability characteristics (phase margin, gain margin)
 * 3. Rate limiting functionality
 * 4. Integral anti-windup behavior
 * 5. Cross-axis coupling limits
 * 6. Mode transition smoothness
 * 7. Control response linearity
 * 8. Integration with envelope protection systems
 *
 * @requirement [DR-FCC-06] BIT capabilities for power up and continuous monitoring
 * @requirement [FR-FCC-01] Real time control algorithms for pitch, roll, and yaw
 * @requirement [PR-AFDM-02] No uncommanded attitude changes exceeding ±5 degrees
 *
 * DAL: A (catastrophic failure condition)
 */
class FCCControlLawBIT {
public:
    /**
     * @brief Constructor
     * @param config BIT configuration
     */
    explicit FCCControlLawBIT(const ControlLawBITConfig& config = ControlLawBITConfig::getDefaultConfig());

    /**
     * @brief Destructor
     */
    ~FCCControlLawBIT() = default;

    /**
     * @brief Initialize the BIT system
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Set the control law manager to test
     * @param control_law_manager Control law manager instance
     */
    void setControlLawManager(std::shared_ptr<ControlLawManager> control_law_manager);

    /**
     * @brief Set the aircraft configuration for testing
     * @param config Aircraft configuration
     */
    void setAircraftConfiguration(const AircraftConfiguration& config);

    /**
     * @brief Execute complete BIT test suite
     * @return Complete BIT report
     *
     * @requirement [DR-FCC-06] Execute built in tests for power up and continuous monitoring
     */
    ControlLawBITReport executeFullBIT();

    /**
     * @brief Execute power on self test subset
     * @return BIT report for POST
     *
     * @requirement [DR-FCC-06] BIT capabilities for power up
     */
    ControlLawBITReport executePowerOnBIT();

    /**
     * @brief Execute continuous monitoring test subset
     * @return BIT report for continuous monitoring
     *
     * @requirement [DR-FCC-06] BIT capabilities for continuous monitoring
     */
    ControlLawBITReport executeContinuousBIT();

    /**
     * @brief Verify control law gains for all phases
     * @return Vector of gain verification results
     *
     * @requirement [FR-FCC-01] Control algorithms verification
     */
    std::vector<GainVerificationResult> verifyGainTables();

    /**
     * @brief Analyze stability characteristics
     * @param axis Axis to analyze (pitch, roll, yaw)
     * @param phase Flight phase
     * @return Stability metrics
     *
     * @requirement [FR-FCC-01] Stable flight control
     */
    StabilityMetrics analyzeStability(const std::string& axis, FlightPhase phase);

    /**
     * @brief Test rate limiting functionality
     * @param axis Axis to test
     * @return Rate limit test result
     *
     * @requirement [FR-FCC-07] Control surface limits
     */
    RateLimitTestResult testRateLimiting(const std::string& axis);

    /**
     * @brief Test anti-windup behavior
     * @param axis Axis to test
     * @return Anti-windup test result
     *
     * @requirement [FR-FCC-01] Control law integrity
     */
    AntiWindupTestResult testAntiWindup(const std::string& axis);

    /**
     * @brief Test cross-axis coupling
     * @param primary_axis Primary axis being commanded
     * @param coupled_axis Axis to check for coupling
     * @return Cross-coupling result
     *
     * @requirement [FR-FCC-01] Independent axis control
     */
    CrossCouplingResult testCrossCoupling(const std::string& primary_axis,
                                          const std::string& coupled_axis);

    /**
     * @brief Test mode transition smoothness
     * @param from_mode Starting mode
     * @param to_mode Target mode
     * @param phase Flight phase
     * @return Mode transition test result
     *
     * @requirement [PR-AFDM-02] No uncommanded attitude changes ±5 degrees
     */
    ModeTransitionTestResult testModeTransition(AutopilotMode from_mode,
                                                AutopilotMode to_mode,
                                                FlightPhase phase);

    /**
     * @brief Test control response linearity
     * @param axis Axis to test
     * @return Linearity test result
     *
     * @requirement [FR-FCC-01] Control law characteristics
     */
    LinearityTestResult testLinearity(const std::string& axis);

    /**
     * @brief Test envelope protection integration
     * @return Test result indicating proper integration
     *
     * @requirement [FR-FEP-05] Envelope intervention
     */
    ControlLawTestResult testEnvelopeProtectionIntegration();

    /**
     * @brief Generate certification report
     * @param report BIT report to format
     * @return Formatted certification report string
     *
     * @requirement [DR-FCC-06] Certification evidence
     */
    std::string generateCertificationReport(const ControlLawBITReport& report) const;

    /**
     * @brief Get last BIT report
     * @return Most recent BIT report
     */
    const ControlLawBITReport& getLastReport() const;

    /**
     * @brief Set callback for BIT completion
     * @param callback Function to call when BIT completes
     */
    void setBITCompleteCallback(std::function<void(const ControlLawBITReport&)> callback);

    /**
     * @brief Get expected gains for verification
     * @param axis Control axis
     * @param phase Flight phase
     * @return Expected control gains
     */
    ControlGains getExpectedGains(const std::string& axis, FlightPhase phase) const;

    /**
     * @brief Check if BIT system is initialized
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Get BIT configuration
     * @return Current BIT configuration
     */
    const ControlLawBITConfig& getConfig() const { return config_; }

private:
    /**
     * @brief Create a standard aircraft state for testing
     * @param phase Flight phase to simulate
     * @return Test aircraft state
     */
    AircraftState createTestState(FlightPhase phase) const;

    /**
     * @brief Execute pitch control law and measure response
     * @param state Initial state
     * @param mode Autopilot mode
     * @param phase Flight phase
     * @param input_sequence Input sequence to apply
     * @return Output sequence
     */
    std::vector<double> executePitchTest(const AircraftState& state,
                                         AutopilotMode mode,
                                         FlightPhase phase,
                                         const std::vector<double>& input_sequence);

    /**
     * @brief Execute roll control law and measure response
     */
    std::vector<double> executeRollTest(const AircraftState& state,
                                        AutopilotMode mode,
                                        FlightPhase phase,
                                        const std::vector<double>& input_sequence);

    /**
     * @brief Execute yaw control law and measure response
     */
    std::vector<double> executeYawTest(const AircraftState& state,
                                       AutopilotMode mode,
                                       FlightPhase phase,
                                       const std::vector<double>& input_sequence);

    /**
     * @brief Compute step response characteristics
     * @param response Response data
     * @param final_value Expected final value
     * @return Stability metrics
     */
    StabilityMetrics computeStepResponseMetrics(const std::vector<double>& response,
                                                double final_value) const;

    /**
     * @brief Generate test vector for step response
     * @param amplitude Step amplitude
     * @param samples Number of samples
     * @return Step input vector
     */
    std::vector<double> generateStepInput(double amplitude, size_t samples) const;

    /**
     * @brief Generate test vector for ramp response
     * @param rate Ramp rate
     * @param samples Number of samples
     * @return Ramp input vector
     */
    std::vector<double> generateRampInput(double rate, size_t samples) const;

    /**
     * @brief Calculate linearity from input/output pairs
     * @param inputs Input values
     * @param outputs Output values
     * @return Linearity error percentage
     */
    double calculateLinearityError(const std::vector<double>& inputs,
                                   const std::vector<double>& outputs) const;

    /**
     * @brief Record test result
     * @param result Test result to record
     */
    void recordTestResult(const ControlLawTestResult& result);

    /**
     * @brief Initialize expected gain tables
     */
    void initializeExpectedGains();

    // Configuration
    ControlLawBITConfig config_;

    // Control law manager under test
    std::shared_ptr<ControlLawManager> control_law_manager_;

    // Aircraft configuration
    AircraftConfiguration aircraft_config_;

    // Expected gain tables for verification
    std::map<std::string, std::map<FlightPhase, ControlGains>> expected_gains_;

    // Last BIT report
    ControlLawBITReport last_report_;

    // Callbacks
    std::function<void(const ControlLawBITReport&)> completion_callback_;

    // State
    bool initialized_ = false;

    // Report ID counter
    static std::atomic<uint64_t> report_id_counter_;
};

} // namespace ap

#endif // FCC_CONTROL_LAW_BIT_H
