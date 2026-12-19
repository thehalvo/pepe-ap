#ifndef ACTUATOR_DEEP_BIT_H
#define ACTUATOR_DEEP_BIT_H

#include "ap_types.h"
#include "actuator_interface.h"
#include "control_surface_actuator_manager.h"
#include "certification.h"
#include <chrono>
#include <memory>
#include <string>
#include <map>
#include <vector>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief Actuator BIT test result classification
 */
enum class ActuatorBITStatus {
    PASS,              // Test passed all criteria
    FAIL,              // Test failed one or more criteria
    DEGRADED,          // Test passed but actuator shows degradation
    WARNING,           // Test passed but with marginal results
    INCONCLUSIVE,      // Test could not complete
    NOT_EXECUTED       // Test was not run
};

/**
 * @brief Individual actuator test result
 */
struct ActuatorTestResult {
    std::string test_name;
    std::string test_category;
    std::string actuator_id;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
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
 * @brief Position accuracy test result
 */
struct PositionAccuracyResult {
    std::string actuator_id;
    ControlSurfaceType surface_type;
    std::vector<double> commanded_positions;
    std::vector<double> actual_positions;
    double max_error_deg = 0.0;
    double mean_error_deg = 0.0;
    double rms_error_deg = 0.0;
    double hysteresis_deg = 0.0;
    double deadband_deg = 0.0;
    bool meets_position_spec = false;
    double position_tolerance = 0.0;  // Configured tolerance
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Slew rate test result
 */
struct SlewRateResult {
    std::string actuator_id;
    ControlSurfaceType surface_type;
    double commanded_rate_deg_sec = 0.0;
    double achieved_rate_deg_sec = 0.0;
    double max_rate_spec_deg_sec = 0.0;
    double min_rate_spec_deg_sec = 0.0;
    double acceleration_deg_sec2 = 0.0;
    double deceleration_deg_sec2 = 0.0;
    double settling_time_ms = 0.0;
    bool meets_rate_spec = false;
    bool rate_limited_correctly = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Force and torque limit test result
 */
struct ForceLimitResult {
    std::string actuator_id;
    ControlSurfaceType surface_type;
    double max_force_commanded = 0.0;
    double max_force_achieved = 0.0;
    double force_limit_spec = 0.0;
    double stall_torque = 0.0;
    double current_at_max_force = 0.0;
    double current_limit = 0.0;
    bool force_limited_correctly = false;
    bool current_limited_correctly = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Feedback sensor validation result
 */
struct FeedbackSensorResult {
    std::string actuator_id;
    std::string sensor_type;  // position, rate, force, temperature, current
    double sensor_range_min = 0.0;
    double sensor_range_max = 0.0;
    double measured_noise_level = 0.0;
    double max_noise_spec = 0.0;
    double latency_ms = 0.0;
    double max_latency_spec_ms = 0.0;
    double sample_rate_hz = 0.0;
    double min_sample_rate_spec_hz = 0.0;
    bool sensor_functional = false;
    bool signal_quality_ok = false;
    bool timing_ok = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Communication latency test result
 */
struct CommLatencyResult {
    std::string actuator_id;
    BusType bus_type;
    double command_latency_ms = 0.0;
    double feedback_latency_ms = 0.0;
    double round_trip_latency_ms = 0.0;
    double max_latency_spec_ms = 0.0;
    double jitter_ms = 0.0;
    double max_jitter_spec_ms = 0.0;
    size_t packets_sent = 0;
    size_t packets_received = 0;
    size_t packets_lost = 0;
    double packet_loss_percent = 0.0;
    double max_loss_spec_percent = 0.0;
    bool latency_ok = false;
    bool jitter_ok = false;
    bool reliability_ok = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Redundancy switchover test result
 */
struct RedundancySwitchoverResult {
    std::string primary_actuator_id;
    std::string redundant_actuator_id;
    ControlSurfaceType surface_type;
    double switchover_time_ms = 0.0;
    double max_switchover_time_spec_ms = 0.0;
    double position_discontinuity_deg = 0.0;
    double max_discontinuity_spec_deg = 0.0;
    double rate_discontinuity_deg_sec = 0.0;
    bool switchover_detected = false;
    bool smooth_transition = false;
    bool redundancy_functional = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Failure mode detection result
 */
struct FailureModeResult {
    std::string actuator_id;
    std::string failure_type;      // jam, runaway, feedback_loss, power_loss, comm_loss
    bool failure_detected = false;
    double detection_time_ms = 0.0;
    double max_detection_time_spec_ms = 0.0;
    bool correct_response = false;  // e.g., failsafe activation
    std::string response_action;
    bool safe_state_achieved = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Environmental limits test result
 */
struct EnvironmentalLimitsResult {
    std::string actuator_id;
    double temperature_celsius = 0.0;
    double max_temp_spec_celsius = 0.0;
    double min_temp_spec_celsius = 0.0;
    double voltage_volts = 0.0;
    double max_voltage_spec = 0.0;
    double min_voltage_spec = 0.0;
    double current_amps = 0.0;
    double max_current_spec = 0.0;
    bool temp_within_limits = false;
    bool voltage_within_limits = false;
    bool current_within_limits = false;
    ActuatorBITStatus status = ActuatorBITStatus::NOT_EXECUTED;
};

/**
 * @brief Complete actuator BIT report
 */
struct ActuatorBITReport {
    std::chrono::system_clock::time_point report_timestamp;
    std::string report_id;
    DesignAssuranceLevel dal = DesignAssuranceLevel::DAL_A;

    // Overall status
    ActuatorBITStatus overall_status = ActuatorBITStatus::NOT_EXECUTED;
    size_t total_tests = 0;
    size_t passed_tests = 0;
    size_t failed_tests = 0;
    size_t warning_tests = 0;
    size_t actuators_tested = 0;
    size_t actuators_passed = 0;
    size_t actuators_failed = 0;
    double execution_time_ms = 0.0;

    // Detailed results by category
    std::vector<ActuatorTestResult> all_results;
    std::vector<PositionAccuracyResult> position_results;
    std::vector<SlewRateResult> slew_rate_results;
    std::vector<ForceLimitResult> force_limit_results;
    std::vector<FeedbackSensorResult> feedback_sensor_results;
    std::vector<CommLatencyResult> comm_latency_results;
    std::vector<RedundancySwitchoverResult> redundancy_results;
    std::vector<FailureModeResult> failure_mode_results;
    std::vector<EnvironmentalLimitsResult> environmental_results;

    // Per-actuator summary
    std::map<std::string, ActuatorBITStatus> actuator_status_summary;

    // Certification compliance
    bool meets_dal_requirements = false;
    std::vector<std::string> non_compliant_requirements;
    std::string certification_summary;
};

/**
 * @brief Configuration for actuator BIT test suite
 */
struct ActuatorBITConfig {
    // Test enable flags
    bool enable_position_accuracy = true;
    bool enable_slew_rate = true;
    bool enable_force_limits = true;
    bool enable_feedback_sensors = true;
    bool enable_comm_latency = true;
    bool enable_redundancy_switchover = true;
    bool enable_failure_mode = true;
    bool enable_environmental_limits = true;

    // Position accuracy parameters
    double position_tolerance_deg = 0.5;       // PR-FCC-07: 0.1 degree resolution
    double max_hysteresis_deg = 0.2;
    double max_deadband_deg = 0.1;
    size_t position_test_points = 10;

    // Slew rate parameters
    double rate_tolerance_percent = 5.0;
    double max_settling_time_ms = 100.0;

    // Force limit parameters
    double force_tolerance_percent = 10.0;
    double current_margin_percent = 10.0;

    // Feedback sensor parameters
    double max_sensor_noise_percent = 1.0;
    double max_sensor_latency_ms = 10.0;
    double min_sample_rate_hz = 50.0;

    // Communication parameters
    double max_comm_latency_ms = 5.0;
    double max_comm_jitter_ms = 1.0;
    double max_packet_loss_percent = 0.1;
    size_t comm_test_packets = 100;

    // Redundancy parameters
    double max_switchover_time_ms = 50.0;       // SR-FCC-06: detect and isolate within 200ms
    double max_position_discontinuity_deg = 2.0; // SR-FCC-07: ±2 degrees limit

    // Failure detection parameters
    double max_failure_detection_time_ms = 200.0; // SR-FCC-06 requirement

    // Environmental parameters
    double max_temperature_celsius = 85.0;
    double min_temperature_celsius = -40.0;
    double nominal_voltage = 28.0;
    double voltage_tolerance_percent = 10.0;

    static ActuatorBITConfig getDefaultConfig();
    static ActuatorBITConfig getDAL_A_Config();
    static ActuatorBITConfig getPOSTConfig();  // Power on self test subset
};

/**
 * @brief Actuator Deep Built In Test System
 *
 * Implements deep verification of actuator hardware and functionality
 * per DR-FCC-06 requirements for power up and continuous monitoring.
 *
 * Provides verification of:
 * 1. Position command accuracy and feedback
 * 2. Slew rate and dynamic response
 * 3. Force and torque limits
 * 4. Feedback sensor functionality
 * 5. Communication bus latency and reliability
 * 6. Redundancy switchover timing
 * 7. Failure mode detection
 * 8. Environmental operating limits
 *
 * @requirement [DR-FCC-06] BIT capabilities for power up and continuous monitoring
 * @requirement [IR-FCC-02] Dual redundant actuator command paths
 * @requirement [SR-FCC-06] Detect and isolate failed channels within 200ms
 * @requirement [SR-FCC-07] No uncommanded surface movements exceeding ±2 degrees
 * @requirement [PR-FCC-07] Actuator command resolution of 0.1 degrees
 *
 * DAL: A (catastrophic failure condition)
 */
class ActuatorDeepBIT {
public:
    /**
     * @brief Constructor
     * @param config BIT configuration
     */
    explicit ActuatorDeepBIT(const ActuatorBITConfig& config = ActuatorBITConfig::getDefaultConfig());

    /**
     * @brief Destructor
     */
    ~ActuatorDeepBIT() = default;

    /**
     * @brief Initialize the BIT system
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Set the actuator manager to test
     * @param actuator_manager Actuator manager instance
     */
    void setActuatorManager(std::shared_ptr<ControlSurfaceActuatorManager> actuator_manager);
    void setActuatorManagers(std::vector<std::shared_ptr<ControlSurfaceActuatorManager>> managers);

    /**
     * @brief Add individual actuator interface for direct testing
     * @param actuator Actuator interface
     * @param surface_type Associated control surface type
     */
    void addActuatorInterface(std::shared_ptr<ActuatorInterface> actuator,
                             ControlSurfaceType surface_type);

    /**
     * @brief Execute complete BIT test suite
     * @return Complete BIT report
     *
     * @requirement [DR-FCC-06] Execute built in tests for power up and continuous monitoring
     */
    ActuatorBITReport executeFullBIT();

    /**
     * @brief Execute power on self test subset
     * @return BIT report for POST
     *
     * @requirement [DR-FCC-06] BIT capabilities for power up
     */
    ActuatorBITReport executePowerOnBIT();

    /**
     * @brief Execute continuous monitoring test subset
     * @return BIT report for continuous monitoring
     *
     * @requirement [DR-FCC-06] BIT capabilities for continuous monitoring
     */
    ActuatorBITReport executeContinuousBIT();

    /**
     * @brief Test position accuracy for an actuator
     * @param actuator_id Actuator identifier
     * @return Position accuracy result
     *
     * @requirement [PR-FCC-07] 0.1 degree resolution
     */
    PositionAccuracyResult testPositionAccuracy(const std::string& actuator_id);

    /**
     * @brief Test slew rate for an actuator
     * @param actuator_id Actuator identifier
     * @return Slew rate result
     *
     * @requirement [FR-FCC-03] 50 Hz nominal update rate
     */
    SlewRateResult testSlewRate(const std::string& actuator_id);

    /**
     * @brief Test force limits for an actuator
     * @param actuator_id Actuator identifier
     * @return Force limit result
     *
     * @requirement [FR-FCC-07] Control surface limits
     */
    ForceLimitResult testForceLimits(const std::string& actuator_id);

    /**
     * @brief Test feedback sensors for an actuator
     * @param actuator_id Actuator identifier
     * @param sensor_type Type of sensor to test
     * @return Feedback sensor result
     */
    FeedbackSensorResult testFeedbackSensor(const std::string& actuator_id,
                                            const std::string& sensor_type);

    /**
     * @brief Test communication latency for an actuator
     * @param actuator_id Actuator identifier
     * @return Communication latency result
     *
     * @requirement [PR-FCC-02] 40ms total loop delay
     */
    CommLatencyResult testCommLatency(const std::string& actuator_id);

    /**
     * @brief Test redundancy switchover
     * @param primary_id Primary actuator identifier
     * @param redundant_id Redundant actuator identifier
     * @return Redundancy switchover result
     *
     * @requirement [SR-FCC-06] Detect and isolate within 200ms
     * @requirement [SR-FCC-07] No uncommanded movement ±2 degrees
     */
    RedundancySwitchoverResult testRedundancySwitchover(const std::string& primary_id,
                                                        const std::string& redundant_id);

    /**
     * @brief Test failure mode detection
     * @param actuator_id Actuator identifier
     * @param failure_type Type of failure to simulate
     * @return Failure mode result
     *
     * @requirement [SR-FCC-06] Detect failures within 200ms
     */
    FailureModeResult testFailureMode(const std::string& actuator_id,
                                      const std::string& failure_type);

    /**
     * @brief Test environmental limits
     * @param actuator_id Actuator identifier
     * @return Environmental limits result
     */
    EnvironmentalLimitsResult testEnvironmentalLimits(const std::string& actuator_id);

    /**
     * @brief Generate certification report
     * @param report BIT report to format
     * @return Formatted certification report string
     *
     * @requirement [DR-FCC-06] Certification evidence
     */
    std::string generateCertificationReport(const ActuatorBITReport& report) const;

    /**
     * @brief Get last BIT report
     * @return Most recent BIT report
     */
    const ActuatorBITReport& getLastReport() const;

    /**
     * @brief Set callback for BIT completion
     * @param callback Function to call when BIT completes
     */
    void setBITCompleteCallback(std::function<void(const ActuatorBITReport&)> callback);

    /**
     * @brief Check if BIT system is initialized
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Get BIT configuration
     * @return Current BIT configuration
     */
    const ActuatorBITConfig& getConfig() const { return config_; }

    /**
     * @brief Get list of registered actuator IDs
     * @return Vector of actuator identifiers
     */
    std::vector<std::string> getRegisteredActuatorIds() const;

private:
    /**
     * @brief Execute position sweep test
     * @param actuator Actuator to test
     * @param surface_type Surface type
     * @return Position accuracy result
     */
    PositionAccuracyResult executePositionSweep(std::shared_ptr<ActuatorInterface> actuator,
                                                ControlSurfaceType surface_type);

    /**
     * @brief Execute rate step response test
     * @param actuator Actuator to test
     * @param surface_type Surface type
     * @return Slew rate result
     */
    SlewRateResult executeRateStepResponse(std::shared_ptr<ActuatorInterface> actuator,
                                           ControlSurfaceType surface_type);

    /**
     * @brief Inject simulated failure for testing
     * @param actuator Actuator to test
     * @param failure_type Type of failure to inject
     * @return True if injection successful
     */
    bool injectFailure(std::shared_ptr<ActuatorInterface> actuator,
                       const std::string& failure_type);

    /**
     * @brief Clear injected failure
     * @param actuator Actuator to clear
     * @param failure_type Type of failure to clear
     */
    void clearFailure(std::shared_ptr<ActuatorInterface> actuator,
                      const std::string& failure_type);

    /**
     * @brief Measure communication round trip time
     * @param actuator Actuator to test
     * @param num_samples Number of samples to measure
     * @return Latency statistics
     */
    CommLatencyResult measureCommLatency(std::shared_ptr<ActuatorInterface> actuator,
                                         size_t num_samples);

    /**
     * @brief Find actuator by ID
     * @param actuator_id Actuator identifier
     * @return Shared pointer to actuator (nullptr if not found)
     */
    std::shared_ptr<ActuatorInterface> findActuator(const std::string& actuator_id);

    /**
     * @brief Get surface type for actuator
     * @param actuator_id Actuator identifier
     * @return Control surface type
     */
    ControlSurfaceType getSurfaceType(const std::string& actuator_id) const;

    /**
     * @brief Record test result
     * @param result Test result to record
     */
    void recordTestResult(const ActuatorTestResult& result);
    ActuatorBITReport executeBIT(bool continuous);
    bool checkActivePaths(bool continuous);
    void checkBenchActuator(const std::string& id);
    void recordFailure(const std::string& id, const std::string& detail);
    void recordDeviceStatus(const std::string& id, ActuatorBITStatus status);
    std::string managerPrefix(size_t index) const;

    /**
     * @brief Calculate position statistics
     * @param commanded Commanded positions
     * @param actual Actual positions
     * @param result Result structure to populate
     */
    void calculatePositionStats(const std::vector<double>& commanded,
                               const std::vector<double>& actual,
                               PositionAccuracyResult& result);

    /**
     * @brief Calculate timing statistics
     * @param latencies Vector of latency measurements
     * @return Statistics (mean, max, std dev)
     */
    std::tuple<double, double, double> calculateTimingStats(
        const std::vector<double>& latencies) const;

    // Configuration
    ActuatorBITConfig config_;

    // Actuator manager under test
    std::vector<std::shared_ptr<ControlSurfaceActuatorManager>> actuator_managers_;

    // Individual actuator interfaces
    std::map<std::string, std::shared_ptr<ActuatorInterface>> actuator_interfaces_;
    std::map<std::string, ControlSurfaceType> actuator_surface_types_;

    // Last BIT report
    ActuatorBITReport last_report_;

    // Callbacks
    std::function<void(const ActuatorBITReport&)> completion_callback_;

    // State
    bool initialized_ = false;

    // Report ID counter
    static std::atomic<uint64_t> report_id_counter_;
};

} // namespace ap

#endif // ACTUATOR_DEEP_BIT_H
