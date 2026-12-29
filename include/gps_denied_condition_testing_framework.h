#pragma once

/**
 * @file gps_denied_condition_testing_framework.h
 * @brief GPS Denied Condition Testing Framework for DO-178C Verification
 *
 * This framework provides a dedicated test harness for simulating and testing
 * GPS outage scenarios as required by the sensor interface subsystem. It enables
 * systematic verification of GPS denial detection, INS only navigation accuracy,
 * position drift behavior, and GPS reacquisition procedures.
 *
 * Requirements addressed:
 * - [VR-SIF-04]: Testing shall verify sensor fusion algorithm performance under GPS denied conditions
 * - [FR-SIF-04]: At least two independent sources for critical sensor types for DAL A
 * - [FR-SIF-05]: Data fusion to filter and reconcile sensor discrepancies
 * - [FR-SIF-07]: Trigger fallback data sources when invalid sensor data detected
 * - [PR-SIF-03]: GPS/INS integration shall maintain horizontal position error < 10m with GPS
 * - [PR-SIF-05]: Flag invalid sensor data within 200 ms
 * - [SR-FCC-03]: Detect input data discrepancies within 100 ms
 * - [SR-FCC-04]: Automatically switch to fallback mode when discrepancies detected
 *
 * DO-178C Section 6.4.3: Robustness Testing
 * ARP4754A: System Safety Assessment for GPS dependent operations
 */

#include "sensors/gps_sensor_interface.h"
#include "sensors/gps_ins_integration.h"
#include "sensor_fault_injection_framework.h"
#include "ap_types.h"
#include <Eigen/Dense>
#include <memory>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <atomic>
#include <optional>
#include <cstddef>

namespace autopilot {
namespace sensors {
namespace gps_testing {

/**
 * @brief Types of GPS denial scenarios for testing
 */
enum class GPSDenialType {
    COMPLETE_OUTAGE,           // Total loss of all GPS signals
    PARTIAL_OUTAGE,            // Reduced satellite visibility
    INTERMITTENT_OUTAGE,       // Sporadic signal loss
    GRADUAL_DEGRADATION,       // Progressive signal quality reduction
    SUDDEN_LOSS,               // Instantaneous signal loss
    JAMMING_ATTACK,            // Intentional RF interference
    SPOOFING_ATTACK,           // Deceptive signal injection
    IONOSPHERIC_SCINTILLATION, // Space weather induced fading
    MULTIPATH_EXTREME,         // Severe multipath in urban canyon
    ANTENNA_OBSTRUCTION,       // Physical antenna blockage
    RECEIVER_FAULT,            // GPS receiver hardware failure
    CLOCK_DRIFT_UNBOUNDED      // Receiver clock instability
};

/**
 * @brief GPS denial scenario configuration
 */
struct GPSDenialScenario {
    std::string scenario_id;
    std::string description;
    GPSDenialType denial_type;

    // Timing parameters
    std::chrono::milliseconds onset_time{0};          // When denial starts
    std::chrono::milliseconds duration{60000};        // How long denial lasts
    std::chrono::milliseconds ramp_time{0};           // Gradual onset time
    std::chrono::milliseconds recovery_time{5000};    // Time for reacquisition

    // Severity parameters
    double signal_attenuation_db{0.0};              // Signal strength reduction
    uint8_t satellites_remaining{0};                  // Satellites still visible
    double position_error_inject_m{0.0};              // Injected position error
    double velocity_error_inject_ms{0.0};             // Injected velocity error

    // Intermittent pattern parameters
    std::chrono::milliseconds on_period{0};           // Signal available period
    std::chrono::milliseconds off_period{0};          // Signal denied period
    double availability_ratio{0.0};                   // Duty cycle 0.0 to 1.0

    // Environmental context
    std::string flight_phase;                         // Takeoff, Cruise, Approach, etc.
    double altitude_ft{35000.0};
    double ground_speed_knots{450.0};
    double heading_deg{90.0};

    // Expected system response
    std::chrono::milliseconds expected_detection_time{200};
    std::chrono::milliseconds expected_alert_time{500};
    double max_acceptable_drift_rate_m_per_min{50.0};

    // Requirements traceability
    std::vector<std::string> traced_requirements;
};

/**
 * @brief Result from a GPS denial test execution
 */
struct GPSDenialTestResult {
    std::string scenario_id;
    std::string test_id;
    std::chrono::system_clock::time_point execution_time;
    bool test_passed{false};

    // Detection performance
    struct DetectionMetrics {
        bool outage_detected{false};
        std::chrono::microseconds detection_latency{0};
        bool detection_within_requirement{false};      // < 200ms per PR-SIF-05
        bool alert_generated{false};
        std::chrono::microseconds alert_latency{0};
        bool alert_within_requirement{false};          // < 500ms per SR-SIF-07
        GPSINSIntegrationState state_after_detection{GPSINSIntegrationState::UNINITIALIZED};
    } detection;

    // Navigation accuracy during outage
    struct INSOnlyPerformance {
        bool measurement_data_available{false};
        std::size_t measurement_sample_count{0};
        double max_position_error_m{0.0};
        double max_velocity_error_ms{0.0};
        double max_attitude_error_deg{0.0};
        double position_drift_rate_m_per_min{0.0};
        double velocity_drift_rate_ms_per_min{0.0};
        double heading_drift_rate_deg_per_min{0.0};
        std::chrono::seconds time_until_degraded{0};
        std::chrono::seconds max_acceptable_outage_duration{0};
        std::vector<std::pair<std::chrono::milliseconds, double>> position_error_history;
        std::vector<std::pair<std::chrono::milliseconds, double>> velocity_error_history;
    } ins_performance;

    // Reacquisition performance
    struct ReacquisitionMetrics {
        bool gps_reacquired{false};
        bool pre_denial_measurement_available{false};
        bool measurement_data_available{false};
        std::size_t outage_sample_count{0};
        std::size_t post_reacquisition_sample_count{0};
        std::chrono::microseconds reacquisition_time{0};
        double pre_denial_position_error_m{0.0};
        double pre_denial_velocity_error_ms{0.0};
        double pre_denial_attitude_error_deg{0.0};
        double position_error_at_reacquisition_m{0.0};
        double velocity_error_at_reacquisition_ms{0.0};
        double attitude_error_at_reacquisition_deg{0.0};
        bool smooth_transition{false};                // No transients per SR-FCC-07
        double max_transient_attitude_deg{0.0};
        std::chrono::microseconds convergence_time{0}; // Time to steady state
        uint8_t satellites_used_at_reacquisition{0};
    } reacquisition;

    // Filter health
    struct FilterHealth {
        bool measurement_data_available{false};
        double innovation_chi_squared{0.0};
        bool innovation_consistent{false};
        double covariance_trace{0.0};
        bool covariance_bounded{false};
        bool filter_numerically_stable{false};
    } filter_health;

    // System impact
    struct SystemImpact {
        bool autopilot_disengaged{false};
        bool mode_reversion_triggered{false};
        std::string reverted_to_mode;
        bool pilot_alert_generated{false};
        std::vector<std::string> affected_functions;
    } system_impact;

    // Failure details if test failed
    std::vector<std::string> failure_reasons;

    // Certification evidence
    std::string evidence_file_path;
    std::vector<std::string> satisfied_requirements;
    std::vector<std::string> unsatisfied_requirements;
};

/**
 * @brief GPS denial condition simulator for testing
 */
class GPSDenialConditionSimulator {
public:
    GPSDenialConditionSimulator();
    ~GPSDenialConditionSimulator();

    /**
     * @brief Configure the simulator with INS parameters
     */
    struct SimulatorConfig {
        // INS error characteristics (tactical grade)
        double gyro_drift_rate_deg_per_hr{1.0};
        double accel_bias_mg{0.1};
        double gyro_noise_deg_per_sqrt_hr{0.01};
        double accel_noise_mg_per_sqrt_hz{0.001};

        // Initial state uncertainties
        double initial_position_sigma_m{5.0};
        double initial_velocity_sigma_ms{0.5};
        double initial_attitude_sigma_deg{0.5};

        // Update rates
        double imu_rate_hz{100.0};
        double gps_rate_hz{10.0};

        // Environment
        double temperature_celsius{25.0};
        double vibration_level_grms{0.5};

        // Reference trajectory (for error calculation)
        bool use_reference_trajectory{true};
    };

    bool initialize(const SimulatorConfig& config);
    void shutdown();

    /**
     * @brief Start a GPS denial scenario
     */
    bool startDenialScenario(const GPSDenialScenario& scenario);

    /**
     * @brief Stop current denial scenario
     */
    void stopDenialScenario();

    /**
     * @brief Check if denial is currently active
     */
    bool isDenialActive() const;

    /**
     * @brief Get current GPS availability state
     */
    struct GPSAvailabilityState {
        bool gps_available{true};
        uint8_t satellites_visible{12};
        uint8_t satellites_usable{8};
        double signal_strength_db_hz{45.0};
        double hdop{1.2};
        double vdop{1.8};
        GPSFixType fix_type{GPSFixType::FIX_3D};
        GPSSensorFailureMode failure_mode{GPSSensorFailureMode::NONE};
        std::chrono::milliseconds time_since_last_fix{0};
    };

    GPSAvailabilityState getGPSAvailability() const;

    /**
     * @brief Generate simulated GPS measurements during denial
     * @return Optional containing measurements if GPS available, empty otherwise
     */
    std::optional<std::vector<GPSRawMeasurement>> generateGPSMeasurements(
        const Eigen::Vector3d& true_position_ecef,
        const Eigen::Vector3d& true_velocity_ecef);

    /**
     * @brief Generate IMU data with drift model
     */
    IMUData generateIMUData(
        const Eigen::Vector3d& true_specific_force,
        const Eigen::Vector3d& true_angular_rate,
        double dt);

    /**
     * @brief Simulate satellite signal based on current scenario
     */
    struct SatelliteSignal {
        uint8_t prn;
        double elevation_deg;
        double azimuth_deg;
        double signal_strength_db_hz;
        bool signal_valid;
        double pseudorange_error_m;
        double range_rate_error_ms;
    };

    std::vector<SatelliteSignal> simulateSatelliteConstellation(
        const Eigen::Vector3d& receiver_position_ecef);

    /**
     * @brief Get accumulated INS errors since GPS denial
     */
    struct AccumulatedINSError {
        Eigen::Vector3d position_error_m;
        Eigen::Vector3d velocity_error_ms;
        Eigen::Vector3d attitude_error_rad;
        Eigen::Vector3d gyro_bias_error_rps;
        Eigen::Vector3d accel_bias_error_ms2;
        std::chrono::milliseconds time_since_denial;
    };

    AccumulatedINSError getAccumulatedINSError() const;

    /**
     * @brief Callbacks for denial events
     */
    using DenialStartCallback = std::function<void(const GPSDenialScenario&)>;
    using DenialEndCallback = std::function<void(const GPSDenialScenario&)>;
    using IntermittentToggleCallback = std::function<void(bool gps_available)>;

    void setDenialStartCallback(DenialStartCallback callback);
    void setDenialEndCallback(DenialEndCallback callback);
    void setIntermittentToggleCallback(IntermittentToggleCallback callback);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief GPS denied condition testing framework
 *
 * Provides a comprehensive test harness for verifying system behavior
 * during GPS outages per DO-178C robustness testing requirements.
 */
class GPSDeniedConditionTestingFramework {
public:
    enum class EstimatorMeasurementPhase {
        PRE_DENIAL,
        GPS_DENIED,
        REACQUISITION
    };

    using EstimatorSampleDriver = std::function<void(
        GPSINSTightlyCoupledIntegration&,
        EstimatorMeasurementPhase,
        std::chrono::steady_clock::time_point)>;

    GPSDeniedConditionTestingFramework();
    ~GPSDeniedConditionTestingFramework();

    /**
     * @brief Initialize the testing framework
     */
    ap::StatusCode initialize();
    void shutdown();

    /**
     * @brief Register GPS/INS integration system under test
     */
    void registerSystemUnderTest(GPSINSTightlyCoupledIntegration* system);

    /**
     * @brief Register sensor fault injection engine for coordinated testing
     */
    void registerFaultInjectionEngine(
        ap::sensors::fault_injection::SensorFaultInjectionEngine* engine);

    /**
     * @brief Create predefined GPS denial scenarios
     */
    static GPSDenialScenario createCompleteOutageScenario(
        std::chrono::milliseconds duration = std::chrono::milliseconds{60000});

    static GPSDenialScenario createPartialOutageScenario(
        uint8_t satellites_remaining = 3);

    static GPSDenialScenario createIntermittentOutageScenario(
        std::chrono::milliseconds on_period = std::chrono::milliseconds{1000},
        std::chrono::milliseconds off_period = std::chrono::milliseconds{2000});

    static GPSDenialScenario createGradualDegradationScenario(
        std::chrono::milliseconds ramp_time = std::chrono::milliseconds{30000});

    static GPSDenialScenario createJammingScenario(
        double jamming_power_db = 40.0);

    static GPSDenialScenario createSpoofingScenario(
        double position_offset_m = 100.0,
        double velocity_offset_ms = 10.0);

    static GPSDenialScenario createIonosphericScintillationScenario(
        double scintillation_index = 0.8);

    static GPSDenialScenario createUrbanCanyonScenario();

    /**
     * @brief Create scenario for specific flight phase
     */
    static GPSDenialScenario createApproachPhaseOutageScenario();
    static GPSDenialScenario createTakeoffPhaseOutageScenario();
    static GPSDenialScenario createCruisePhaseOutageScenario();
    static GPSDenialScenario createLandingPhaseOutageScenario();

    /**
     * @brief Execute a single GPS denial test
     */
    GPSDenialTestResult executeTest(const GPSDenialScenario& scenario);

    /**
     * @brief Execute batch of GPS denial tests
     */
    std::vector<GPSDenialTestResult> executeBatchTests(
        const std::vector<GPSDenialScenario>& scenarios);

    /**
     * @brief Execute DO-178C certification test suite
     */
    struct CertificationTestSuite {
        std::string suite_id;
        std::string dal_level;  // A, B, C, D
        std::vector<GPSDenialScenario> scenarios;
        std::vector<std::string> target_requirements;
    };

    static CertificationTestSuite createDO178CTestSuite(const std::string& dal_level);

    std::vector<GPSDenialTestResult> executeCertificationSuite(
        const CertificationTestSuite& suite);

    /**
     * @brief Configure test execution parameters
     */
    struct TestExecutionConfig {
        // Simulation parameters
        std::chrono::milliseconds simulation_timestep{10};  // 100 Hz
        std::chrono::milliseconds max_test_duration{300000}; // 5 minutes

        // Measurement parameters
        std::chrono::milliseconds detection_measurement_window{500};
        std::chrono::milliseconds reacquisition_timeout{30000};

        // Tolerance parameters for pass/fail criteria
        std::chrono::milliseconds detection_time_tolerance{50};
        double position_error_tolerance_m{GPSINSConfig::MAX_POSITION_ERROR_M};
        double velocity_error_tolerance_ms{2.0};
        double attitude_error_tolerance_deg{GPSINSConfig::MAX_ATTITUDE_ERROR_DEG};
        std::chrono::milliseconds reacquisition_measurement_window{250};

        // Evidence generation
        bool generate_detailed_logs{true};
        bool generate_plots{false};
        std::string output_directory{"./gps_denial_test_results"};

        // Reference trajectory
        bool use_synthetic_trajectory{true};
        std::string reference_trajectory_file;
        Eigen::Vector3d synthetic_reference_position_ecef_m{
            -2707089.0, -4260614.0, 3885105.0};
        Eigen::Vector3d synthetic_reference_velocity_ecef_ms{100.0, 0.0, 0.0};
        Eigen::Quaterniond synthetic_reference_attitude{Eigen::Quaterniond::Identity()};
    };

    void setTestExecutionConfig(const TestExecutionConfig& config);
    TestExecutionConfig getTestExecutionConfig() const;
    void setEstimatorSampleDriver(EstimatorSampleDriver driver);

    /**
     * @brief Get simulator for direct access
     */
    GPSDenialConditionSimulator* getSimulator();

    /**
     * @brief Monitoring during test execution
     */
    using TestProgressCallback = std::function<void(
        const GPSDenialScenario& scenario,
        double progress_percent,
        const std::string& status_message)>;

    void setTestProgressCallback(TestProgressCallback callback);

    /**
     * @brief Validate test results against requirements
     */
    struct RequirementValidation {
        std::string requirement_id;
        std::string requirement_text;
        bool satisfied{false};
        double measured_value{0.0};
        double required_value{0.0};
        std::string measurement_unit;
        std::string evidence;
    };

    std::vector<RequirementValidation> validateResults(
        const std::vector<GPSDenialTestResult>& results);

    /**
     * @brief Generate certification evidence
     */
    void generateCertificationReport(
        const std::vector<GPSDenialTestResult>& results,
        const std::string& output_path);

    void generateRequirementsTraceabilityMatrix(
        const std::vector<GPSDenialTestResult>& results,
        const std::string& output_path);

    void generateTestCoverageReport(
        const std::vector<GPSDenialTestResult>& results,
        const std::string& output_path);

    /**
     * @brief Aggregate statistics from multiple test runs
     */
    struct AggregateStatistics {
        int total_tests_executed{0};
        int tests_passed{0};
        int tests_failed{0};
        double pass_rate{0.0};

        // Detection statistics
        double average_detection_time_ms{0.0};
        double worst_case_detection_time_ms{0.0};
        double detection_success_rate{0.0};

        // INS performance statistics
        double average_drift_rate_m_per_min{0.0};
        double worst_case_drift_rate_m_per_min{0.0};
        double average_max_position_error_m{0.0};
        double worst_case_max_position_error_m{0.0};

        // Reacquisition statistics
        double average_reacquisition_time_ms{0.0};
        double worst_case_reacquisition_time_ms{0.0};
        double reacquisition_success_rate{0.0};

        // By scenario type
        std::map<GPSDenialType, int> tests_per_type;
        std::map<GPSDenialType, double> pass_rate_per_type;
    };

    AggregateStatistics computeAggregateStatistics(
        const std::vector<GPSDenialTestResult>& results);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Factory for creating standard GPS denial test scenarios
 */
class GPSDenialScenarioFactory {
public:
    /**
     * @brief Create comprehensive test suite for all GPS denial types
     */
    static std::vector<GPSDenialScenario> createFullTestSuite();

    /**
     * @brief Create test suite for specific flight phase
     */
    static std::vector<GPSDenialScenario> createFlightPhaseTestSuite(
        const std::string& flight_phase);

    /**
     * @brief Create stress test scenarios
     */
    static std::vector<GPSDenialScenario> createStressTestSuite();

    /**
     * @brief Create boundary condition test scenarios
     */
    static std::vector<GPSDenialScenario> createBoundaryTestSuite();

    /**
     * @brief Create scenarios for specific environmental conditions
     */
    static GPSDenialScenario createPolarRegionScenario();      // Limited satellite visibility
    static GPSDenialScenario createEquatorialScintillationScenario();
    static GPSDenialScenario createHighAltitudeScenario();
    static GPSDenialScenario createLowAltitudeUrbanScenario();
    static GPSDenialScenario createMountainTerrainScenario();

    /**
     * @brief Create scenarios from real world GPS denial events
     */
    static GPSDenialScenario createMiddleEastJammingScenario();
    static GPSDenialScenario createSolarStormScenario();
    static GPSDenialScenario createUSBInterferenceScenario();

    /**
     * @brief Parameterized scenario generation
     */
    static GPSDenialScenario createParameterizedScenario(
        GPSDenialType type,
        std::chrono::milliseconds duration,
        double severity,  // 0.0 to 1.0
        const std::string& flight_phase);
};

/**
 * @brief Integration with comprehensive fault injection framework
 */
class GPSDenialFaultInjectionAdapter {
public:
    GPSDenialFaultInjectionAdapter(
        ap::sensors::fault_injection::SensorFaultInjectionEngine* engine);

    /**
     * @brief Convert GPS denial scenario to fault injection config
     */
    ap::sensors::fault_injection::SensorFaultConfig
    convertToFaultConfig(const GPSDenialScenario& scenario);

    /**
     * @brief Execute GPS denial through fault injection framework
     */
    ap::sensors::fault_injection::SensorFaultInjectionEngine::SensorFaultResult
    injectGPSDenial(const GPSDenialScenario& scenario);

    /**
     * @brief Create multi sensor fault for GPS denial with INS degradation
     */
    ap::sensors::fault_injection::SensorFaultInjectionEngine::MultiSensorFault
    createGPSINSDegradationFault(
        const GPSDenialScenario& gps_scenario,
        double ins_degradation_factor);

private:
    ap::sensors::fault_injection::SensorFaultInjectionEngine* engine_;
};

} // namespace gps_testing
} // namespace sensors
} // namespace autopilot
