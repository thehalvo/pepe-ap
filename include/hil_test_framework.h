#ifndef HIL_TEST_FRAMEWORK_H
#define HIL_TEST_FRAMEWORK_H

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <fstream>
#include <map>

#include "ap_types.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "processor_utilization_meter.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "sensor_interface.h"
#include "data_fusion.h"

namespace ap {
namespace test {

/**
 * @brief HIL test configuration parameters
 */
struct HILTestConfig {
    // Timing configuration
    double update_frequency_hz = 50.0;         // Test update frequency
    double max_test_duration_sec = 60.0;       // Maximum test duration
    double real_time_factor = 1.0;             // Real-time factor (1.0 = real-time)
    
    // Data logging configuration
    bool enable_logging = true;                 // Enable data logging
    std::string log_directory = "hil_logs";    // Log directory
    std::string test_name = "hil_test";        // Test name prefix

    bool enable_result_reporting = true;
    std::string result_directory = "hil_certification_results";
    std::string software_version = "unversioned";
    std::string hardware_configuration = "host";
    
    // Performance monitoring
    bool enable_timing_validation = true;      // Enable timing requirement validation
    bool validate_sps_timing = true;           // Validate stall protection response timing
    double max_loop_latency_ms = 50.0;        // Maximum allowable loop latency
    double max_fcc_execution_time_ms = 20.0;  // Maximum FCC execution time (DO-178C DAL A/B)
    
    // Additional timing requirements per specifications
    double max_sensor_pipeline_latency_ms = 50.0;  // Sensor → fused state latency
    double max_fep_response_time_ms = 200.0;       // FEP envelope detection → intervention
    double max_sps_shaker_response_ms = 100.0;     // Stall detection → shaker activation
    double max_sps_pusher_response_ms = 1000.0;    // Critical AoA → pusher activation
    double max_mode_transition_time_ms = 1000.0;   // Mode change request → completion
    double max_pilot_override_response_ms = 100.0; // Pilot input → autopilot disengagement
    double max_fault_detection_time_ms = 200.0;    // Fault occurrence → detection/alert
    
    // CPU utilization monitoring
    bool enable_cpu_monitoring = true;         // Enable CPU utilization tracking
    double max_cpu_utilization_percent = 70.0; // Maximum CPU utilization (70% requirement)
    
    // Fault injection configuration
    bool enable_fault_injection = false;       // Enable automatic fault injection
    double fault_injection_probability = 0.01; // Probability of fault per cycle
    
    // Certification test requirements
    bool validate_do178c_requirements = true;  // Validate DO-178C timing requirements
    bool validate_performance_requirements = true; // Validate performance requirements
};

/**
 * @brief HIL test results and metrics
 */
struct HILTestResults {
    // Test execution metrics
    bool test_passed = false;
    std::string test_case_id;
    std::string test_name;
    std::vector<std::string> requirement_ids;
    double actual_duration_sec = 0.0;
    int total_cycles = 0;
    int failed_cycles = 0;
    
    // Timing metrics
    double min_loop_latency_ms = 0.0;
    double max_loop_latency_ms = 0.0;
    double avg_loop_latency_ms = 0.0;
    double max_fcc_execution_time_ms = 0.0;
    double avg_fcc_execution_time_ms = 0.0;
    int fcc_samples = 0;
    
    // Extended timing metrics per requirements
    double max_sensor_pipeline_latency_ms = 0.0;
    double avg_sensor_pipeline_latency_ms = 0.0;
    double max_fep_response_time_ms = 0.0;
    double avg_fep_response_time_ms = 0.0;
    double max_sps_response_time_ms = 0.0;
    double avg_sps_response_time_ms = 0.0;
    double max_sps_pusher_response_time_ms = 0.0;
    double avg_sps_pusher_response_time_ms = 0.0;
    double max_mode_transition_time_ms = 0.0;
    double avg_mode_transition_time_ms = 0.0;
    double pilot_override_response_time_ms = 0.0;
    
    // CPU utilization metrics
    double max_cpu_utilization_percent = 0.0;
    double avg_cpu_utilization_percent = 0.0;
    
    // Detailed timing violation counts
    int loop_timing_violations = 0;
    int fcc_timing_violations = 0;
    int sensor_timing_violations = 0;
    int fep_timing_violations = 0;
    int sps_timing_violations = 0;
    int sps_pusher_timing_violations = 0;
    int mode_transition_violations = 0;
    int cpu_utilization_violations = 0;
    
    // Performance metrics
    double max_altitude_error_ft = 0.0;
    double max_heading_error_deg = 0.0;
    double max_speed_error_kts = 0.0;
    
    // Fault detection metrics
    int sensor_faults_injected = 0;
    int sensor_faults_detected = 0;
    int actuator_faults_injected = 0;
    int actuator_faults_detected = 0;
    double fault_detection_time_ms = 0.0;

    int channel_failovers_injected = 0;
    int channel_failovers_successful = 0;
    double max_failover_transient_deg = 0.0;

    int functional_modes_tested = 0;
    int functional_modes_passed = 0;
    bool normal_operation_validated = false;
    bool fault_operation_validated = false;
    
    // Safety metrics
    bool envelope_protection_triggered = false;
    bool stall_protection_triggered = false;
    int safety_intervention_count = 0;
    double safety_response_time_ms = 0.0;
    
    // Error log
    std::vector<std::string> error_messages;
    std::vector<std::string> warning_messages;
};

/**
 * @brief HIL test scenario definition
 */
struct HILTestScenario {
    std::string test_case_id;
    std::string name;
    std::string description;
    std::vector<std::string> requirement_ids;
    std::function<void()> setup_function;
    std::function<bool()> completion_criteria;
    std::function<void(HILTestResults&)> validation_function;
    HILTestConfig config;
};

/**
 * @brief Data logger for HIL tests
 */
class HILDataLogger {
public:
    HILDataLogger(const std::string& log_directory, const std::string& test_name);
    ~HILDataLogger();
    
    bool initialize();
    void logData(
        double timestamp_sec,
        const ap::test::AirData& air_data,
        const ap::test::InertialData& inertial_data,
        const ControlCommands& control_commands,
        const avionics::AutopilotCommands& autopilot_commands,
        const ProtectionStatus& fep_status,
        const ProtectionStatus& sps_status);
    
    void logEvent(const std::string& event_type, const std::string& description);
    void logTiming(const std::string& component, double execution_time_ms);
    void logFault(const std::string& component, const std::string& fault_type);
    void logCPUUtilization(double cpu_percent);
    void logTimingViolation(const std::string& component, const std::string& requirement, 
                           double actual_time_ms, double limit_ms);
    void finalize();

private:
    std::string log_directory_;
    std::string test_name_;
    std::ofstream data_log_;
    std::ofstream event_log_;
    std::ofstream timing_log_;
    std::ofstream fault_log_;
    std::mutex log_mutex_;
    bool initialized_;
};

/**
 * @brief Hardware-in-the-Loop Test Framework
 * 
 * Provides comprehensive HIL testing capabilities for the autopilot system,
 * including real-time simulation, fault injection, performance monitoring,
 * and certification compliance validation.
 */
class HILTestFramework {
public:
    HILTestFramework();
    ~HILTestFramework();
    
    // Initialize the HIL framework
    bool initialize(const HILTestConfig& config);
    
    // Add system components
    void addFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc);
    void addAutopilotFlightDirector(std::shared_ptr<AutopilotFlightDirector> afd);
    void addFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep);
    void addStallProtectionSystem(std::shared_ptr<StallProtectionSystem> sps);
    void addDataFusionManager(std::shared_ptr<DataFusionManager> dfm);
    
    // Configure aircraft dynamics model
    void setAircraftDynamicsModel(std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    // Add sensors
    void addAirDataSensors(const std::vector<std::shared_ptr<AirDataSensor>>& sensors);
    void addInertialSensors(const std::vector<std::shared_ptr<InertialSensor>>& sensors);
    
    // Run predefined test scenarios
    HILTestResults runScenario(const HILTestScenario& scenario);
    
    // Run custom test with configuration
    HILTestResults runTest(
        const HILTestConfig& config,
        std::function<void()> test_setup,
        std::function<bool()> completion_criteria,
        std::function<void(HILTestResults&)> validation_function);
    
    // Built-in test scenarios
    HILTestResults runFCCLatencyTest();
    HILTestResults runSensorFaultDetectionTest();
    HILTestResults runEnvelopeProtectionTest();
    HILTestResults runStallProtectionTest();
    HILTestResults runModeTransitionTest();
    HILTestResults runCertificationTest();
    
    // Fault injection methods
    void injectSensorFault(const std::string& sensor_type, const std::string& fault_type);
    void injectActuatorFault(const std::string& actuator_type, const std::string& fault_type);
    void injectSystemFault(const std::string& system_type, const std::string& fault_type);
    void clearAllFaults();
    
    // Get current system state
    AircraftState getCurrentAircraftState() const;
    AirData getCurrentAirData() const;
    InertialData getCurrentInertialData() const;
    ControlCommands getCurrentControlCommands() const;
    int getSafetyInterventionCount() const;
    bool isSensorFaultDetected(const std::string& sensor_id) const;
    
    // Performance monitoring
    double getMeanLoopLatency() const;
    double getMaxLoopLatency() const;
    double getMeanFCCExecutionTime() const;
    double getMaxFCCExecutionTime() const;
    
    // Shut down the framework
    void shutdown();

    // Execute a single system cycle (used by external test executors)
    void executeSystemCycle();

private:
    // Configuration
    HILTestConfig config_;
    
    // System components
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<AFDMFCCCommandInterface> afdm_fcc_command_interface_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<DataFusionManager> data_fusion_manager_;
    std::shared_ptr<AircraftDynamicsModel> aircraft_model_;
    
    // Sensors
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    
    // Data logging
    std::unique_ptr<HILDataLogger> data_logger_;
    
    // Test execution state
    std::atomic<bool> running_;
    std::atomic<bool> test_active_;
    std::thread execution_thread_;
    mutable std::mutex state_mutex_;
    
    // Current system state
    AircraftState current_aircraft_state_;
    ap::test::AirData current_air_data_;
    ap::test::InertialData current_inertial_data_;
    ControlCommands current_control_commands_;
    std::function<void(AircraftState&)> prepare_autopilot_input_;
    avionics::AutopilotCommands current_autopilot_commands_;
    ProtectionStatus current_fep_status_;
    ProtectionStatus current_sps_status_;
    
    // Timing measurements
    std::vector<double> loop_latency_history_;
    std::vector<double> afd_execution_time_history_;
    std::vector<double> fcc_execution_time_history_;
    std::vector<double> sensor_pipeline_latency_history_;
    std::vector<double> fep_execution_time_history_;
    std::vector<double> sps_execution_time_history_;
    std::vector<double> fep_response_time_history_;
    std::vector<double> sps_response_time_history_;
    std::vector<double> sps_pusher_response_time_history_;
    std::vector<double> mode_transition_time_history_;
    std::vector<double> cpu_utilization_history_;
    ProcessorUtilizationMeter processor_utilization_meter_;
    std::chrono::high_resolution_clock::time_point last_cycle_start_;
    std::chrono::high_resolution_clock::time_point sensor_update_start_;
    std::chrono::high_resolution_clock::time_point previous_air_data_sample_time_;
    double previous_air_data_altitude_ft_ = 0.0;
    bool has_previous_air_data_sample_ = false;
    std::chrono::high_resolution_clock::time_point fep_detection_start_;
    std::chrono::high_resolution_clock::time_point sps_detection_start_;
    std::chrono::high_resolution_clock::time_point sps_shaker_detection_start_;
    std::chrono::high_resolution_clock::time_point sps_pusher_detection_start_;
    std::chrono::high_resolution_clock::time_point mode_transition_start_;
    std::map<LimitType, std::pair<std::chrono::high_resolution_clock::time_point, bool>> fep_limit_detections_;
    
    // Timing validation state
    bool fep_envelope_detected_ = false;
    bool sps_condition_detected_ = false;
    bool sps_shaker_condition_detected_ = false;
    bool sps_pusher_condition_detected_ = false;
    bool sps_shaker_response_recorded_ = false;
    bool sps_pusher_response_recorded_ = false;
    bool sps_intervention_recorded_ = false;
    bool mode_transition_requested_ = false;
    bool fep_activation_event_logged_ = false;
    bool sps_shaker_event_logged_ = false;
    bool sps_pusher_event_logged_ = false;
    bool envelope_protection_triggered_ = false;
    bool stall_protection_triggered_ = false;
    std::atomic<int> safety_intervention_count_{0};
    
    // Fault injection state
    std::map<std::string, std::string> active_faults_;
    std::map<std::string, bool> sensor_fault_active_;
    mutable std::mutex fault_mutex_;
    int sensor_faults_injected_ = 0;
    int sensor_faults_detected_ = 0;
    double fault_detection_time_ms_ = 0.0;
    std::mt19937 fault_injection_rng_;
    
    // Internal methods
    void executionLoop();
    void updateAircraftDynamics(double dt_seconds);
    void updateSensorData();
    void monitorSensorFaults();
    void processAutopilotLogic();
    void processFlightControlComputer();
    void processFlightEnvelopeProtection();
    void processStallProtection();
    void validateTiming();
    void injectRandomFaults();
    void monitorCPUUtilization();
    void logCycleData(double timestamp);

    bool recordResult(
        const HILTestConfig& config,
        const std::string& test_case_id,
        const std::string& test_name,
        const std::string& description,
        const std::vector<std::string>& requirement_ids,
        HILTestResults& results);
    
    // Timing measurement helpers
    template<typename Func>
    double measureExecutionTime(Func func);
    
    // Validation helpers
    bool validateFCCTimingRequirements() const;
    bool validateSensorTimingRequirements() const;
    bool validateFEPTimingRequirements() const;
    bool validateSPSTimingRequirements() const;
    bool validatePerformanceRequirements() const;
    
    // Built-in scenario implementations
    HILTestScenario createFCCLatencyScenario();
    HILTestScenario createSensorFaultDetectionScenario();
    HILTestScenario createEnvelopeProtectionScenario();
    HILTestScenario createStallProtectionScenario();
    HILTestScenario createModeTransitionScenario();
    HILTestScenario createCertificationScenario();
};

/**
 * @brief HIL test utilities
 */
class HILTestUtils {
public:
    // Create standard test configurations
    static HILTestConfig createStandardTestConfig();
    static HILTestConfig createPerformanceTestConfig();
    static HILTestConfig createFaultInjectionTestConfig();
    static HILTestConfig createCertificationTestConfig();
    
    // Create test scenarios with aircraft dynamics
    static std::shared_ptr<AircraftDynamicsModel> createStandardAircraft();
    static std::shared_ptr<AircraftDynamicsModel> createLightAircraft();
    static std::shared_ptr<AircraftDynamicsModel> createHeavyAircraft();
    
    // Create environmental conditions
    static AtmosphericConditions createStandardAtmosphere();
    static AtmosphericConditions createTurbulentAtmosphere();
    static AtmosphericConditions createHighAltitudeAtmosphere();
    static AtmosphericConditions createWindyConditions();
    
    // Test data validation
    static std::vector<std::string> holdAccuracyViolations(
        const AutopilotState& director, const AircraftState& aircraft);
    static bool validateTestResults(const HILTestResults& results, const HILTestConfig& config);
    static void generateTestReport(const HILTestResults& results, const std::string& output_file);
    static void generateCertificationReport(const std::vector<HILTestResults>& results, const std::string& output_file);
};

} // namespace test
} // namespace ap

#endif // HIL_TEST_FRAMEWORK_H
