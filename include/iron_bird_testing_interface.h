#ifndef IRON_BIRD_TESTING_INTERFACE_H
#define IRON_BIRD_TESTING_INTERFACE_H

#include <memory>
#include <vector>
#include <map>
#include <string>
#include <functional>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <queue>
#include <optional>

#include "ap_types.h"
#include "hil_hardware_interfaces.h"
#include "hil_test_framework.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "sensor_interface.h"
#include "actuator_interface.h"
#include "avionics_bus_integration.h"
#include "aircraft_dynamics_model.h"

namespace ap {
namespace test {

/**
 * @brief Iron Bird Configuration for integrated aircraft systems testing
 * 
 * Represents the full aircraft systems configuration including:
 * - All avionics systems and their interconnections
 * - Hydraulic and electrical systems simulation
 * - Environmental control systems
 * - Full cockpit interface emulation
 */
struct IronBirdConfiguration {
    // Aircraft Configuration
    std::string aircraft_type = "Generic Transport";
    std::string certification_basis = "Part 25";
    
    // Systems Integration
    struct SystemsConfiguration {
        // Primary Flight Controls
        bool dual_channel_fcc = true;
        bool triple_redundant_fcs = true;
        bool active_sidestick_control = true;
        
        // Autopilot Systems
        bool dual_autopilot = true;
        bool autoland_capability = true;
        bool cat3_certification = true;
        
        // Navigation Systems
        bool dual_fms = true;
        bool triple_irs = true;
        bool dual_gps = true;
        bool dual_radio_altimeter = true;
        
        // Warning Systems
        bool gpws_enabled = true;
        bool tcas_enabled = true;
        bool windshear_detection = true;
        bool predictive_windshear = true;
        
        // Other Avionics
        bool weather_radar = true;
        bool datalink_enabled = true;
        bool satcom_enabled = true;
        bool efb_integration = true;
    } systems;
    
    // Hardware Configuration
    struct HardwareConfiguration {
        // Control Surfaces
        uint32_t num_ailerons = 4;
        uint32_t num_elevators = 2;
        uint32_t num_rudders = 1;
        uint32_t num_spoilers = 12;
        uint32_t num_flaps = 4;
        uint32_t num_slats = 8;
        uint32_t num_trim_surfaces = 3;
        
        // Actuators per Surface
        uint32_t actuators_per_aileron = 2;
        uint32_t actuators_per_elevator = 2;
        uint32_t actuators_per_rudder = 3;
        
        // Hydraulic Systems
        uint32_t num_hydraulic_systems = 3;
        double hydraulic_pressure_psi = 3000.0;
        
        // Electrical Systems
        uint32_t num_generators = 4;
        uint32_t num_batteries = 2;
        bool ram_air_turbine = true;
    } hardware;
    
    // Cockpit Configuration
    struct CockpitConfiguration {
        // Primary Flight Displays
        uint32_t num_pfd = 2;
        uint32_t num_nd = 2;
        uint32_t num_eicas = 2;
        
        // Control Panels
        bool mcp_panel = true;
        bool fms_cdus = true;
        uint32_t num_cdus = 3;
        
        // Physical Controls
        bool sidestick_controllers = true;
        bool throttle_quadrant = true;
        bool rudder_pedals = true;
        bool toe_brakes = true;
        
        // Overhead Panel
        bool full_overhead_panel = true;
        bool systems_synoptic_display = true;
    } cockpit;
    
    // Environmental Simulation
    struct EnvironmentalConfig {
        bool temperature_simulation = true;
        bool pressure_simulation = true;
        bool humidity_simulation = true;
        bool vibration_simulation = true;
        bool electromagnetic_interference = true;
        
        // Ranges
        double min_temperature_c = -55.0;
        double max_temperature_c = 70.0;
        double min_pressure_kpa = 18.8;  // 55,000 ft
        double max_pressure_kpa = 106.0; // Sea level
    } environmental;
};

/**
 * @brief Iron Bird System Interface
 * 
 * Represents a complete avionics system within the Iron Bird
 */
class IronBirdSystemInterface {
public:
    virtual ~IronBirdSystemInterface() = default;
    
    // System lifecycle
    virtual bool initialize(const IronBirdConfiguration& config) = 0;
    virtual bool powerOn() = 0;
    virtual bool powerOff() = 0;
    virtual bool reset() = 0;
    
    // System health
    virtual bool performPowerOnSelfTest() = 0;
    virtual bool performContinuousBuiltInTest() = 0;
    virtual std::string getSystemHealth() const = 0;
    
    // Data exchange
    virtual bool sendData(const std::string& interface_id, const void* data, size_t size) = 0;
    virtual bool receiveData(const std::string& interface_id, void* data, size_t size) = 0;
    
    // Synchronization
    virtual void syncWithSystemTime(std::chrono::microseconds system_time) = 0;
    virtual std::chrono::microseconds getSystemLatency() const = 0;
};

/**
 * @brief Iron Bird Testing Interface
 * 
 * Provides comprehensive testing capabilities for full aircraft systems
 * integration including all avionics, hydraulics, electrical, and
 * environmental systems per DO-178C DAL A requirements
 */
class IronBirdTestingInterface {
public:
    /**
     * @brief Test scenario for Iron Bird
     */
    struct TestScenario {
        std::string scenario_id;
        std::string description;
        std::string certification_reference; // DO-178C, ARP4754A reference
        
        // Flight Profile
        struct FlightProfile {
            std::vector<std::pair<double, AircraftState>> waypoints; // time, state
            std::vector<std::pair<double, AtmosphericConditions>> weather;
            std::vector<std::pair<double, std::string>> pilot_actions;
            std::vector<std::pair<double, std::string>> atc_instructions;
        } flight_profile;
        
        // System Failures to Inject
        struct FailureScenario {
            double injection_time_sec;
            std::string system_id;
            std::string failure_type;
            double failure_magnitude;
            double failure_duration_sec;
        };
        std::vector<FailureScenario> failures;
        
        // Expected Outcomes
        struct ExpectedOutcome {
            std::string outcome_id;
            std::string description;
            std::function<bool(const IronBirdTestingInterface&)> validation_function;
            double max_response_time_ms;
        };
        std::vector<ExpectedOutcome> expected_outcomes;
        
        // Performance Requirements
        struct PerformanceRequirement {
            std::string metric_name;
            double min_value;
            double max_value;
            std::string units;
        };
        std::vector<PerformanceRequirement> performance_requirements;
    };
    
    /**
     * @brief Iron Bird test results
     */
    struct TestResults {
        std::string scenario_id;
        std::chrono::system_clock::time_point test_start_time;
        std::chrono::system_clock::time_point test_end_time;
        double test_duration_sec;
        
        // Overall Results
        bool test_passed = false;
        std::vector<std::string> failures;
        std::vector<std::string> warnings;
        
        // System Integration Results
        struct SystemIntegrationMetrics {
            std::map<std::string, bool> system_health_status;
            std::map<std::string, double> inter_system_latencies_ms;
            std::map<std::string, uint32_t> message_counts;
            std::map<std::string, uint32_t> error_counts;
            uint32_t total_integration_errors;
        } integration_metrics;
        
        // Timing Analysis
        struct TimingAnalysis {
            std::map<std::string, double> worst_case_execution_times_ms;
            std::map<std::string, double> average_execution_times_ms;
            std::map<std::string, uint32_t> deadline_misses;
            std::map<std::string, double> jitter_measurements_ms;
            double max_end_to_end_latency_ms;
        } timing_analysis;
        
        // Performance Metrics
        struct PerformanceMetrics {
            // Flight Control Performance
            double max_altitude_deviation_ft;
            double max_heading_deviation_deg;
            double max_speed_deviation_kts;
            double max_bank_angle_overshoot_deg;
            double max_pitch_angle_overshoot_deg;
            
            // System Response Times
            double autopilot_engagement_time_ms;
            double mode_transition_time_ms;
            double envelope_protection_response_ms;
            double stall_protection_response_ms;
            double fault_detection_time_ms;
            double fault_recovery_time_ms;
            
            // Resource Utilization
            std::map<std::string, double> cpu_utilization_percent;
            std::map<std::string, double> memory_utilization_percent;
            std::map<std::string, double> bus_utilization_percent;
        } performance_metrics;
        
        // Certification Evidence
        struct CertificationEvidence {
            std::map<std::string, bool> requirement_compliance;
            std::map<std::string, std::string> evidence_artifacts;
            std::vector<std::string> deviations;
            std::vector<std::string> open_items;
        } certification_evidence;
    };
    
public:
    IronBirdTestingInterface();
    ~IronBirdTestingInterface();
    
    // Initialize Iron Bird with configuration
    bool initialize(const IronBirdConfiguration& config);
    
    // System Registration
    bool registerSystem(const std::string& system_id, 
                       std::shared_ptr<IronBirdSystemInterface> system);
    
    // Add specific avionics systems
    bool addFlightControlSystem(std::shared_ptr<FlightControlComputer> fcc1,
                               std::shared_ptr<FlightControlComputer> fcc2,
                               std::shared_ptr<FlightControlComputer> fcc3 = nullptr);
    
    bool addAutopilotSystem(std::shared_ptr<AutopilotFlightDirector> ap1,
                           std::shared_ptr<AutopilotFlightDirector> ap2);
    
    bool addFlightManagementSystem(std::shared_ptr<FMSInterface> fms1,
                                  std::shared_ptr<FMSInterface> fms2);
    
    bool addNavigationSystems(const std::vector<std::shared_ptr<NavigationSystem>>& nav_systems);
    
    bool addWarningSystems(std::shared_ptr<GPWSSystem> gpws,
                          std::shared_ptr<TCASInterface> tcas,
                          std::shared_ptr<WindshearDetection> windshear);
    
    // Hydraulic and Electrical Systems
    bool addHydraulicSystem(const std::string& system_id,
                           std::shared_ptr<HydraulicSystemInterface> hydraulics);
    
    bool addElectricalSystem(const std::string& system_id,
                            std::shared_ptr<ElectricalSystemInterface> electrical);
    
    // Cockpit Interface
    bool addCockpitDisplay(const std::string& display_id,
                          std::shared_ptr<CockpitDisplayInterface> display);
    
    bool addControlPanel(const std::string& panel_id,
                        std::shared_ptr<ControlPanelInterface> panel);
    
    bool addPhysicalControl(const std::string& control_id,
                           std::shared_ptr<PhysicalControlInterface> control);
    
    // Environmental Systems
    bool setEnvironmentalConditions(const EnvironmentalConditions& conditions);
    bool enableEnvironmentalSimulation(bool enable);
    
    // Test Execution
    TestResults executeScenario(const TestScenario& scenario);
    TestResults executeCertificationTest(const std::string& test_id);
    
    // Real-time Monitoring
    void startRealTimeMonitoring(std::function<void(const SystemState&)> callback);
    void stopRealTimeMonitoring();
    
    // Data Recording and Playback
    bool startRecording(const std::string& recording_id);
    bool stopRecording();
    bool playbackRecording(const std::string& recording_id);
    
    // System Integration Testing
    bool performSystemIntegrationTest();
    bool performEnd2EndLatencyTest();
    bool performBusLoadTest();
    bool performRedundancyTest();
    
    // Certification Tests
    bool performDO178CComplianceTest(DevelopmentAssuranceLevel dal);
    bool performARP4754ASystemTest();
    bool performDO160EnvironmentalTest();
    bool performDO254HardwareTest();
    
    // Fault Injection
    bool injectSystemFault(const std::string& system_id,
                          const std::string& fault_type,
                          double magnitude = 1.0,
                          std::chrono::milliseconds duration = std::chrono::milliseconds(0));
    
    bool injectMultipleSimultaneousFaults(
        const std::vector<std::tuple<std::string, std::string, double>>& faults);
    
    bool clearAllFaults();
    
    // Performance Analysis
    struct SystemPerformanceReport {
        std::map<std::string, double> worst_case_timings_ms;
        std::map<std::string, double> average_timings_ms;
        std::map<std::string, double> cpu_usage_percent;
        std::map<std::string, double> memory_usage_mb;
        std::map<std::string, uint32_t> message_rates_hz;
        std::map<std::string, double> error_rates_per_hour;
    };
    
    SystemPerformanceReport analyzeSystemPerformance();
    
    // Certification Evidence Generation
    bool generateDO178CEvidence(const std::string& output_dir);
    bool generateARP4754AEvidence(const std::string& output_dir);
    bool generateTestReport(const TestResults& results, const std::string& output_path);
    bool generateCertificationPackage(const std::string& output_dir);
    
    // System State Access
    AircraftState getCurrentAircraftState() const;
    std::map<std::string, std::string> getSystemStates() const;
    std::map<std::string, double> getSystemLatencies() const;
    
    // Configuration Management
    bool saveConfiguration(const std::string& config_path);
    bool loadConfiguration(const std::string& config_path);
    
    // Shutdown
    void shutdown();
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Iron Bird test scenario library
 */
class IronBirdScenarioLibrary {
public:
    // Certification Test Scenarios
    static IronBirdTestingInterface::TestScenario createTakeoffScenario();
    static IronBirdTestingInterface::TestScenario createLandingScenario();
    static IronBirdTestingInterface::TestScenario createAutolandCAT3Scenario();
    static IronBirdTestingInterface::TestScenario createGoAroundScenario();
    static IronBirdTestingInterface::TestScenario createEmergencyDescentScenario();
    
    // System Failure Scenarios
    static IronBirdTestingInterface::TestScenario createDualFCCFailureScenario();
    static IronBirdTestingInterface::TestScenario createTotalHydraulicFailureScenario();
    static IronBirdTestingInterface::TestScenario createElectricalEmergencyScenario();
    static IronBirdTestingInterface::TestScenario createMultipleSensorFailureScenario();
    
    // Environmental Test Scenarios
    static IronBirdTestingInterface::TestScenario createSevereWeatherScenario();
    static IronBirdTestingInterface::TestScenario createHighAltitudeScenario();
    static IronBirdTestingInterface::TestScenario createExtremeTemperatureScenario();
    static IronBirdTestingInterface::TestScenario createEMIScenario();
    
    // Performance Test Scenarios
    static IronBirdTestingInterface::TestScenario createMaximumLoadScenario();
    static IronBirdTestingInterface::TestScenario createMinimumEquipmentScenario();
    static IronBirdTestingInterface::TestScenario createRapidConfigurationChangeScenario();
    
    // Integration Test Scenarios
    static IronBirdTestingInterface::TestScenario createFullSystemIntegrationScenario();
    static IronBirdTestingInterface::TestScenario createAvionicsBusStressScenario();
    static IronBirdTestingInterface::TestScenario createRedundancySwitchingScenario();
    
    // Load scenario from file
    static std::optional<IronBirdTestingInterface::TestScenario> 
        loadScenario(const std::string& scenario_file);
    
    // Save scenario to file
    static bool saveScenario(const IronBirdTestingInterface::TestScenario& scenario,
                            const std::string& scenario_file);
};

} // namespace test
} // namespace ap

#endif // IRON_BIRD_TESTING_INTERFACE_H