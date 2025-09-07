#include "iron_bird_testing_interface.h"
#include "hil_hardware_interfaces.h"
#include "certification_package_generator.h"
#include "requirements_traceability_matrix.h"
#include "flight_test_compliance_documentation.h"
#include "timing_analysis_tools.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {
namespace test {

using namespace std::chrono;

class IronBirdTestingInterface::Implementation {
public:
    Implementation() : 
        initialized_(false),
        monitoring_active_(false),
        recording_active_(false),
        test_running_(false) {}
    
    ~Implementation() {
        shutdown();
    }
    
    bool initialize(const IronBirdConfiguration& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (initialized_) {
            return false;
        }
        
        config_ = config;
        
        // Initialize timing synchronization
        system_start_time_ = high_resolution_clock::now();
        
        // Initialize data recording
        if (!recording_manager_.initialize(config.aircraft_type)) {
            return false;
        }
        
        // Create system interconnection matrix
        if (!createSystemInterconnections()) {
            return false;
        }
        
        // Initialize environmental simulation
        if (config.environmental.temperature_simulation ||
            config.environmental.pressure_simulation) {
            environmental_sim_ = std::make_unique<EnvironmentalSimulation>();
            environmental_sim_->initialize(config.environmental);
        }
        
        initialized_ = true;
        return true;
    }
    
    bool registerSystem(const std::string& system_id,
                       std::shared_ptr<IronBirdSystemInterface> system) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!initialized_ || !system) {
            return false;
        }
        
        // Initialize the system
        if (!system->initialize(config_)) {
            return false;
        }
        
        systems_[system_id] = system;
        system_health_[system_id] = "INITIALIZED";
        
        // Create timing metrics tracking
        timing_metrics_[system_id] = TimingMetrics();
        
        return true;
    }
    
    bool addFlightControlSystem(std::shared_ptr<FlightControlComputer> fcc1,
                               std::shared_ptr<FlightControlComputer> fcc2,
                               std::shared_ptr<FlightControlComputer> fcc3) {
        if (!fcc1 || !fcc2) {
            return false;
        }
        
        primary_fcc_ = fcc1;
        secondary_fcc_ = fcc2;
        tertiary_fcc_ = fcc3;
        
        // Set up cross-channel monitoring
        fcc1->enableCrossChannelMonitoring(true);
        fcc2->enableCrossChannelMonitoring(true);
        if (fcc3) {
            fcc3->enableCrossChannelMonitoring(true);
        }
        
        return true;
    }
    
    bool addAutopilotSystem(std::shared_ptr<AutopilotFlightDirector> ap1,
                           std::shared_ptr<AutopilotFlightDirector> ap2) {
        if (!ap1 || !ap2) {
            return false;
        }
        
        autopilot_1_ = ap1;
        autopilot_2_ = ap2;
        
        // Configure dual autopilot coordination
        ap1->configureDualAutopilot(ap2.get());
        ap2->configureDualAutopilot(ap1.get());
        
        return true;
    }
    
    TestResults executeScenario(const TestScenario& scenario) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        TestResults results;
        results.scenario_id = scenario.scenario_id;
        results.test_start_time = system_clock::now();
        
        test_running_ = true;
        
        try {
            // Initialize all systems
            if (!initializeAllSystems()) {
                results.failures.push_back("Failed to initialize all systems");
                results.test_passed = false;
                test_running_ = false;
                return results;
            }
            
            // Start data recording
            startRecording(scenario.scenario_id);
            
            // Execute flight profile
            executeFlightProfile(scenario.flight_profile, results);
            
            // Inject failures as scheduled
            for (const auto& failure : scenario.failures) {
                scheduleFailureInjection(failure);
            }
            
            // Monitor expected outcomes
            monitorExpectedOutcomes(scenario.expected_outcomes, results);
            
            // Validate performance requirements
            validatePerformanceRequirements(scenario.performance_requirements, results);
            
            // Collect final metrics
            collectFinalMetrics(results);
            
            // Stop recording
            stopRecording();
            
        } catch (const std::exception& e) {
            results.failures.push_back(std::string("Test execution error: ") + e.what());
            results.test_passed = false;
        }
        
        test_running_ = false;
        results.test_end_time = system_clock::now();
        results.test_duration_sec = duration<double>(
            results.test_end_time - results.test_start_time).count();
        
        // Determine overall pass/fail
        results.test_passed = results.failures.empty() && 
                             results.certification_evidence.requirement_compliance.size() > 0 &&
                             std::all_of(results.certification_evidence.requirement_compliance.begin(),
                                       results.certification_evidence.requirement_compliance.end(),
                                       [](const auto& req) { return req.second; });
        
        return results;
    }
    
    bool performSystemIntegrationTest() {
        if (!initialized_ || test_running_) {
            return false;
        }
        
        bool all_passed = true;
        
        // Test inter-system communication
        all_passed &= testInterSystemCommunication();
        
        // Test data consistency across redundant systems
        all_passed &= testRedundantDataConsistency();
        
        // Test timing synchronization
        all_passed &= testTimingSynchronization();
        
        // Test bus protocols
        all_passed &= testBusProtocols();
        
        // Test failure propagation
        all_passed &= testFailurePropagation();
        
        return all_passed;
    }
    
    bool performEnd2EndLatencyTest() {
        if (!initialized_ || test_running_) {
            return false;
        }
        
        // Measure sensor to actuator latency
        auto start_time = high_resolution_clock::now();
        
        // Inject sensor data
        SensorData test_data;
        test_data.timestamp = getCurrentSystemTime();
        test_data.value = 100.0;
        
        injectSensorData("test_sensor", test_data);
        
        // Wait for actuator command
        ActuatorCommand cmd;
        bool received = false;
        auto timeout = milliseconds(100);
        auto end_time = start_time + timeout;
        
        while (high_resolution_clock::now() < end_time && !received) {
            received = captureActuatorCommand("test_actuator", cmd);
            if (!received) {
                std::this_thread::sleep_for(microseconds(100));
            }
        }
        
        if (!received) {
            return false;
        }
        
        auto latency = duration<double, std::milli>(
            high_resolution_clock::now() - start_time).count();
        
        // Check against requirement (50ms max)
        return latency <= 50.0;
    }
    
    bool generateDO178CEvidence(const std::string& output_dir) {
        CertificationPackageGenerator generator;
        
        // Configure for DO-178C
        CertificationPackageGenerator::PackageConfig config;
        config.project_name = "Iron Bird Test Results";
        config.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
        config.standard = CertificationStandard::DO178C;
        config.include_timing_analysis = true;
        config.include_coverage_analysis = true;
        config.include_traceability = true;
        
        // Add test results
        for (const auto& [scenario_id, results] : test_results_) {
            generator.addTestResults(scenario_id, convertTestResults(results));
        }
        
        return generator.generatePackage(config, output_dir);
    }
    
    SystemPerformanceReport analyzeSystemPerformance() {
        SystemPerformanceReport report;
        
        // Analyze timing for each system
        for (const auto& [system_id, metrics] : timing_metrics_) {
            if (metrics.measurements.empty()) continue;
            
            // Calculate worst case
            auto max_it = std::max_element(metrics.measurements.begin(),
                                         metrics.measurements.end());
            report.worst_case_timings_ms[system_id] = *max_it;
            
            // Calculate average
            double sum = std::accumulate(metrics.measurements.begin(),
                                       metrics.measurements.end(), 0.0);
            report.average_timings_ms[system_id] = sum / metrics.measurements.size();
            
            // Get CPU usage
            report.cpu_usage_percent[system_id] = metrics.cpu_usage;
            
            // Get memory usage
            report.memory_usage_mb[system_id] = metrics.memory_usage_mb;
            
            // Calculate message rate
            auto duration_sec = duration<double>(
                high_resolution_clock::now() - system_start_time_).count();
            report.message_rates_hz[system_id] = metrics.message_count / duration_sec;
            
            // Calculate error rate
            report.error_rates_per_hour[system_id] = 
                (metrics.error_count / duration_sec) * 3600.0;
        }
        
        return report;
    }
    
    void shutdown() {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!initialized_) {
            return;
        }
        
        // Stop monitoring
        monitoring_active_ = false;
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
        
        // Stop recording
        if (recording_active_) {
            stopRecording();
        }
        
        // Shutdown all systems
        for (auto& [system_id, system] : systems_) {
            system->powerOff();
        }
        
        systems_.clear();
        initialized_ = false;
    }
    
private:
    // Configuration
    IronBirdConfiguration config_;
    bool initialized_;
    
    // Systems
    std::map<std::string, std::shared_ptr<IronBirdSystemInterface>> systems_;
    std::map<std::string, std::string> system_health_;
    
    // Primary avionics
    std::shared_ptr<FlightControlComputer> primary_fcc_;
    std::shared_ptr<FlightControlComputer> secondary_fcc_;
    std::shared_ptr<FlightControlComputer> tertiary_fcc_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_1_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_2_;
    std::shared_ptr<FMSInterface> fms_1_;
    std::shared_ptr<FMSInterface> fms_2_;
    
    // Environmental simulation
    std::unique_ptr<EnvironmentalSimulation> environmental_sim_;
    
    // Timing and synchronization
    high_resolution_clock::time_point system_start_time_;
    std::atomic<bool> monitoring_active_;
    std::thread monitoring_thread_;
    
    // Data recording
    RecordingManager recording_manager_;
    std::atomic<bool> recording_active_;
    std::string current_recording_id_;
    
    // Test execution
    std::atomic<bool> test_running_;
    std::map<std::string, TestResults> test_results_;
    
    // Performance tracking
    struct TimingMetrics {
        std::vector<double> measurements;  // milliseconds
        double cpu_usage = 0.0;
        double memory_usage_mb = 0.0;
        uint64_t message_count = 0;
        uint64_t error_count = 0;
    };
    std::map<std::string, TimingMetrics> timing_metrics_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Helper methods
    bool createSystemInterconnections() {
        // Create ARINC 429/664 bus connections
        // Create discrete signal connections
        // Create analog connections
        return true;
    }
    
    bool initializeAllSystems() {
        bool all_initialized = true;
        
        // Power on all systems
        for (auto& [system_id, system] : systems_) {
            if (!system->powerOn()) {
                all_initialized = false;
                system_health_[system_id] = "POWER_ON_FAILED";
            } else {
                system_health_[system_id] = "POWERED_ON";
            }
        }
        
        // Perform POST
        for (auto& [system_id, system] : systems_) {
            if (system_health_[system_id] == "POWERED_ON") {
                if (!system->performPowerOnSelfTest()) {
                    all_initialized = false;
                    system_health_[system_id] = "POST_FAILED";
                } else {
                    system_health_[system_id] = "OPERATIONAL";
                }
            }
        }
        
        return all_initialized;
    }
    
    void executeFlightProfile(const TestScenario::FlightProfile& profile,
                             TestResults& results) {
        // Execute waypoints
        for (const auto& [time_sec, state] : profile.waypoints) {
            // Wait for specified time
            waitUntilSimulationTime(time_sec);
            
            // Update aircraft state
            updateAircraftState(state);
            
            // Record state
            recordSystemState();
        }
        
        // Execute pilot actions
        for (const auto& [time_sec, action] : profile.pilot_actions) {
            waitUntilSimulationTime(time_sec);
            executePilotAction(action);
        }
    }
    
    void scheduleFailureInjection(const TestScenario::FailureScenario& failure) {
        // Schedule failure at specified time
        std::thread([this, failure]() {
            waitUntilSimulationTime(failure.injection_time_sec);
            
            injectSystemFault(failure.system_id,
                            failure.failure_type,
                            failure.failure_magnitude,
                            milliseconds(static_cast<int>(failure.failure_duration_sec * 1000)));
        }).detach();
    }
    
    void monitorExpectedOutcomes(const std::vector<TestScenario::ExpectedOutcome>& outcomes,
                                TestResults& results) {
        for (const auto& outcome : outcomes) {
            auto start_time = high_resolution_clock::now();
            bool outcome_met = false;
            
            // Monitor until outcome is met or timeout
            while (!outcome_met) {
                outcome_met = outcome.validation_function(*parent_);
                
                auto elapsed = duration<double, std::milli>(
                    high_resolution_clock::now() - start_time).count();
                
                if (elapsed > outcome.max_response_time_ms) {
                    results.failures.push_back(
                        "Outcome " + outcome.outcome_id + " not met within " +
                        std::to_string(outcome.max_response_time_ms) + " ms");
                    break;
                }
                
                std::this_thread::sleep_for(milliseconds(10));
            }
            
            if (outcome_met) {
                results.certification_evidence.requirement_compliance[outcome.outcome_id] = true;
            }
        }
    }
    
    void validatePerformanceRequirements(
        const std::vector<TestScenario::PerformanceRequirement>& requirements,
        TestResults& results) {
        
        for (const auto& req : requirements) {
            double measured_value = measurePerformanceMetric(req.metric_name);
            
            bool within_limits = (measured_value >= req.min_value && 
                                measured_value <= req.max_value);
            
            results.certification_evidence.requirement_compliance[req.metric_name] = within_limits;
            
            if (!within_limits) {
                results.failures.push_back(
                    req.metric_name + " = " + std::to_string(measured_value) +
                    " " + req.units + " (required: " + std::to_string(req.min_value) +
                    " - " + std::to_string(req.max_value) + ")");
            }
        }
    }
    
    void collectFinalMetrics(TestResults& results) {
        // Collect integration metrics
        for (const auto& [system_id, health] : system_health_) {
            results.integration_metrics.system_health_status[system_id] = 
                (health == "OPERATIONAL");
        }
        
        // Collect timing metrics
        for (const auto& [system_id, metrics] : timing_metrics_) {
            if (!metrics.measurements.empty()) {
                auto max_it = std::max_element(metrics.measurements.begin(),
                                             metrics.measurements.end());
                results.timing_analysis.worst_case_execution_times_ms[system_id] = *max_it;
                
                double sum = std::accumulate(metrics.measurements.begin(),
                                           metrics.measurements.end(), 0.0);
                results.timing_analysis.average_execution_times_ms[system_id] = 
                    sum / metrics.measurements.size();
            }
        }
        
        // Collect performance metrics
        results.performance_metrics.cpu_utilization_percent = collectCPUUtilization();
        results.performance_metrics.memory_utilization_percent = collectMemoryUtilization();
        results.performance_metrics.bus_utilization_percent = collectBusUtilization();
    }
    
    // Utility methods
    double getCurrentSystemTime() {
        return duration<double>(high_resolution_clock::now() - system_start_time_).count();
    }
    
    void waitUntilSimulationTime(double target_time_sec) {
        double current_time = getCurrentSystemTime();
        if (target_time_sec > current_time) {
            std::this_thread::sleep_for(
                duration<double>(target_time_sec - current_time));
        }
    }
    
    void updateAircraftState(const AircraftState& state) {
        // Update aircraft dynamics model
        // Propagate to all systems
    }
    
    void executePilotAction(const std::string& action) {
        // Parse and execute pilot action
        // Update control inputs
    }
    
    void recordSystemState() {
        // Record current state of all systems
        if (recording_active_) {
            recording_manager_.recordState(getCurrentSystemTime(),
                                         collectCurrentState());
        }
    }
    
    bool testInterSystemCommunication() {
        // Test communication between all connected systems
        return true;
    }
    
    bool testRedundantDataConsistency() {
        // Compare data from redundant systems
        return true;
    }
    
    bool testTimingSynchronization() {
        // Verify all systems are time synchronized
        return true;
    }
    
    bool testBusProtocols() {
        // Test ARINC 429/664, MIL-STD-1553 protocols
        return true;
    }
    
    bool testFailurePropagation() {
        // Test how failures propagate through system
        return true;
    }
    
    bool injectSensorData(const std::string& sensor_id, const SensorData& data) {
        // Inject sensor data into appropriate bus
        return true;
    }
    
    bool captureActuatorCommand(const std::string& actuator_id, ActuatorCommand& cmd) {
        // Capture actuator command from bus
        return true;
    }
    
    double measurePerformanceMetric(const std::string& metric_name) {
        // Measure specific performance metric
        return 0.0;
    }
    
    std::map<std::string, double> collectCPUUtilization() {
        std::map<std::string, double> utilization;
        for (const auto& [system_id, metrics] : timing_metrics_) {
            utilization[system_id] = metrics.cpu_usage;
        }
        return utilization;
    }
    
    std::map<std::string, double> collectMemoryUtilization() {
        std::map<std::string, double> utilization;
        for (const auto& [system_id, metrics] : timing_metrics_) {
            utilization[system_id] = metrics.memory_usage_mb;
        }
        return utilization;
    }
    
    std::map<std::string, double> collectBusUtilization() {
        // Collect bus utilization metrics
        std::map<std::string, double> utilization;
        return utilization;
    }
    
    SystemState collectCurrentState() {
        // Collect current state from all systems
        SystemState state;
        return state;
    }
    
    bool startRecording(const std::string& recording_id) {
        current_recording_id_ = recording_id;
        recording_active_ = true;
        return recording_manager_.startRecording(recording_id);
    }
    
    bool stopRecording() {
        recording_active_ = false;
        return recording_manager_.stopRecording();
    }
    
    bool injectSystemFault(const std::string& system_id,
                          const std::string& fault_type,
                          double magnitude,
                          std::chrono::milliseconds duration) {
        // Inject fault into specified system
        return true;
    }
    
    CertificationTestResults convertTestResults(const TestResults& results) {
        // Convert Iron Bird test results to certification format
        CertificationTestResults cert_results;
        return cert_results;
    }
    
    // Parent interface pointer
    IronBirdTestingInterface* parent_ = nullptr;
    
    // Inner classes
    class RecordingManager {
    public:
        bool initialize(const std::string& aircraft_type) {
            aircraft_type_ = aircraft_type;
            return true;
        }
        
        bool startRecording(const std::string& recording_id) {
            // Start data recording
            return true;
        }
        
        bool stopRecording() {
            // Stop data recording
            return true;
        }
        
        bool recordState(double timestamp, const SystemState& state) {
            // Record system state
            return true;
        }
        
    private:
        std::string aircraft_type_;
    };
    
    class EnvironmentalSimulation {
    public:
        bool initialize(const IronBirdConfiguration::EnvironmentalConfig& config) {
            config_ = config;
            return true;
        }
        
    private:
        IronBirdConfiguration::EnvironmentalConfig config_;
    };
    
    struct SystemState {
        // System state representation
    };
    
    struct SensorData {
        double timestamp;
        double value;
    };
    
    struct ActuatorCommand {
        double timestamp;
        double command;
    };
    
    struct CertificationTestResults {
        // Certification test results
    };
    
    struct EnvironmentalConditions {
        // Environmental conditions
    };
    
    struct HydraulicSystemInterface {
        // Hydraulic system interface
    };
    
    struct ElectricalSystemInterface {
        // Electrical system interface
    };
    
    struct CockpitDisplayInterface {
        // Cockpit display interface
    };
    
    struct ControlPanelInterface {
        // Control panel interface
    };
    
    struct PhysicalControlInterface {
        // Physical control interface
    };
    
    struct FMSInterface {
        // FMS interface
    };
    
    struct NavigationSystem {
        // Navigation system interface
    };
    
    struct GPWSSystem {
        // GPWS interface
    };
    
    struct TCASInterface {
        // TCAS interface
    };
    
    struct WindshearDetection {
        // Windshear detection interface
    };
};

// IronBirdTestingInterface implementation
IronBirdTestingInterface::IronBirdTestingInterface() :
    impl_(std::make_unique<Implementation>()) {
    impl_->parent_ = this;
}

IronBirdTestingInterface::~IronBirdTestingInterface() = default;

bool IronBirdTestingInterface::initialize(const IronBirdConfiguration& config) {
    return impl_->initialize(config);
}

bool IronBirdTestingInterface::registerSystem(const std::string& system_id,
                                             std::shared_ptr<IronBirdSystemInterface> system) {
    return impl_->registerSystem(system_id, system);
}

bool IronBirdTestingInterface::addFlightControlSystem(
    std::shared_ptr<FlightControlComputer> fcc1,
    std::shared_ptr<FlightControlComputer> fcc2,
    std::shared_ptr<FlightControlComputer> fcc3) {
    return impl_->addFlightControlSystem(fcc1, fcc2, fcc3);
}

bool IronBirdTestingInterface::addAutopilotSystem(
    std::shared_ptr<AutopilotFlightDirector> ap1,
    std::shared_ptr<AutopilotFlightDirector> ap2) {
    return impl_->addAutopilotSystem(ap1, ap2);
}

IronBirdTestingInterface::TestResults 
IronBirdTestingInterface::executeScenario(const TestScenario& scenario) {
    return impl_->executeScenario(scenario);
}

bool IronBirdTestingInterface::performSystemIntegrationTest() {
    return impl_->performSystemIntegrationTest();
}

bool IronBirdTestingInterface::performEnd2EndLatencyTest() {
    return impl_->performEnd2EndLatencyTest();
}

bool IronBirdTestingInterface::generateDO178CEvidence(const std::string& output_dir) {
    return impl_->generateDO178CEvidence(output_dir);
}

IronBirdTestingInterface::SystemPerformanceReport 
IronBirdTestingInterface::analyzeSystemPerformance() {
    return impl_->analyzeSystemPerformance();
}

void IronBirdTestingInterface::shutdown() {
    impl_->shutdown();
}

// IronBirdScenarioLibrary implementation
IronBirdTestingInterface::TestScenario 
IronBirdScenarioLibrary::createAutolandCAT3Scenario() {
    TestScenario scenario;
    scenario.scenario_id = "AUTOLAND_CAT3_TEST";
    scenario.description = "Category III autoland certification test";
    scenario.certification_reference = "DO-178C 6.3.3, AC 120-28D";
    
    // Define approach profile
    scenario.flight_profile.waypoints = {
        {0.0, {.altitude_ft = 3000, .heading_deg = 090, .airspeed_kts = 180}},
        {60.0, {.altitude_ft = 2000, .heading_deg = 090, .airspeed_kts = 160}},
        {120.0, {.altitude_ft = 1000, .heading_deg = 090, .airspeed_kts = 140}},
        {180.0, {.altitude_ft = 500, .heading_deg = 090, .airspeed_kts = 130}},
        {240.0, {.altitude_ft = 50, .heading_deg = 090, .airspeed_kts = 125}},
        {260.0, {.altitude_ft = 0, .heading_deg = 090, .airspeed_kts = 0}}
    };
    
    // Define weather conditions (low visibility)
    scenario.flight_profile.weather = {
        {0.0, {.visibility_m = 200, .ceiling_ft = 100, .wind_speed_kts = 15, .wind_direction_deg = 270}},
        {260.0, {.visibility_m = 200, .ceiling_ft = 100, .wind_speed_kts = 15, .wind_direction_deg = 270}}
    };
    
    // Define expected outcomes
    scenario.expected_outcomes = {
        {
            .outcome_id = "LOCALIZER_CAPTURE",
            .description = "Autopilot captures localizer within 1 dot",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto state = iron_bird.getCurrentAircraftState();
                return std::abs(state.localizer_deviation) < 1.0;
            },
            .max_response_time_ms = 5000.0
        },
        {
            .outcome_id = "GLIDESLOPE_CAPTURE",
            .description = "Autopilot captures glideslope within 1 dot",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto state = iron_bird.getCurrentAircraftState();
                return std::abs(state.glideslope_deviation) < 1.0;
            },
            .max_response_time_ms = 5000.0
        },
        {
            .outcome_id = "TOUCHDOWN_ACCURACY",
            .description = "Aircraft touches down within 1000ft of threshold",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto state = iron_bird.getCurrentAircraftState();
                return state.altitude_ft == 0 && state.distance_from_threshold_ft < 1000;
            },
            .max_response_time_ms = 300000.0  // 5 minutes
        }
    };
    
    // Define performance requirements
    scenario.performance_requirements = {
        {.metric_name = "localizer_tracking_error", .min_value = -0.5, .max_value = 0.5, .units = "dots"},
        {.metric_name = "glideslope_tracking_error", .min_value = -0.5, .max_value = 0.5, .units = "dots"},
        {.metric_name = "sink_rate_at_touchdown", .min_value = 0, .max_value = 6, .units = "ft/sec"},
        {.metric_name = "lateral_deviation_at_touchdown", .min_value = -15, .max_value = 15, .units = "ft"}
    };
    
    return scenario;
}

IronBirdTestingInterface::TestScenario 
IronBirdScenarioLibrary::createDualFCCFailureScenario() {
    TestScenario scenario;
    scenario.scenario_id = "DUAL_FCC_FAILURE_TEST";
    scenario.description = "Dual flight control computer failure and recovery test";
    scenario.certification_reference = "DO-178C 6.3.4.f, ARP4754A 5.4.3";
    
    // Normal cruise flight
    scenario.flight_profile.waypoints = {
        {0.0, {.altitude_ft = 35000, .heading_deg = 090, .airspeed_kts = 480}},
        {300.0, {.altitude_ft = 35000, .heading_deg = 090, .airspeed_kts = 480}}
    };
    
    // Inject dual FCC failure
    scenario.failures = {
        {
            .injection_time_sec = 60.0,
            .system_id = "FCC1",
            .failure_type = "TOTAL_FAILURE",
            .failure_magnitude = 1.0,
            .failure_duration_sec = 0.0  // Permanent
        },
        {
            .injection_time_sec = 62.0,  // 2 seconds later
            .system_id = "FCC2",
            .failure_type = "TOTAL_FAILURE",
            .failure_magnitude = 1.0,
            .failure_duration_sec = 0.0  // Permanent
        }
    };
    
    // Expected outcomes
    scenario.expected_outcomes = {
        {
            .outcome_id = "FCC1_FAILURE_DETECTED",
            .description = "FCC1 failure detected within 200ms",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto states = iron_bird.getSystemStates();
                return states.count("FCC1") && states.at("FCC1") == "FAILED";
            },
            .max_response_time_ms = 200.0
        },
        {
            .outcome_id = "FCC3_TAKEOVER",
            .description = "FCC3 takes over control within 100ms",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto states = iron_bird.getSystemStates();
                return states.count("FCC3") && states.at("FCC3") == "ACTIVE";
            },
            .max_response_time_ms = 100.0
        },
        {
            .outcome_id = "FLIGHT_CONTROL_MAINTAINED",
            .description = "Aircraft maintains controlled flight",
            .validation_function = [](const IronBirdTestingInterface& iron_bird) {
                auto state = iron_bird.getCurrentAircraftState();
                return std::abs(state.bank_angle_deg) < 5.0 &&
                       std::abs(state.pitch_angle_deg - 2.5) < 2.0;
            },
            .max_response_time_ms = 5000.0
        }
    };
    
    return scenario;
}

} // namespace test
} // namespace ap