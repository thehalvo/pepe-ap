#include <iostream>
#include <memory>
#include <vector>
#include <thread>
#include <chrono>
#include "hil_test_framework.h"
#include "hil_test_executor.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include "aircraft_dynamics_model.h"
#include "wcet_analysis_tools.h"

using namespace ap;
using namespace ap::test;

/**
 * @brief DO-178C HIL Certification Test Suite
 * 
 * This example demonstrates a complete HIL test suite that validates:
 * 1. FCC timing requirements (20ms cycle time, DAL A)
 * 2. Sensor fault detection (200ms detection time, DAL B)
 * 3. FEP response timing (200ms intervention, DAL A)
 * 4. Stall protection timing (100ms shaker, 1s pusher, DAL A)
 * 5. Mode transition timing (1s completion, DAL B)
 * 6. CPU utilization limits (70% maximum)
 */

class CertificationTestSuite {
public:
    CertificationTestSuite() {
        setupTestEnvironment();
    }
    
    void runCompleteTestSuite() {
        std::cout << "=== DO-178C HIL Certification Test Suite ===\n";
        std::cout << "Test Date: " << getCurrentTimestamp() << "\n\n";
        
        // Initialize HIL framework and executor
        auto hil_framework = std::make_shared<HILTestFramework>();
        HILTestExecutor executor;
        
        // Configure real-time execution for certification tests
        HILTestExecutor::RTExecutionConfig rt_config;
        rt_config.enable_real_time_priority = true;
        rt_config.rt_priority_level = 90;
        rt_config.enable_cpu_affinity = true;
        rt_config.cpu_core = 2;  // Dedicate CPU core 2 for tests
        rt_config.enable_memory_locking = true;
        rt_config.memory_pool_size_mb = 512;
        rt_config.enable_wcet_monitoring = true;
        executor.configureRTExecution(rt_config);
        
        // Configure WCET monitoring
        HILTestExecutor::WCETMonitoringConfig wcet_config;
        wcet_config.enable_online_monitoring = true;
        wcet_config.enable_violation_recording = true;
        wcet_config.function_wcet_limits_ns = {
            {"FlightControlComputer::executeControlLaw", 15'000'000},  // 15ms limit
            {"DataFusionManager::fuseData", 40'000'000},              // 40ms limit
            {"FlightEnvelopeProtection::checkLimits", 50'000'000},    // 50ms limit
            {"StallProtectionSystem::detectStall", 20'000'000}        // 20ms limit
        };
        executor.configureWCETMonitoring(wcet_config);
        
        // Add hardware interfaces
        executor.addHardwareInterface("ARINC429_1", {
            HILTestExecutor::HardwareInterfaceConfig::InterfaceType::ARINC429,
            "/dev/arinc429_0",
            {{"channel", "1"}, {"speed", "high"}},
            1.0,  // 1ms max latency
            true  // Enable error injection
        });
        
        // Initialize system components
        initializeSystemComponents(hil_framework);
        
        // Run certification test scenarios
        std::map<std::string, HILTestExecutor::ExecutionStatistics> results;
        
        // Test 1: FCC Latency Validation
        std::cout << "\n[TEST 1] FCC Latency Validation\n";
        results["FCC_Latency"] = runFCCLatencyTest(executor, hil_framework);
        
        // Test 2: Sensor Fault Detection
        std::cout << "\n[TEST 2] Sensor Fault Detection\n";
        results["Sensor_Fault"] = runSensorFaultTest(executor, hil_framework);
        
        // Test 3: Envelope Protection Response
        std::cout << "\n[TEST 3] Flight Envelope Protection\n";
        results["FEP_Response"] = runFEPResponseTest(executor, hil_framework);
        
        // Test 4: Stall Protection Timing
        std::cout << "\n[TEST 4] Stall Protection Timing\n";
        results["Stall_Protection"] = runStallProtectionTest(executor, hil_framework);
        
        // Test 5: Mode Transition Timing
        std::cout << "\n[TEST 5] Mode Transition Timing\n";
        results["Mode_Transition"] = runModeTransitionTest(executor, hil_framework);
        
        // Test 6: CPU Utilization Stress Test
        std::cout << "\n[TEST 6] CPU Utilization Validation\n";
        results["CPU_Utilization"] = runCPUStressTest(executor, hil_framework);
        
        // Generate certification reports
        generateCertificationReports(results);
        
        // Display summary
        displayTestSummary(results);
    }
    
private:
    void setupTestEnvironment() {
        // Create test output directories
        system("mkdir -p hil_certification_results");
        system("mkdir -p hil_certification_results/logs");
        system("mkdir -p hil_certification_results/reports");
        system("mkdir -p hil_certification_results/wcet_evidence");
    }
    
    void initializeSystemComponents(std::shared_ptr<HILTestFramework> framework) {
        // Create aircraft dynamics model
        auto aircraft = std::make_shared<AircraftDynamicsModel>();
        aircraft->setAircraftType(AircraftDynamicsModel::AircraftType::TRANSPORT);
        aircraft->setInitialConditions({
            10000.0,  // altitude
            250.0,    // airspeed
            0.0,      // heading
            0.0,      // pitch
            0.0       // roll
        });
        framework->setAircraftDynamicsModel(aircraft);
        
        // Create and add FCCs (triple redundancy)
        for (int i = 0; i < 3; i++) {
            auto fcc = std::make_shared<FlightControlComputer>();
            fcc->setChannelId(i);
            framework->addFlightControlComputer(fcc);
        }
        
        // Create and add AFD
        auto afd = std::make_shared<AutopilotFlightDirector>();
        framework->addAutopilotFlightDirector(afd);
        
        // Create and add FEP
        auto fep = std::make_shared<FlightEnvelopeProtection>();
        framework->addFlightEnvelopeProtection(fep);
        
        // Create and add SPS
        auto sps = std::make_shared<StallProtectionSystem>();
        framework->addStallProtectionSystem(sps);
        
        // Create and add data fusion
        auto dfm = std::make_shared<DataFusionManager>();
        framework->addDataFusionManager(dfm);
        
        // Add redundant sensors
        std::vector<std::shared_ptr<AirDataSensor>> air_sensors;
        std::vector<std::shared_ptr<InertialSensor>> inertial_sensors;
        
        for (int i = 0; i < 3; i++) {
            auto air_sensor = std::make_shared<SimulatedAirDataSensor>();
            auto inertial_sensor = std::make_shared<SimulatedInertialSensor>();
            
            air_sensors.push_back(air_sensor);
            inertial_sensors.push_back(inertial_sensor);
        }
        
        framework->addAirDataSensors(air_sensors);
        framework->addInertialSensors(inertial_sensors);
    }
    
    HILTestExecutor::ExecutionStatistics runFCCLatencyTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "FCC_Latency_Validation";
        scenario.description = "Validate FCC meets 20ms execution requirement under all conditions";
        
        // Configure for high-frequency testing
        scenario.config.update_frequency_hz = 50.0;  // 20ms period
        scenario.config.max_test_duration_sec = 300.0;  // 5 minute test
        scenario.config.enable_timing_validation = true;
        scenario.config.max_fcc_execution_time_ms = 20.0;
        scenario.config.max_loop_latency_ms = 25.0;  // Some margin for system overhead
        
        scenario.setup_function = [this]() {
            // Test under various flight conditions
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::seconds(30));
                std::cout << "  - Injecting turbulence...\n";
                injectTurbulence(2.0);  // Moderate turbulence
                
                std::this_thread::sleep_for(std::chrono::seconds(60));
                std::cout << "  - Simulating rapid maneuvering...\n";
                performRapidManeuvers();
                
                std::this_thread::sleep_for(std::chrono::seconds(90));
                std::cout << "  - Maximum control surface deflections...\n";
                performMaxControlDeflections();
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            // Strict timing validation
            bool timing_ok = results.max_fcc_execution_time_ms < 20.0;
            bool violations_ok = results.fcc_timing_violations == 0;
            bool latency_ok = results.max_loop_latency_ms < 25.0;
            
            results.test_passed = timing_ok && violations_ok && latency_ok;
            
            if (!results.test_passed) {
                results.error_messages.push_back(
                    "FCC timing requirement violation: max=" + 
                    std::to_string(results.max_fcc_execution_time_ms) + "ms");
            }
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    HILTestExecutor::ExecutionStatistics runSensorFaultTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "Sensor_Fault_Detection";
        scenario.description = "Validate sensor fault detection within 200ms";
        
        scenario.config.update_frequency_hz = 50.0;
        scenario.config.max_test_duration_sec = 180.0;
        scenario.config.enable_fault_injection = true;
        scenario.config.max_fault_detection_time_ms = 200.0;
        scenario.config.validate_performance_requirements = true;
        
        scenario.setup_function = [framework]() {
            // Schedule various sensor faults
            std::thread([framework]() {
                std::this_thread::sleep_for(std::chrono::seconds(20));
                std::cout << "  - Injecting pitot tube blockage...\n";
                framework->injectSensorFault("airspeed", "frozen_value");
                
                std::this_thread::sleep_for(std::chrono::seconds(40));
                std::cout << "  - Injecting GPS signal loss...\n";
                framework->injectSensorFault("gps", "no_signal");
                
                std::this_thread::sleep_for(std::chrono::seconds(60));
                std::cout << "  - Injecting IMU drift...\n";
                framework->injectSensorFault("imu", "drift");
                
                std::this_thread::sleep_for(std::chrono::seconds(80));
                std::cout << "  - Injecting AoA sensor discrepancy...\n";
                framework->injectSensorFault("aoa", "discrepancy");
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            bool detection_ok = results.sensor_faults_detected == results.sensor_faults_injected;
            bool timing_ok = results.fault_detection_time_ms < 200.0;
            
            results.test_passed = detection_ok && timing_ok;
            
            if (!detection_ok) {
                results.error_messages.push_back(
                    "Missed sensor faults: detected=" + 
                    std::to_string(results.sensor_faults_detected) +
                    " injected=" + std::to_string(results.sensor_faults_injected));
            }
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    HILTestExecutor::ExecutionStatistics runFEPResponseTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "Flight_Envelope_Protection_Response";
        scenario.description = "Validate FEP responds within 200ms of envelope exceedance";
        
        scenario.config.update_frequency_hz = 50.0;
        scenario.config.max_test_duration_sec = 240.0;
        scenario.config.max_fep_response_time_ms = 200.0;
        scenario.config.validate_do178c_requirements = true;
        
        scenario.setup_function = [this]() {
            // Test various envelope exceedances
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::seconds(20));
                std::cout << "  - Testing overspeed protection...\n";
                triggerOverspeed();
                
                std::this_thread::sleep_for(std::chrono::seconds(50));
                std::cout << "  - Testing bank angle protection...\n";
                triggerExcessiveBankAngle();
                
                std::this_thread::sleep_for(std::chrono::seconds(80));
                std::cout << "  - Testing pitch limit protection...\n";
                triggerPitchLimitExceedance();
                
                std::this_thread::sleep_for(std::chrono::seconds(110));
                std::cout << "  - Testing low speed protection...\n";
                triggerLowSpeedCondition();
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            bool response_ok = results.envelope_protection_triggered;
            bool timing_ok = results.max_fep_response_time_ms < 200.0;
            bool intervention_ok = results.safety_intervention_count >= 4;
            
            results.test_passed = response_ok && timing_ok && intervention_ok;
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    HILTestExecutor::ExecutionStatistics runStallProtectionTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "Stall_Protection_Timing";
        scenario.description = "Validate stall protection activation timing";
        
        scenario.config.update_frequency_hz = 50.0;
        scenario.config.max_test_duration_sec = 180.0;
        scenario.config.max_sps_shaker_response_ms = 100.0;
        scenario.config.max_sps_pusher_response_ms = 1000.0;
        
        scenario.setup_function = [this]() {
            // Create approach to stall conditions
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::seconds(20));
                std::cout << "  - Initiating approach to stall...\n";
                initiateStallApproach();
                
                std::this_thread::sleep_for(std::chrono::seconds(60));
                std::cout << "  - Testing accelerated stall...\n";
                initiateAcceleratedStall();
                
                std::this_thread::sleep_for(std::chrono::seconds(100));
                std::cout << "  - Testing turning stall...\n";
                initiateTurningStall();
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            bool shaker_timing_ok = results.max_sps_response_time_ms < 100.0;
            bool protection_activated = results.stall_protection_triggered;
            
            results.test_passed = shaker_timing_ok && protection_activated;
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    HILTestExecutor::ExecutionStatistics runModeTransitionTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "Mode_Transition_Timing";
        scenario.description = "Validate autopilot mode transitions complete within 1 second";
        
        scenario.config.update_frequency_hz = 50.0;
        scenario.config.max_test_duration_sec = 300.0;
        scenario.config.max_mode_transition_time_ms = 1000.0;
        
        scenario.setup_function = [this]() {
            // Test various mode transitions
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::seconds(10));
                std::cout << "  - ALT HOLD → VS mode...\n";
                requestModeChange("VS", 1000.0);  // 1000 fpm climb
                
                std::this_thread::sleep_for(std::chrono::seconds(30));
                std::cout << "  - HDG SEL → NAV mode...\n";
                requestModeChange("NAV", 0.0);
                
                std::this_thread::sleep_for(std::chrono::seconds(60));
                std::cout << "  - VNAV → ILS mode...\n";
                requestModeChange("ILS", 0.0);
                
                std::this_thread::sleep_for(std::chrono::seconds(90));
                std::cout << "  - APP → GA mode...\n";
                requestModeChange("GA", 0.0);
                
                std::this_thread::sleep_for(std::chrono::seconds(120));
                std::cout << "  - Manual → CMD mode...\n";
                requestModeChange("CMD", 0.0);
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            bool timing_ok = results.max_mode_transition_time_ms < 1000.0;
            bool violations_ok = results.mode_transition_violations == 0;
            
            results.test_passed = timing_ok && violations_ok;
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    HILTestExecutor::ExecutionStatistics runCPUStressTest(
        HILTestExecutor& executor,
        std::shared_ptr<HILTestFramework> framework) {
        
        HILTestScenario scenario;
        scenario.name = "CPU_Utilization_Stress_Test";
        scenario.description = "Validate CPU utilization remains below 70% under stress";
        
        scenario.config.update_frequency_hz = 50.0;
        scenario.config.max_test_duration_sec = 600.0;  // 10 minute stress test
        scenario.config.enable_cpu_monitoring = true;
        scenario.config.max_cpu_utilization_percent = 70.0;
        
        scenario.setup_function = [this]() {
            // Create high CPU load conditions
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::seconds(30));
                std::cout << "  - Enabling all autopilot modes...\n";
                enableAllModes();
                
                std::this_thread::sleep_for(std::chrono::seconds(60));
                std::cout << "  - Maximum sensor update rate...\n";
                setMaxSensorRate();
                
                std::this_thread::sleep_for(std::chrono::seconds(120));
                std::cout << "  - Continuous fault monitoring...\n";
                enableContinuousFaultInjection();
                
                std::this_thread::sleep_for(std::chrono::seconds(180));
                std::cout << "  - Complex flight path following...\n";
                loadComplexFlightPath();
            }).detach();
        };
        
        scenario.validation_function = [](HILTestResults& results) {
            bool cpu_ok = results.max_cpu_utilization_percent < 70.0;
            bool avg_cpu_ok = results.avg_cpu_utilization_percent < 60.0;
            bool violations_ok = results.cpu_utilization_violations == 0;
            
            results.test_passed = cpu_ok && avg_cpu_ok && violations_ok;
            
            if (!results.test_passed) {
                results.error_messages.push_back(
                    "CPU utilization exceeded limit: max=" + 
                    std::to_string(results.max_cpu_utilization_percent) + "%");
            }
        };
        
        return executor.executeTest(framework.get(), scenario);
    }
    
    void generateCertificationReports(
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& results) {
        
        std::cout << "\nGenerating certification reports...\n";
        
        // Generate DO-178C evidence package
        HILPerformanceAnalyzer::generateDO178CEvidence(
            results, "hil_certification_results/reports");
        
        // Generate individual test reports
        for (const auto& [test_name, stats] : results) {
            std::string filename = "hil_certification_results/reports/" + 
                                  test_name + "_detailed_report.txt";
            generateDetailedTestReport(test_name, stats, filename);
        }
        
        // Generate WCET analysis summary
        generateWCETSummary(results, "hil_certification_results/wcet_evidence/wcet_summary.txt");
        
        // Generate traceability matrix
        generateTraceabilityMatrix(results, "hil_certification_results/reports/rtm_timing.csv");
    }
    
    void displayTestSummary(
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& results) {
        
        std::cout << "\n========================================\n";
        std::cout << "Certification Test Suite Summary\n";
        std::cout << "========================================\n\n";
        
        int passed = 0;
        int failed = 0;
        
        for (const auto& [test_name, stats] : results) {
            bool test_passed = HILPerformanceAnalyzer::validateCertificationRequirements(stats);
            
            std::cout << std::left << std::setw(30) << test_name << ": ";
            if (test_passed) {
                std::cout << "PASS\n";
                passed++;
            } else {
                std::cout << "FAIL\n";
                failed++;
            }
            
            std::cout << "  - Cycles executed: " << stats.total_cycles_executed << "\n";
            std::cout << "  - Max cycle time: " << stats.max_cycle_time_ms << " ms\n";
            std::cout << "  - CPU utilization: " << stats.cpu_utilization_percent << "%\n";
            std::cout << "  - WCET violations: " << getTotalViolations(stats) << "\n\n";
        }
        
        std::cout << "========================================\n";
        std::cout << "Total Tests: " << (passed + failed) << "\n";
        std::cout << "Passed: " << passed << "\n";
        std::cout << "Failed: " << failed << "\n";
        std::cout << "========================================\n";
        
        if (failed == 0) {
            std::cout << "\n✓ All certification tests PASSED!\n";
            std::cout << "  System meets DO-178C timing requirements.\n";
        } else {
            std::cout << "\n✗ Certification tests FAILED!\n";
            std::cout << "  Review failed tests and address violations.\n";
        }
    }
    
    // Helper methods for test scenarios
    void injectTurbulence(double intensity) {
        // Simulate atmospheric turbulence
    }
    
    void performRapidManeuvers() {
        // Execute rapid control inputs
    }
    
    void performMaxControlDeflections() {
        // Test maximum control surface deflections
    }
    
    void triggerOverspeed() {
        // Simulate overspeed condition
    }
    
    void triggerExcessiveBankAngle() {
        // Create excessive bank angle
    }
    
    void triggerPitchLimitExceedance() {
        // Exceed pitch limits
    }
    
    void triggerLowSpeedCondition() {
        // Create low speed condition
    }
    
    void initiateStallApproach() {
        // Gradually approach stall
    }
    
    void initiateAcceleratedStall() {
        // Create accelerated stall condition
    }
    
    void initiateTurningStall() {
        // Create turning stall condition
    }
    
    void requestModeChange(const std::string& mode, double parameter) {
        // Request autopilot mode change
    }
    
    void enableAllModes() {
        // Enable all autopilot modes simultaneously
    }
    
    void setMaxSensorRate() {
        // Set sensors to maximum update rate
    }
    
    void enableContinuousFaultInjection() {
        // Enable random fault injection
    }
    
    void loadComplexFlightPath() {
        // Load complex waypoint sequence
    }
    
    void generateDetailedTestReport(const std::string& test_name,
                                   const HILTestExecutor::ExecutionStatistics& stats,
                                   const std::string& filename) {
        std::ofstream report(filename);
        report << "Detailed Test Report: " << test_name << "\n";
        report << "Generated: " << getCurrentTimestamp() << "\n\n";
        // Write detailed statistics...
        report.close();
    }
    
    void generateWCETSummary(const std::map<std::string, HILTestExecutor::ExecutionStatistics>& results,
                            const std::string& filename) {
        std::ofstream report(filename);
        report << "WCET Analysis Summary\n\n";
        // Write WCET analysis results...
        report.close();
    }
    
    void generateTraceabilityMatrix(const std::map<std::string, HILTestExecutor::ExecutionStatistics>& results,
                                   const std::string& filename) {
        std::ofstream csv(filename);
        csv << "Requirement,Test,Result,Evidence\n";
        // Write traceability data...
        csv.close();
    }
    
    int getTotalViolations(const HILTestExecutor::ExecutionStatistics& stats) {
        int total = 0;
        for (const auto& [func, count] : stats.wcet_violation_counts) {
            total += count;
        }
        return total;
    }
    
    std::string getCurrentTimestamp() {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
        return ss.str();
    }
};

// Main entry point
int main(int argc, char* argv[]) {
    try {
        std::cout << "DO-178C HIL Certification Test Suite\n";
        std::cout << "===================================\n\n";
        
        // Check for admin/RT privileges
        if (geteuid() != 0) {
            std::cout << "Warning: Running without root privileges.\n";
            std::cout << "Real-time features may be limited.\n\n";
        }
        
        // Create and run test suite
        CertificationTestSuite suite;
        suite.runCompleteTestSuite();
        
        return 0;
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}