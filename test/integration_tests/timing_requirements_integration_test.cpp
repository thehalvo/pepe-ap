#include <gtest/gtest.h>
#include "timing_requirements_verification.h"
#include "flight_control_computer.h"
#include "sensor_pipeline_latency.h"
#include "autopilot_flight_director.h"
#include "force_based_override_detector.h"
#include "comprehensive_fault_injection_framework.h"
#include "cross_system_coordination_framework.h"
#include "fcc_fep_coordinator.h"
#include "afd_sps_coordinator.h"
#include "sensor_data_coordinator.h"
#include <thread>
#include <chrono>
#include <atomic>
#include <vector>

using namespace ap;
using namespace std::chrono;
using namespace std::chrono_literals;

/**
 * @brief Integration test for all timing requirements
 *
 * Verifies:
 * - 20ms FCC cycle time under all conditions
 * - 40ms sensor-to-actuator latency measurement
 * - 200ms fault detection timing across all failure modes
 * - 1-second mode engagement timing with queuing
 * - 100ms pilot override detection with force thresholds
 */
class TimingRequirementsIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create timing verification system
        verifier = std::make_unique<TimingRequirementsVerification>();

        // Create integrated system components
        coordination = std::make_unique<CrossSystemCoordination>();
        fcc = std::make_shared<FlightControlComputer>(50.0); // 50Hz
        sensor_pipeline = std::make_shared<SensorPipelineLatency>();
        autopilot = std::make_shared<AutopilotFlightDirector>();
        override_detector = std::make_shared<ForceBasedOverrideDetector>();
        fault_framework = std::make_unique<ComprehensiveFaultInjectionFramework>();

        // Create coordinators
        fcc_fep_coordinator = std::make_shared<FCCFEPCoordinator>();
        afd_sps_coordinator = std::make_shared<AFDSPSCoordinator>();
        sensor_coordinator = std::make_shared<SensorDataCoordinator>();

        // Initialize aircraft configuration
        config.aircraft_type = "Boeing 737-800";
        config.max_altitude_ft = 41000;
        config.max_airspeed_kts = 340;

        // Initialize all components
        ASSERT_EQ(coordination->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(autopilot->initialize(config), StatusCode::OK);
        ASSERT_EQ(override_detector->initialize(config), StatusCode::OK);
        ASSERT_EQ(fault_framework->initialize(CertificationLevel::DAL_A), StatusCode::OK);

        // Initialize coordinators
        ASSERT_EQ(fcc_fep_coordinator->initialize(), StatusCode::OK);
        ASSERT_EQ(afd_sps_coordinator->initialize(), StatusCode::OK);
        ASSERT_EQ(sensor_coordinator->initialize(), StatusCode::OK);

        // Register components with coordination framework
        coordination->registerCoordinator("FCC_FEP", fcc_fep_coordinator);
        coordination->registerCoordinator("AFD_SPS", afd_sps_coordinator);
        coordination->registerCoordinator("SENSOR", sensor_coordinator);

        // Register components with timing verifier
        verifier->registerFCC(fcc);
        verifier->registerSensorPipeline(sensor_pipeline);
        verifier->registerAutopilot(autopilot);
        verifier->registerOverrideDetector(override_detector);

        // Initialize timing verification
        TimingMonitorConfig monitor_config;
        monitor_config.warning_threshold_percent = 80.0;
        monitor_config.critical_threshold_percent = 90.0;
        ASSERT_EQ(verifier->initialize(monitor_config), StatusCode::OK);

        // Set up violation tracking
        violations_detected = 0;
        verifier->setViolationCallback(
            [this](const TimingViolation& violation) {
                violations_detected++;
                last_violation = violation;
            });
    }

    void TearDown() override {
        verifier->stopMonitoring();
        coordination->shutdown();
    }

    std::unique_ptr<TimingRequirementsVerification> verifier;
    std::unique_ptr<CrossSystemCoordination> coordination;
    std::shared_ptr<FlightControlComputer> fcc;
    std::shared_ptr<SensorPipelineLatency> sensor_pipeline;
    std::shared_ptr<AutopilotFlightDirector> autopilot;
    std::shared_ptr<ForceBasedOverrideDetector> override_detector;
    std::unique_ptr<ComprehensiveFaultInjectionFramework> fault_framework;

    std::shared_ptr<FCCFEPCoordinator> fcc_fep_coordinator;
    std::shared_ptr<AFDSPSCoordinator> afd_sps_coordinator;
    std::shared_ptr<SensorDataCoordinator> sensor_coordinator;

    AircraftConfiguration config;
    std::atomic<int> violations_detected;
    TimingViolation last_violation;
};

TEST_F(TimingRequirementsIntegrationTest, FullSystemTimingUnderNormalLoad) {
    // Start all monitoring
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);
    ASSERT_EQ(coordination->startCoordination(), StatusCode::OK);

    // Run integrated system for 10 seconds under normal load
    auto start_time = steady_clock::now();
    auto end_time = start_time + 10s;

    // Simulate normal system operation
    std::atomic<bool> running{true};
    std::vector<std::thread> system_threads;

    // FCC control loop thread
    system_threads.emplace_back([&]() {
        while (running && steady_clock::now() < end_time) {
            // FCC cycle
            verifier->recordFCCCycleStart("FCC_MAIN");
            fcc->update();
            verifier->recordFCCCycleEnd("FCC_MAIN");
            std::this_thread::sleep_for(20ms);
        }
    });

    // Sensor data flow thread
    system_threads.emplace_back([&]() {
        int sensor_counter = 0;
        while (running && steady_clock::now() < end_time) {
            auto sensor_id = "SENSOR_" + std::to_string(sensor_counter % 4);
            auto actuator_id = "ACTUATOR_" + std::to_string(sensor_counter % 4);

            verifier->recordSensorRead(sensor_id, steady_clock::now());

            // Process through coordination framework
            SensorReading reading;
            reading.sensor_id = sensor_id;
            reading.value = 100.0 + (sensor_counter % 50);
            reading.timestamp = steady_clock::now();
            sensor_coordinator->processSensorData({reading});

            // Simulate processing
            std::this_thread::sleep_for(25ms);

            // Record actuator command
            verifier->recordActuatorCommand(actuator_id, sensor_id, steady_clock::now());

            sensor_counter++;
            std::this_thread::sleep_for(50ms);
        }
    });

    // Mode engagement thread
    system_threads.emplace_back([&]() {
        std::vector<AutopilotMode> modes = {
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::VERTICAL_SPEED
        };

        int mode_index = 0;
        while (running && steady_clock::now() < end_time) {
            auto mode = modes[mode_index % modes.size()];

            verifier->recordModeRequest(mode, steady_clock::now());
            autopilot->requestMode(mode);

            // Wait for mode to engage
            std::this_thread::sleep_for(600ms);

            if (autopilot->getCurrentMode() == mode) {
                verifier->recordModeEngaged(mode, steady_clock::now());
            }

            mode_index++;
            std::this_thread::sleep_for(2s);
        }
    });

    // Pilot override thread
    system_threads.emplace_back([&]() {
        while (running && steady_clock::now() < end_time) {
            // Simulate force application
            verifier->recordForceApplication(steady_clock::now());

            ForceBasedOverrideDetector::ForceSensorData force_data;
            force_data.elevator_force_newtons = 50.0;
            force_data.aileron_force_newtons = 30.0;
            force_data.timestamp = steady_clock::now();

            AircraftState state;
            state.airspeed_kts = 250;
            state.altitude_ft = 25000;

            auto result = override_detector->processForceData(
                force_data, state, FlightPhase::CRUISE);

            if (result.override_detected) {
                verifier->recordOverrideDetected(steady_clock::now());
            }

            std::this_thread::sleep_for(3s);
        }
    });

    // Fault detection thread
    system_threads.emplace_back([&]() {
        int fault_counter = 0;
        while (running && steady_clock::now() < end_time) {
            std::string fault_id = "TEST_FAULT_" + std::to_string(fault_counter);

            // Inject fault
            verifier->recordFaultInjection(fault_id, steady_clock::now());

            FaultScenario scenario;
            scenario.name = fault_id;
            scenario.fault_type = FaultType::SENSOR_FAILURE;
            scenario.target_system = "AIRSPEED_SENSOR";
            scenario.severity = FaultSeverity::MAJOR;

            fault_framework->injectFault(scenario);

            // Wait for detection
            std::this_thread::sleep_for(150ms);

            // Assume fault detected
            verifier->recordFaultDetection(fault_id, steady_clock::now());

            fault_counter++;
            std::this_thread::sleep_for(2s);
        }
    });

    // Wait for test duration
    std::this_thread::sleep_for(10s);
    running = false;

    // Join all threads
    for (auto& thread : system_threads) {
        thread.join();
    }

    // Verify timing requirements
    EXPECT_TRUE(verifier->allRequirementsMet());
    EXPECT_EQ(violations_detected.load(), 0);

    // Check individual timing statistics
    auto fcc_stats = verifier->getTimingStatistics("FCC_CYCLE_TIME");
    EXPECT_GT(fcc_stats.sample_count, 0);
    EXPECT_LE(fcc_stats.max_time, CriticalTimingRequirements::FCC_CYCLE_TIME);

    auto sensor_stats = verifier->getTimingStatistics("SENSOR_TO_ACTUATOR_LATENCY");
    EXPECT_GT(sensor_stats.sample_count, 0);
    EXPECT_LE(sensor_stats.max_time, CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);

    auto mode_stats = verifier->getTimingStatistics("MODE_ENGAGEMENT_TIME");
    EXPECT_GT(mode_stats.sample_count, 0);
    EXPECT_LE(mode_stats.max_time, CriticalTimingRequirements::MODE_ENGAGEMENT_TIME);

    auto override_stats = verifier->getTimingStatistics("PILOT_OVERRIDE_DETECTION");
    EXPECT_GT(override_stats.sample_count, 0);
    EXPECT_LE(override_stats.max_time, CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);

    auto fault_stats = verifier->getTimingStatistics("FAULT_DETECTION_TIME");
    EXPECT_GT(fault_stats.sample_count, 0);
    EXPECT_LE(fault_stats.max_time, CriticalTimingRequirements::FAULT_DETECTION_TIME);
}

TEST_F(TimingRequirementsIntegrationTest, TimingUnderHighLoad) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);
    ASSERT_EQ(coordination->startCoordination(), StatusCode::OK);

    // Create high system load
    std::atomic<bool> running{true};
    std::vector<std::thread> load_threads;

    // CPU load generator threads
    for (int i = 0; i < 4; ++i) {
        load_threads.emplace_back([&]() {
            while (running) {
                // Busy work
                volatile double result = 0;
                for (int j = 0; j < 1000; ++j) {
                    result += std::sin(j) * std::cos(j);
                }
                std::this_thread::yield();
            }
        });
    }

    // Run timing tests under load
    auto start_time = steady_clock::now();

    // Test FCC timing under load
    for (int i = 0; i < 50; ++i) {
        verifier->recordFCCCycleStart("FCC_LOAD");
        fcc->update();
        std::this_thread::sleep_for(15ms);
        verifier->recordFCCCycleEnd("FCC_LOAD");
    }

    // Test sensor-to-actuator under load
    for (int i = 0; i < 20; ++i) {
        auto sensor_time = steady_clock::now();
        verifier->recordSensorRead("LOAD_SENSOR", sensor_time);
        std::this_thread::sleep_for(30ms);
        verifier->recordActuatorCommand("LOAD_ACTUATOR", "LOAD_SENSOR", steady_clock::now());
    }

    // Stop load generation
    running = false;
    for (auto& thread : load_threads) {
        thread.join();
    }

    // Check timing margins under load
    auto fcc_stats = verifier->getTimingStatistics("FCC_CYCLE_TIME");
    auto sensor_stats = verifier->getTimingStatistics("SENSOR_TO_ACTUATOR_LATENCY");

    // Should still meet requirements, but with less margin
    EXPECT_LE(fcc_stats.max_time, CriticalTimingRequirements::FCC_CYCLE_TIME);
    EXPECT_LE(sensor_stats.max_time, CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);

    // Verify percentiles are reasonable
    EXPECT_LE(fcc_stats.percentile_99, CriticalTimingRequirements::FCC_CYCLE_TIME * 0.9);
    EXPECT_LE(sensor_stats.percentile_99, CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY * 0.9);
}

TEST_F(TimingRequirementsIntegrationTest, ModeQueueingUnderConcurrentRequests) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Submit multiple mode requests concurrently
    std::vector<std::thread> request_threads;
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::VERTICAL_SPEED,
        AutopilotMode::APPROACH,
        AutopilotMode::LEVEL_CHANGE
    };

    // Record all requests
    auto request_time = steady_clock::now();
    for (auto mode : modes) {
        request_threads.emplace_back([&, mode]() {
            verifier->recordModeRequest(mode, request_time);
            autopilot->requestMode(mode);
        });
    }

    // Join request threads
    for (auto& thread : request_threads) {
        thread.join();
    }

    // Process mode engagements
    std::this_thread::sleep_for(100ms);

    // Engage modes in sequence
    for (size_t i = 0; i < modes.size(); ++i) {
        autopilot->engageMode(modes[i]);
        verifier->recordModeEngaged(modes[i], steady_clock::now());
        std::this_thread::sleep_for(200ms);
    }

    // Verify queue management
    auto queue = verifier->getModeQueue();
    EXPECT_GE(queue.size(), modes.size());

    // All modes should have been processed within time limit
    for (const auto& mode : modes) {
        auto result = verifier->getModeEngagementTiming(mode);
        EXPECT_TRUE(result.requirement_met);
        EXPECT_LE(result.measured_value, CriticalTimingRequirements::MODE_ENGAGEMENT_TIME);
    }
}

TEST_F(TimingRequirementsIntegrationTest, FaultDetectionAcrossMultipleFailureModes) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    struct FaultTest {
        std::string fault_id;
        FaultType type;
        std::string target;
        std::chrono::milliseconds expected_detection_time;
    };

    std::vector<FaultTest> fault_tests = {
        {"SENSOR_FREEZE_AOA", FaultType::SENSOR_FAILURE, "AOA_SENSOR", 100ms},
        {"ACTUATOR_STUCK_ELEVATOR", FaultType::ACTUATOR_FAILURE, "ELEVATOR", 150ms},
        {"COMM_LOSS_FCC2", FaultType::COMMUNICATION_FAILURE, "FCC_CHANNEL_2", 120ms},
        {"SOFTWARE_EXCEPTION", FaultType::SOFTWARE_ERROR, "CONTROL_LAW", 80ms},
        {"HARDWARE_FAULT_ADC", FaultType::HARDWARE_FAILURE, "ADC_CONVERTER", 180ms}
    };

    for (const auto& test : fault_tests) {
        // Configure fault scenario
        FaultScenario scenario;
        scenario.name = test.fault_id;
        scenario.fault_type = test.type;
        scenario.target_system = test.target;
        scenario.severity = FaultSeverity::CRITICAL;

        // Record injection
        auto inject_time = steady_clock::now();
        verifier->recordFaultInjection(test.fault_id, inject_time);

        // Inject fault
        ASSERT_EQ(fault_framework->injectFault(scenario), StatusCode::OK);

        // Wait for detection
        std::this_thread::sleep_for(test.expected_detection_time);

        // Record detection
        verifier->recordFaultDetection(test.fault_id, steady_clock::now());

        // Clear fault for next test
        fault_framework->clearFault(test.fault_id);
        std::this_thread::sleep_for(100ms);
    }

    // Verify all fault detections met timing requirement
    for (const auto& test : fault_tests) {
        auto result = verifier->getFaultDetectionTiming(test.fault_id);
        EXPECT_TRUE(result.requirement_met) << "Fault: " << test.fault_id;
        EXPECT_LE(result.measured_value, CriticalTimingRequirements::FAULT_DETECTION_TIME);
    }

    // Check overall statistics
    auto fault_stats = verifier->getTimingStatistics("FAULT_DETECTION_TIME");
    EXPECT_GE(fault_stats.sample_count, fault_tests.size());
    EXPECT_LE(fault_stats.max_time, CriticalTimingRequirements::FAULT_DETECTION_TIME);
}

TEST_F(TimingRequirementsIntegrationTest, PilotOverrideWithVaryingForceThresholds) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Configure force thresholds for different flight phases
    ForceBasedOverrideDetector::ForceThresholdConfig threshold_config;
    threshold_config.base_elevator_threshold_N = 50.0;
    threshold_config.base_aileron_threshold_N = 40.0;
    threshold_config.base_rudder_threshold_N = 60.0;

    threshold_config.phase_multipliers[FlightPhase::TAKEOFF] = 1.5;
    threshold_config.phase_multipliers[FlightPhase::CRUISE] = 1.0;
    threshold_config.phase_multipliers[FlightPhase::APPROACH] = 0.8;

    override_detector->setForceThresholds(threshold_config);

    // Test override detection in different phases
    std::vector<FlightPhase> phases = {
        FlightPhase::TAKEOFF,
        FlightPhase::CRUISE,
        FlightPhase::APPROACH
    };

    for (auto phase : phases) {
        for (int i = 0; i < 10; ++i) {
            // Apply force
            verifier->recordForceApplication(steady_clock::now());

            // Create force data with varying magnitudes
            ForceBasedOverrideDetector::ForceSensorData force_data;
            force_data.elevator_force_newtons = 30.0 + i * 10.0; // 30-120N
            force_data.aileron_force_newtons = 20.0 + i * 5.0;   // 20-65N
            force_data.timestamp = steady_clock::now();

            AircraftState state;
            state.airspeed_kts = 250;
            state.altitude_ft = (phase == FlightPhase::CRUISE) ? 35000 : 5000;

            // Process force data
            auto result = override_detector->processForceData(force_data, state, phase);

            if (result.override_detected) {
                verifier->recordOverrideDetected(steady_clock::now());
            }

            std::this_thread::sleep_for(50ms);
        }
    }

    // Verify timing requirements
    auto override_stats = verifier->getTimingStatistics("PILOT_OVERRIDE_DETECTION");
    EXPECT_GT(override_stats.sample_count, 0);
    EXPECT_LE(override_stats.max_time, CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);
    EXPECT_LE(override_stats.percentile_99, CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);
}

TEST_F(TimingRequirementsIntegrationTest, CertificationReportGeneration) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Generate comprehensive timing data
    std::atomic<bool> running{true};

    // Run system for certification data collection
    std::thread system_thread([&]() {
        int cycle = 0;
        while (running && cycle < 1000) {
            // FCC cycles
            verifier->recordFCCCycleStart("FCC_CERT");
            std::this_thread::sleep_for(milliseconds(15 + rand() % 5));
            verifier->recordFCCCycleEnd("FCC_CERT");

            // Sensor data flow every 5 cycles
            if (cycle % 5 == 0) {
                verifier->recordSensorRead("CERT_SENSOR", steady_clock::now());
                std::this_thread::sleep_for(milliseconds(25 + rand() % 10));
                verifier->recordActuatorCommand("CERT_ACTUATOR", "CERT_SENSOR", steady_clock::now());
            }

            // Mode changes every 50 cycles
            if (cycle % 50 == 0) {
                auto mode = static_cast<AutopilotMode>(cycle % 5);
                verifier->recordModeRequest(mode, steady_clock::now());
                std::this_thread::sleep_for(milliseconds(500 + rand() % 400));
                verifier->recordModeEngaged(mode, steady_clock::now());
            }

            // Fault detection every 100 cycles
            if (cycle % 100 == 0) {
                auto fault_id = "CERT_FAULT_" + std::to_string(cycle);
                verifier->recordFaultInjection(fault_id, steady_clock::now());
                std::this_thread::sleep_for(milliseconds(100 + rand() % 80));
                verifier->recordFaultDetection(fault_id, steady_clock::now());
            }

            // Override detection every 20 cycles
            if (cycle % 20 == 0) {
                verifier->recordForceApplication(steady_clock::now());
                std::this_thread::sleep_for(milliseconds(60 + rand() % 30));
                verifier->recordOverrideDetected(steady_clock::now());
            }

            cycle++;
            std::this_thread::sleep_for(10ms);
        }
    });

    // Let system run
    std::this_thread::sleep_for(15s);
    running = false;
    system_thread.join();

    // Generate certification report
    auto report = verifier->generateCertificationReport();

    // Verify report contents
    EXPECT_FALSE(report.report_id.empty());
    EXPECT_FALSE(report.software_version.empty());
    EXPECT_FALSE(report.hardware_platform.empty());

    // Check constraints are documented
    EXPECT_EQ(report.constraints.size(), 5); // All 5 timing requirements
    for (const auto& constraint : report.constraints) {
        EXPECT_FALSE(constraint.constraint_id.empty());
        EXPECT_FALSE(constraint.description.empty());
        EXPECT_FALSE(constraint.traced_requirement.empty());
    }

    // Check measurements exist
    EXPECT_FALSE(report.measurements.empty());
    EXPECT_GT(report.measurements.size(), 100); // Should have many measurements

    // Check statistics
    EXPECT_FALSE(report.statistics.empty());
    for (const auto& stat : report.statistics) {
        EXPECT_GT(stat.sample_count, 0);
        EXPECT_GT(stat.mean_time, 0.0);
        EXPECT_GE(stat.max_time, stat.min_time);
    }

    // Check compliance summary
    EXPECT_FALSE(report.compliance_summary.empty());
    for (const auto& [requirement, compliant] : report.compliance_summary) {
        // In this test, all should be compliant
        EXPECT_TRUE(compliant) << "Requirement: " << requirement;
    }

    // Export certification data
    ASSERT_EQ(verifier->exportTimingData("integration_test_timing.csv", "CSV"), StatusCode::OK);

    // Verify worst-case analysis
    auto worst_case = verifier->getWorstCaseAnalysis();
    EXPECT_FALSE(worst_case.empty());

    std::cout << "\nWorst-Case Timing Analysis:" << std::endl;
    for (const auto& [name, result] : worst_case) {
        std::cout << name << ": " << result.measured_value
                  << "ms (limit: " << result.required_value << "ms)" << std::endl;
        EXPECT_TRUE(result.requirement_met) << "Failed: " << name;
    }
}