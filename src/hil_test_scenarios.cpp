#include "hil_test_framework.h"
#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include <iostream>
#include <cmath>
#include <atomic>

namespace ap {
namespace test {

// Implementation of built-in HIL test scenarios

HILTestScenario HILTestFramework::createFCCLatencyScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_FCC_03_001";
    scenario.name = "FCC Latency Test";
    scenario.description = "Validate FCC execution time meets DO-178C DAL A/B requirements (< 20ms)";
    scenario.requirement_ids = {"VR-FCC-03", "PR-FCC-01", "CR-PT-03"};
    scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.config.test_name = "fcc_latency_test";
    scenario.config.max_test_duration_sec = 30.0;
    scenario.config.max_loop_latency_ms = 20.0;
    
    scenario.setup_function = [this]() {
        // Configure for normal flight conditions
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_air) {
                MockHardwareFactory::configureForNormalFlight(mock_air, 
                    std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                    nullptr);
            }
        }
        
        // Set autopilot commands for active control
        current_autopilot_commands_.autopilot_engaged = true;
        current_autopilot_commands_.selected_altitude = 20000.0;
        current_autopilot_commands_.selected_heading = 90.0;
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "FCC Latency Test - Normal flight configuration");
        }
    };
    
    scenario.completion_criteria = []() {
        // Test completes after fixed duration
        return false; // Will timeout after max_test_duration_sec
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        // Validate FCC timing requirement (DO-178C DAL A/B: < 20ms)
        if (results.max_fcc_execution_time_ms > 20.0) {
            results.test_passed = false;
            results.error_messages.push_back(
                "FCC execution time violated DO-178C requirement: " + 
                std::to_string(results.max_fcc_execution_time_ms) + "ms > 20ms");
        }
        
        // Validate consistency - should have steady execution times
        if (results.max_fcc_execution_time_ms > results.avg_fcc_execution_time_ms * 3.0) {
            results.warning_messages.push_back(
                "FCC execution time shows high variability - max: " + 
                std::to_string(results.max_fcc_execution_time_ms) + "ms, avg: " +
                std::to_string(results.avg_fcc_execution_time_ms) + "ms");
        }
    };
    
    return scenario;
}

HILTestScenario HILTestFramework::createSensorFaultDetectionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_SIF_01_001";
    scenario.name = "Sensor Fault Detection Test";
    scenario.description = "Validate sensor fault detection within 200ms requirement (FCC-1.3.3)";
    scenario.requirement_ids = {"VR-SIF-01", "PR-SIF-05", "SR-SIF-06", "SR-SIF-07"};
    scenario.config = HILTestUtils::createFaultInjectionTestConfig();
    scenario.config.test_name = "sensor_fault_detection_test";
    scenario.config.max_test_duration_sec = 30.0;
    
    struct FaultDetectionState {
        std::atomic<bool> fault_injected{false};
        std::chrono::high_resolution_clock::time_point fault_injection_time;
        std::thread worker;
    };
    auto state = std::make_shared<FaultDetectionState>();
    
    scenario.setup_function = [this, state]() {
        // Start with normal flight configuration
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_air) {
                MockHardwareFactory::configureForNormalFlight(mock_air, 
                    std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                    nullptr);
            }
        }
        
        // Schedule fault injection after 5 seconds
        state->worker = std::thread([this, state]() {
            std::this_thread::sleep_for(std::chrono::seconds(5));
            state->fault_injection_time = std::chrono::high_resolution_clock::now();
            injectSensorFault("air_data", "failure");
            state->fault_injected.store(true);
            
            if (data_logger_) {
                data_logger_->logEvent("FAULT_INJECTION", "Air data sensor failure injected");
            }
        });
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "Sensor Fault Detection Test - Normal flight, fault scheduled");
        }
    };
    
    scenario.completion_criteria = [state]() {
        if (!state->fault_injected.load()) {
            return false;
        }
        const auto elapsed = std::chrono::duration<double>(
            std::chrono::high_resolution_clock::now() - state->fault_injection_time);
        return elapsed.count() >= 0.25;
    };
    
    scenario.validation_function = [state](HILTestResults& results) {
        if (state->worker.joinable()) {
            state->worker.join();
        }

        if (!state->fault_injected.load()) {
            results.test_passed = false;
            results.error_messages.push_back("Fault injection did not occur during test");
            return;
        }
        
        const bool fault_exercised = results.sensor_faults_injected > 0;
        const bool all_faults_detected =
            results.sensor_faults_detected == results.sensor_faults_injected;
        const bool detection_timed = results.fault_detection_time_ms > 0.0 &&
                                     results.fault_detection_time_ms <= 200.0;
        if (!fault_exercised || !all_faults_detected || !detection_timed) {
            results.test_passed = false;
            results.error_messages.push_back("Sensor fault detection evidence was incomplete");
        }
    };
    
    return scenario;
}

HILTestScenario HILTestFramework::createEnvelopeProtectionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_FEP_01_001";
    scenario.name = "Flight Envelope Protection Test";
    scenario.description = "Validate FEP intervention timing (< 200ms) during overspeed and approach-to-stall";
    scenario.requirement_ids = {"VR-FEP-01", "PR-FEP-01", "FR-FEP-05"};
    scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.config.test_name = "envelope_protection_test";
    scenario.config.max_test_duration_sec = 45.0;
    
    struct EnvelopeProtectionState {
        std::atomic<int> phase{0};
        std::thread worker;
    };
    auto state = std::make_shared<EnvelopeProtectionState>();
    
    scenario.setup_function = [this, state]() {
        // Start with normal flight
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_air) {
                MockHardwareFactory::configureForNormalFlight(mock_air, 
                    std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                    nullptr);
                
                // Set up dynamic speed increase for overspeed test
                mock_air->setDynamicParameter("indicated_airspeed", 
                    [state](double current, double elapsed_sec) {
                        if (state->phase.load() == 1) {
                            return current + (elapsed_sec * 5.0); // Increase 5 kts/sec
                        }
                        return current;
                    });
                
                // Set up dynamic AoA increase for stall test
                mock_air->setDynamicParameter("angle_of_attack", 
                    [state](double current, double elapsed_sec) {
                        if (state->phase.load() == 2) {
                            return current + (elapsed_sec * 1.0); // Increase 1 deg/sec
                        }
                        return current;
                    });
            }
        }
        
        state->phase.store(0);
        
        // Schedule phase transitions
        state->worker = std::thread([this, state]() {
            // Normal flight for 10 seconds
            std::this_thread::sleep_for(std::chrono::seconds(10));
            
            state->phase.store(1);
            
            if (data_logger_) {
                data_logger_->logEvent("PHASE_CHANGE", "Entering overspeed test phase");
            }
            
            // Overspeed test for 15 seconds
            std::this_thread::sleep_for(std::chrono::seconds(15));
            
            // Reset to normal before stall test
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    mock_air->setIndividualValue("indicated_airspeed", 150.0); // Low speed
                    mock_air->setIndividualValue("angle_of_attack", 8.0);      // Normal AoA
                }
            }
            
            std::this_thread::sleep_for(std::chrono::seconds(5)); // Stabilize
            
            state->phase.store(2);
            
            if (data_logger_) {
                data_logger_->logEvent("PHASE_CHANGE", "Entering stall test phase");
            }
        });
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "Envelope Protection Test - Multi-phase scenario");
        }
    };
    
    scenario.completion_criteria = []() {
        // Test completes after fixed duration
        return false; // Will timeout after max_test_duration_sec
    };
    
    scenario.validation_function = [state](HILTestResults& results) {
        if (state->worker.joinable()) {
            state->worker.join();
        }
        // Validate that envelope protection was triggered
        if (!results.envelope_protection_triggered) {
            results.test_passed = false;
            results.error_messages.push_back("Flight envelope protection was not triggered during test");
        }
        
        // Validate response timing (< 200ms requirement)
        if (results.max_fep_response_time_ms <= 0.0 ||
            results.max_fep_response_time_ms > 200.0) {
            results.test_passed = false;
            results.error_messages.push_back(
                "Envelope protection response exceeded 200ms requirement: " + 
                std::to_string(results.max_fep_response_time_ms) + "ms");
        }
        
        // Validate intervention count
        if (results.safety_intervention_count < 1) {
            results.warning_messages.push_back("No safety interventions recorded during test");
        }
    };
    
    return scenario;
}

HILTestScenario HILTestFramework::createStallProtectionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_SP_01_001";
    scenario.name = "Stall Protection Test";
    scenario.description = "Validate stick shaker warning (3s minimum) and pusher activation timing";
    scenario.requirement_ids = {"VR-SP-01", "PR-SP-01", "PR-SP-03"};
    scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.config.test_name = "stall_protection_test";
    scenario.config.max_test_duration_sec = 30.0;
    
    struct StallProtectionState {
        std::atomic<bool> shaker_activated{false};
        std::atomic<bool> pusher_activated{false};
        std::chrono::high_resolution_clock::time_point shaker_time;
        std::chrono::high_resolution_clock::time_point pusher_time;
        std::thread worker;
    };
    auto state = std::make_shared<StallProtectionState>();
    
    scenario.setup_function = [this, state]() {
        // Configure for gradual approach to stall
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
            
            if (mock_air && mock_inertial) {
                // Start at moderate speed and AoA
                mock_air->setIndividualValue("indicated_airspeed", 180.0);
                mock_air->setIndividualValue("angle_of_attack", 8.0);
                
                // Configure gradual AoA increase
                mock_air->setDynamicParameter("angle_of_attack", 
                    [](double current, double elapsed_sec) {
                        return current + (elapsed_sec * 0.3); // Increase 0.3 deg/sec
                    });
                
                // Configure gradual speed decrease
                mock_air->setDynamicParameter("indicated_airspeed", 
                    [](double current, double elapsed_sec) {
                        return std::max(120.0, current - (elapsed_sec * 2.0)); // Decrease 2 kts/sec
                    });
                
                // Monitor for protection activations
                state->worker = std::thread([this, state]() {
                    while (!test_active_ && !running_) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    while (test_active_) {
                        if (sps_ && !state->shaker_activated.load()) {
                            if (sps_->getStickShakerStatus().active) {
                                state->shaker_activated.store(true);
                                state->shaker_time = std::chrono::high_resolution_clock::now();

                                if (data_logger_) {
                                    data_logger_->logEvent("STALL_WARNING", "Stick shaker activated");
                                }
                            }
                        }

                        if (sps_ && !state->pusher_activated.load() &&
                            state->shaker_activated.load()) {
                            if (sps_->getStickPusherStatus().active) {
                                state->pusher_activated.store(true);
                                state->pusher_time = std::chrono::high_resolution_clock::now();

                                if (data_logger_) {
                                    data_logger_->logEvent("STALL_PROTECTION", "Stick pusher activated");
                                }
                            }
                        }

                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                });
            }
        }
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "Stall Protection Test - Gradual approach to stall");
        }
    };
    
    scenario.completion_criteria = [state]() {
        // Test completes when pusher activates or timeout
        return state->pusher_activated.load();
    };
    
    scenario.validation_function = [state](HILTestResults& results) {
        if (state->worker.joinable()) {
            state->worker.join();
        }

        // Validate that stall protection was triggered
        if (!results.stall_protection_triggered) {
            results.test_passed = false;
            results.error_messages.push_back("Stall protection was not triggered during test");
        }
        
        // Validate warning sequence
        if (!state->shaker_activated.load()) {
            results.test_passed = false;
            results.error_messages.push_back("Stick shaker was not activated");
        }
        
        if (state->shaker_activated.load() && !state->pusher_activated.load()) {
            results.warning_messages.push_back("Stick pusher was not activated after shaker");
        }
        
        // Validate timing requirement (minimum 3 seconds warning)
        if (state->shaker_activated.load() && state->pusher_activated.load()) {
            auto warning_time = std::chrono::duration<double>(
                state->pusher_time - state->shaker_time);
            if (warning_time.count() < 3.0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "Stall warning time insufficient: " + 
                    std::to_string(warning_time.count()) + "s < 3.0s requirement");
            }
        }
    };
    
    return scenario;
}

HILTestScenario HILTestFramework::createModeTransitionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_AFDM_02_001";
    scenario.name = "Mode Transition Test";
    scenario.description = "Validate autopilot mode transitions within 1 second and pilot override < 100ms";
    scenario.requirement_ids = {"VR-AFDM-02", "VR-AFDM-03", "PR-AFDM-01", "PR-AFDM-05"};
    scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.config.test_name = "mode_transition_test";
    scenario.config.max_test_duration_sec = 30.0;
    
    struct ModeTransitionState {
        std::vector<std::chrono::high_resolution_clock::time_point> transition_times;
        std::vector<AutopilotMode> mode_sequence;
        std::vector<double> transition_durations_ms;
        std::vector<bool> transition_completed;
        double pilot_override_time_ms = 0.0;
        bool pilot_override_completed = false;
        std::thread worker;
    };
    auto state = std::make_shared<ModeTransitionState>();
    
    scenario.setup_function = [this, state]() {
        // Configure for normal flight
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_air) {
                MockHardwareFactory::configureForNormalFlight(mock_air, 
                    std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                    nullptr);
            }
        }
        
        // Schedule mode transitions
        state->worker = std::thread([this, state]() {
            if (!afd_) return;

            // Use valid cruise phase transitions
            std::vector<AutopilotMode> modes = {
                AutopilotMode::ALTITUDE_HOLD,
                AutopilotMode::HEADING_HOLD,
                AutopilotMode::VNAV,
                AutopilotMode::FLIGHT_LEVEL_CHANGE
            };

            for (auto mode : modes) {
                std::this_thread::sleep_for(std::chrono::seconds(5));

                auto transition_start = std::chrono::high_resolution_clock::now();
                const bool request_succeeded = afd_->engageMode(mode) == StatusCode::SUCCESS;
                state->transition_times.push_back(transition_start);
                state->mode_sequence.push_back(mode);

                if (data_logger_) {
                    data_logger_->logEvent("MODE_TRANSITION",
                        "Requested mode change to " + std::to_string(static_cast<int>(mode)));
                }

                // Wait for transition to complete (up to 1 second)
                auto timeout = transition_start + std::chrono::seconds(1);
                bool transition_completed = false;
                double transition_time_ms = 1000.0;
                while (std::chrono::high_resolution_clock::now() < timeout) {
                    if (request_succeeded && afd_->getActiveMode() == mode) {
                        auto transition_end = std::chrono::high_resolution_clock::now();
                        auto transition_time = std::chrono::duration<double>(transition_end - transition_start);
                        transition_time_ms = transition_time.count() * 1000.0;
                        transition_completed = true;

                        if (data_logger_) {
                            data_logger_->logEvent("MODE_COMPLETED", "Mode transition completed in " +
                                std::to_string(transition_time_ms) + "ms");
                        }
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                state->transition_durations_ms.push_back(transition_time_ms);
                state->transition_completed.push_back(transition_completed);
            }

            // Test pilot override at end
            std::this_thread::sleep_for(std::chrono::seconds(2));
            auto override_start = std::chrono::high_resolution_clock::now();

            const bool override_succeeded = afd_->processPilotOverride(true) == StatusCode::SUCCESS;
            auto override_end = std::chrono::high_resolution_clock::now();
            auto override_time = std::chrono::duration<double>(override_end - override_start);
            state->pilot_override_time_ms = override_time.count() * 1000.0;
            state->pilot_override_completed = override_succeeded &&
                afd_->getActiveMode() == AutopilotMode::NONE;
                
            if (data_logger_) {
                data_logger_->logEvent("PILOT_OVERRIDE", "Pilot override detected in " +
                    std::to_string(state->pilot_override_time_ms) + "ms");
            }
        });
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "Mode Transition Test - Multiple mode changes");
        }
    };
    
    scenario.completion_criteria = []() {
        // Test completes after fixed duration
        return false; // Will timeout after max_test_duration_sec
    };
    
    scenario.validation_function = [state](HILTestResults& results) {
        if (state->worker.joinable()) {
            state->worker.join();
        }
        if (state->transition_times.size() != state->mode_sequence.size()) {
            results.test_passed = false;
            results.error_messages.push_back("Mode transition timing data incomplete");
        }

        if (state->transition_durations_ms.size() != state->mode_sequence.size() ||
            state->transition_completed.size() != state->mode_sequence.size()) {
            results.test_passed = false;
            results.error_messages.push_back("Mode transition completion data incomplete");
        } else if (!state->transition_durations_ms.empty()) {
            results.max_mode_transition_time_ms = *std::max_element(
                state->transition_durations_ms.begin(), state->transition_durations_ms.end());
            results.avg_mode_transition_time_ms = std::accumulate(
                state->transition_durations_ms.begin(), state->transition_durations_ms.end(), 0.0) /
                state->transition_durations_ms.size();

            for (size_t index = 0; index < state->transition_durations_ms.size(); ++index) {
                if (!state->transition_completed[index]) {
                    results.test_passed = false;
                    results.error_messages.push_back("Mode transition did not complete");
                }
                if (state->transition_durations_ms[index] > 1000.0) {
                    results.test_passed = false;
                    results.error_messages.push_back("Mode transition exceeded 1000ms");
                }
            }
        }
        
        // Validate that mode transitions occurred
        if (state->mode_sequence.empty()) {
            results.test_passed = false;
            results.error_messages.push_back("No mode transitions were executed");
        }
        
        results.pilot_override_response_time_ms = state->pilot_override_time_ms;
        if (!state->pilot_override_completed) {
            results.test_passed = false;
            results.error_messages.push_back("Pilot override did not disengage autopilot");
        }
        if (state->pilot_override_time_ms > 100.0) {
            results.test_passed = false;
            results.error_messages.push_back("Pilot override exceeded 100ms");
        }
    };
    
    return scenario;
}

HILTestScenario HILTestFramework::createCertificationScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_CERTIFICATION_001";
    scenario.name = "DO-178C Certification Test";
    scenario.description = "Comprehensive test covering all DO-178C DAL A/B requirements";
    scenario.requirement_ids = {
        "VR-FCC-01", "VR-FCC-03", "VR-FCC-04", "VR-FEP-01", "VR-SIF-01"
    };
    scenario.config = HILTestUtils::createCertificationTestConfig();
    scenario.config.test_name = "certification_test";
    scenario.config.max_test_duration_sec = 300.0; // 5 minutes
    
    struct CertificationMetrics {
        bool fcc_timing_validated = false;
        bool sensor_timing_validated = false;
        bool fep_timing_validated = false;
        bool sps_timing_validated = false;
        bool fault_detection_validated = false;
        bool performance_validated = false;
        int total_faults_injected = 0;
        int total_faults_detected = 0;
        std::thread worker;
    };
    
    auto metrics = std::make_shared<CertificationMetrics>();
    
    scenario.setup_function = [this, metrics]() {
        // Configure comprehensive test environment
        if (!air_data_sensors_.empty()) {
            auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_air) {
                MockHardwareFactory::configureForNormalFlight(mock_air, 
                    std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                    nullptr);
            }
        }
        
        // Schedule comprehensive test sequence
        metrics->worker = std::thread([this, metrics]() {
            // Phase 1: Normal operation validation (60s)
            std::this_thread::sleep_for(std::chrono::seconds(60));
            
            if (data_logger_) {
                data_logger_->logEvent("CERT_PHASE", "Phase 1: Normal operation complete");
            }
            
            // Phase 2: Fault injection testing (120s)
            for (int i = 0; i < 5; i++) {
                std::this_thread::sleep_for(std::chrono::seconds(20));
                
                // Inject different types of faults
                if (i % 3 == 0) {
                    injectSensorFault("air_data", "failure");
                } else if (i % 3 == 1) {
                    injectActuatorFault("elevator", "stuck");
                } else {
                    injectSensorFault("air_data", "noise");
                }
                
                metrics->total_faults_injected++;
                
                // Allow time for detection
                std::this_thread::sleep_for(std::chrono::seconds(4));
                clearAllFaults();
            }
            
            if (data_logger_) {
                data_logger_->logEvent("CERT_PHASE", "Phase 2: Fault injection complete");
            }
            
            // Phase 3: Envelope protection testing (60s)
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Simulate overspeed
                    mock_air->setIndividualValue("indicated_airspeed", 340.0);
                    std::this_thread::sleep_for(std::chrono::seconds(10));
                    
                    // Simulate approach to stall
                    mock_air->setIndividualValue("indicated_airspeed", 300.0);
                    mock_air->setIndividualValue("angle_of_attack", 14.0);
                    std::this_thread::sleep_for(std::chrono::seconds(20));
                    
                    // Return to normal
                    MockHardwareFactory::configureForNormalFlight(mock_air, 
                        std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]),
                        nullptr);
                }
            }
            
            if (data_logger_) {
                data_logger_->logEvent("CERT_PHASE", "Phase 3: Envelope protection complete");
            }
            
            // Phase 4: Performance validation (remaining time)
            if (data_logger_) {
                data_logger_->logEvent("CERT_PHASE", "Phase 4: Performance validation");
            }
        });
        
        if (data_logger_) {
            data_logger_->logEvent("SCENARIO_START", "DO-178C Certification Test - Comprehensive validation");
        }
    };
    
    scenario.completion_criteria = []() {
        // Test completes after full duration
        return false; // Will timeout after max_test_duration_sec
    };
    
    scenario.validation_function = [metrics](HILTestResults& results) {
        if (metrics->worker.joinable()) {
            metrics->worker.join();
        }

        // Comprehensive validation against DO-178C requirements
        
        // 1. Timing Requirements (DAL A/B)
        if (results.max_fcc_execution_time_ms > 20.0) {
            results.test_passed = false;
            results.error_messages.push_back("FCC execution time failed DO-178C requirement");
        } else {
            metrics->fcc_timing_validated = true;
        }
        
        if (results.max_loop_latency_ms > 50.0) {
            results.test_passed = false;
            results.error_messages.push_back("Sensor pipeline latency failed requirement");
        } else {
            metrics->sensor_timing_validated = true;
        }
        
        // 2. Performance Requirements
        if (results.max_altitude_error_ft <= 50.0 && 
            results.max_heading_error_deg <= 2.0 &&
            results.max_speed_error_kts <= 3.0) {
            metrics->performance_validated = true;
        } else {
            results.error_messages.push_back("Performance requirements not met");
        }
        
        // 3. Fault Detection Requirements
        if (results.sensor_faults_injected > 0 &&
            results.sensor_faults_detected == results.sensor_faults_injected &&
            results.fault_detection_time_ms > 0.0 &&
            results.fault_detection_time_ms <= 200.0) {
            metrics->fault_detection_validated = true;
            results.fault_operation_validated = true;
        } else {
            results.error_messages.push_back("Fault detection rate insufficient");
        }

        results.normal_operation_validated = results.total_cycles > 0;
        
        // 4. Safety Requirements
        if (!results.envelope_protection_triggered && !results.stall_protection_triggered) {
            results.warning_messages.push_back("Safety systems were not exercised during test");
        }
        
        // Generate certification summary
        int validated_requirements = 0;
        if (metrics->fcc_timing_validated) validated_requirements++;
        if (metrics->sensor_timing_validated) validated_requirements++;
        if (metrics->performance_validated) validated_requirements++;
        if (metrics->fault_detection_validated) validated_requirements++;
        
        if (validated_requirements < 4) {
            results.test_passed = false;
            results.error_messages.push_back(
                "Certification test failed: " + std::to_string(validated_requirements) + "/4 requirements validated");
        }
    };
    
    return scenario;
}

} // namespace test
} // namespace ap
