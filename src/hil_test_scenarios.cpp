#include "hil_test_framework.h"
#include "afdm_fcc_command_interface.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "redundancy_manager.h"
#include <algorithm>
#include <array>
#include <numeric>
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
    
    using Clock = std::chrono::steady_clock;
    struct Selection {
        int second;
        AutopilotMode mode;
        const char* name;
        bool pilot_override = false;
    };
    static constexpr std::array<Selection, 6> selections{{
        {5, AutopilotMode::ALTITUDE_HOLD, "Altitude hold"},
        {10, AutopilotMode::HEADING_HOLD, "Heading hold"},
        {15, AutopilotMode::VNAV, "VNAV"},
        {19, AutopilotMode::NONE, "VNAV disengagement"},
        {20, AutopilotMode::FLIGHT_LEVEL_CHANGE, "Flight level change"},
        {25, AutopilotMode::NONE, "Pilot override", true}
    }};
    static constexpr double vnav_altitude_ft = 21000.0;

    struct ModeTransitionState {
        Clock::time_point start;
        Clock::time_point requested;
        size_t next = 0;
        uint64_t received_before_request = 0;
        uint64_t last_vote = 0;
        bool pending = false;
        std::vector<double> durations_ms;
        double override_time_ms = 0.0;
        std::string error;

        void fail(const std::string& message) {
            error = message;
            std::cerr << "HIL mode transition failed. " << message << std::endl;
        }
    };
    auto state = std::make_shared<ModeTransitionState>();

    scenario.setup_function = [this, state]() {
        if (!afd_ || !fcc_ || !afdm_fcc_command_interface_ || !fcc_->getRedundancyManager() ||
            fcc_->getRedundancyManager()->getChannelCount() < 2) {
            state->fail("The director and redundant FCC must be connected");
            return;
        }
        for (size_t i = 0; i < std::min(air_data_sensors_.size(), inertial_sensors_.size()); ++i) {
            auto air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[i]);
            auto inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[i]);
            if (air && inertial) {
                MockHardwareFactory::configureForNormalFlight(air, inertial, nullptr);
            }
        }

        const auto config = fcc_->getAircraftConfiguration();
        auto fms = std::make_shared<FMSInterface>(config);
        auto database = std::make_shared<NavigationDatabaseManager>(config);
        FlightPlan plan{};
        plan.flight_plan_id = "HIL01";
        plan.departure_airport = "KJFK";
        plan.arrival_airport = "KBOS";
        Waypoint first{};
        first.identifier = "EAST1";
        first.type = WaypointType::INTERSECTION;
        first.leg_type = LegType::DIRECT_TO_FIX;
        first.position = Position(40.0, -73.5, vnav_altitude_ft, true);
        first.target_altitude = vnav_altitude_ft;
        first.altitude_constraint = true;
        Waypoint second = first;
        second.identifier = "EAST2";
        second.leg_type = LegType::TRACK_TO_FIX;
        second.position = Position(40.0, -73.0, 22000.0, true);
        second.target_altitude = 22000.0;
        plan.waypoints = {first, second};
        plan.active_waypoint_index = 0;
        if (fms->initialize() != StatusCode::OK ||
            database->initialize() != StatusCode::OK ||
            afd_->initializeFMSIntegration(fms, database) != StatusCode::OK ||
            fms->loadFlightPlan(plan) != StatusCode::OK) {
            state->fail("Unable to initialize the flight plan for VNAV");
            return;
        }

        // Schedule inputs on the control thread so every observation follows a full FCC cycle.
        state->durations_ms.reserve(4);
        state->start = Clock::now();
        prepare_autopilot_input_ = [this, state, fms](AircraftState& aircraft) {
            if (!state->error.empty()) return;
            const auto now = Clock::now();
            const auto elapsed = now - state->start;
            const auto received = afdm_fcc_command_interface_->getStatistics().received_messages;
            if (state->next > 0) {
                const auto& selected = selections[state->next - 1];
                const auto director = afd_->getCurrentState();
                const auto age = now - state->requested;
                const double age_ms = std::chrono::duration<double, std::milli>(age).count();
                const auto limit_ms = selected.pilot_override
                    ? config_.max_pilot_override_response_ms : config_.max_mode_transition_time_ms;
                bool confirmed = director.current_mode == selected.mode &&
                    director.engaged == (selected.mode != AutopilotMode::NONE) &&
                    fcc_->getMode() == selected.mode && received > state->received_before_request;
                auto& manager = *fcc_->getRedundancyManager();
                const int channel_count = manager.getChannelCount();
                uint64_t vote_sequence = 0;
                for (int channel = 0; channel < channel_count; ++channel) {
                    CrossChannelData vote;
                    if (!manager.getChannelCrossChannelData(channel, vote) ||
                        !vote.commands.valid || !vote.mode_commands.mode_data_valid ||
                        vote.input_sequence <= state->last_vote ||
                        (channel > 0 && vote.input_sequence != vote_sequence) ||
                        vote.mode_commands.active_mode != selected.mode ||
                        (selected.mode == AutopilotMode::VNAV &&
                         vote.mode_commands.target_altitude_ft != vnav_altitude_ft)) {
                        confirmed = false;
                        break;
                    }
                    vote_sequence = vote.input_sequence;
                }
                if (confirmed) state->last_vote = vote_sequence;
                if ((state->pending && age_ms > limit_ms) || (!state->pending && !confirmed)) {
                    state->fail(std::string(selected.name) + " unconfirmed at " +
                        std::to_string(age_ms) + " ms. Director mode " +
                        std::to_string(static_cast<int>(director.current_mode)) + " FCC mode " +
                        std::to_string(static_cast<int>(fcc_->getMode())));
                    return;
                }
                if (director.mode_transition_in_progress &&
                    age >= TimingConstraints::HANDOVER_TIMEOUT) {
                    state->fail(std::string(selected.name) + " handover exceeded its deadline");
                    return;
                }
                if (state->pending && confirmed) {
                    state->pending = false;
                    if (selected.pilot_override) {
                        state->override_time_ms = age_ms;
                    } else if (selected.mode != AutopilotMode::NONE) {
                        state->durations_ms.push_back(age_ms);
                    }
                    if (data_logger_) {
                        data_logger_->logEvent("MODE_CONFIRMED", std::string(selected.name) +
                            " confirmed by director and FCC in " + std::to_string(age_ms) + " ms");
                    }
                }
            }

            // The cruise fixture supplies an eastbound position with no wind.
            aircraft.ground_speed = aircraft.airspeed;
            aircraft.track = aircraft.heading;
            aircraft.position.latitude = 40.0;
            aircraft.position.longitude = -74.0 + std::chrono::duration<double>(elapsed).count() *
                aircraft.ground_speed / (3600.0 * 60.0 * std::cos(40.0 * M_PI / 180.0));
            aircraft.position.altitude = aircraft.altitude;
            aircraft.nav_valid = current_air_data_.valid && current_inertial_data_.valid &&
                std::isfinite(aircraft.position.longitude) && std::isfinite(aircraft.altitude);
            aircraft.flight_phase = FlightPhase::CRUISE;

            if (!state->pending && state->next < selections.size() &&
                elapsed >= std::chrono::seconds(selections[state->next].second)) {
                const auto& request = selections[state->next];
                if (request.mode == AutopilotMode::ALTITUDE_HOLD &&
                    (afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, aircraft.altitude) != StatusCode::OK ||
                     afd_->setModeTarget(AutopilotMode::HEADING_HOLD, aircraft.heading) != StatusCode::OK)) {
                    state->fail("Cruise altitude or heading selection failed");
                    return;
                }
                if (request.mode == AutopilotMode::VNAV &&
                    (afd_->updateFMSGuidance(aircraft) != StatusCode::OK ||
                     afd_->getFMSStatus() != FMSDataValidity::VALID ||
                     !fms->computeVerticalGuidance(aircraft).guidance_valid)) {
                    state->fail("Vertical guidance unavailable before VNAV selection");
                    return;
                }
                if (request.mode == AutopilotMode::FLIGHT_LEVEL_CHANGE &&
                    afd_->setModeTarget(request.mode, aircraft.airspeed) != StatusCode::OK) {
                    state->fail("Flight level change speed selection failed");
                    return;
                }

                state->requested = Clock::now();
                state->received_before_request = received;
                const auto result = request.pilot_override ? afd_->processPilotOverride(true) :
                    request.mode == AutopilotMode::NONE ? afd_->disengageAll() :
                    afd_->engageMode(request.mode);
                if (result != StatusCode::OK) {
                    state->fail(std::string(request.name) + " request rejected with status " +
                        std::to_string(static_cast<int>(result)));
                    return;
                }
                state->pending = true;
                ++state->next;
                if (data_logger_) data_logger_->logEvent("MODE_TRANSITION", request.name);
            }

            if (afd_->getActiveMode() == AutopilotMode::VNAV &&
                (afd_->updateFMSGuidance(aircraft) != StatusCode::OK ||
                 afd_->getFMSStatus() != FMSDataValidity::VALID)) {
                state->fail("VNAV lost flight plan guidance");
            }
        };
    };

    scenario.validation_function = [state](HILTestResults& results) {
        if (!state->error.empty() || state->next != selections.size() || state->pending ||
            state->durations_ms.size() != 4) {
            results.test_passed = false;
            results.error_messages.push_back(state->error.empty() ?
                "Mode sequence or pilot override incomplete" : state->error);
            return;
        }
        results.max_mode_transition_time_ms = *std::max_element(
            state->durations_ms.begin(), state->durations_ms.end());
        results.avg_mode_transition_time_ms = std::accumulate(
            state->durations_ms.begin(), state->durations_ms.end(), 0.0) / state->durations_ms.size();
        results.pilot_override_response_time_ms = state->override_time_ms;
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
