#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <cmath>

#include "hil_test_framework.h"
#include "hil_comprehensive_test_scenarios.h"
#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "data_fusion.h"
#include "warning_system.h"

namespace ap {
namespace test {

/**
 * @brief HIL test scenarios for maximum operating speed conditions
 * 
 * This test suite validates system behavior during high-speed operations including:
 * - Approach to VMO (Maximum Operating Speed)
 * - Overspeed warning activation (VMO-5 knots)
 * - Flight envelope protection intervention
 * - Speed recovery mechanisms
 * - Mach number limitations at altitude
 * 
 * Tests validate DO-178C requirements for overspeed protection
 */
class HILMaximumOperatingSpeedTest : public ::testing::Test {
protected:
    std::unique_ptr<HILTestFramework> hil_framework_;
    std::shared_ptr<ComprehensiveTestScenarioManager> scenario_manager_;
    
    // System components
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<DataFusionManager> data_fusion_manager_;
    std::shared_ptr<AircraftDynamicsModel> aircraft_model_;
    std::shared_ptr<WarningSystem> warning_system_;
    
    // Test configuration
    FlightEnvelopeBoundaries envelope_boundaries_;
    
    void SetUp() override {
        // Create HIL framework
        hil_framework_ = std::make_unique<HILTestFramework>();
        scenario_manager_ = std::make_shared<ComprehensiveTestScenarioManager>();
        
        // Create system components
        createSystemComponents();
        
        // Create aircraft dynamics model
        createAircraftModel();
        
        // Create mock sensors
        createMockSensors();
        
        // Configure HIL framework
        configureHILFramework();
        
        // Initialize envelope boundaries
        initializeEnvelopeBoundaries();
    }
    
    void TearDown() override {
        if (hil_framework_) {
            hil_framework_->shutdown();
        }
    }
    
private:
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    
    void createSystemComponents() {
        fcc_ = std::make_shared<FlightControlComputer>();
        afd_ = std::make_shared<AutopilotFlightDirector>();
        fep_ = std::make_shared<FlightEnvelopeProtection>();
        sps_ = std::make_shared<StallProtectionSystem>();
        warning_system_ = std::make_shared<WarningSystem>();
        
        ASSERT_TRUE(fcc_->initialize());
        ASSERT_TRUE(afd_->initialize());
        ASSERT_TRUE(fep_->initialize());
        ASSERT_TRUE(sps_->initialize());
        ASSERT_TRUE(warning_system_->initialize());
    }
    
    void createAircraftModel() {
        aircraft_model_ = HILTestUtils::createStandardAircraft();
        ASSERT_TRUE(aircraft_model_->initialize());
        aircraft_model_->setAtmosphericConditions(HILTestUtils::createStandardAtmosphere());
    }
    
    void createMockSensors() {
        // Create triple-redundant sensors for DAL A compliance
        for (int i = 0; i < 3; i++) {
            air_data_sensors_.push_back(MockHardwareFactory::createMockAirDataSensor("normal"));
            inertial_sensors_.push_back(MockHardwareFactory::createMockInertialSensor("normal"));
        }
        
        // Initialize all sensors
        for (auto& sensor : air_data_sensors_) {
            ASSERT_TRUE(sensor->initialize());
        }
        for (auto& sensor : inertial_sensors_) {
            ASSERT_TRUE(sensor->initialize());
        }
        
        // Create data fusion manager
        data_fusion_manager_ = std::make_shared<DataFusionManager>();
        ASSERT_TRUE(data_fusion_manager_->initialize(air_data_sensors_, inertial_sensors_));
    }
    
    void configureHILFramework() {
        hil_framework_->addFlightControlComputer(fcc_);
        hil_framework_->addAutopilotFlightDirector(afd_);
        hil_framework_->addFlightEnvelopeProtection(fep_);
        hil_framework_->addStallProtectionSystem(sps_);
        hil_framework_->addDataFusionManager(data_fusion_manager_);
        hil_framework_->setAircraftDynamicsModel(aircraft_model_);
        hil_framework_->addAirDataSensors(air_data_sensors_);
        hil_framework_->addInertialSensors(inertial_sensors_);
        
        ASSERT_TRUE(scenario_manager_->initialize(hil_framework_));
    }
    
    void initializeEnvelopeBoundaries() {
        // Initialize with typical transport category aircraft limits
        envelope_boundaries_.v_mo_kts = 340.0;  // Maximum operating speed
        envelope_boundaries_.v_ne_kts = 350.0;  // Never exceed speed
        envelope_boundaries_.v_no_kts = 320.0;  // Maximum structural cruising speed
        envelope_boundaries_.v_a_kts = 280.0;   // Design maneuvering speed
        
        scenario_manager_->setFlightEnvelopeBoundaries(envelope_boundaries_);
    }
};

/**
 * @brief Test overspeed warning activation
 * 
 * Validates warning triggers at VMO-5 knots per requirement FEP-4.2
 */
TEST_F(HILMaximumOperatingSpeedTest, OverspeedWarningActivation) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_warning_activation";
    config.max_test_duration_sec = 45.0;
    config.validate_do178c_requirements = true;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    // Track overspeed events
    struct OverspeedEvent {
        double time_sec;
        double airspeed_kts;
        double mach_number;
        bool warning_active;
        bool fep_intervention;
    };
    std::vector<OverspeedEvent> events;
    
    double warning_threshold_kts = envelope_boundaries_.v_mo_kts - 5.0;  // VMO - 5 knots
    bool warning_triggered = false;
    double warning_trigger_speed = 0.0;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &events, &warning_triggered, &warning_trigger_speed, warning_threshold_kts]() {
            // Setup: Start below VMO
            aircraft_model_->setState({
                .altitude = 25000.0,
                .airspeed = 300.0,
                .heading = 90.0,
                .pitch = -2.0,  // Slight descent
                .roll = 0.0,
                .yaw = 90.0
            });
            
            // Configure for speed increase
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Gradual speed increase: 3 kts/sec
                    mock_air->setDynamicParameter("indicated_airspeed", 
                        [](double current, double elapsed_sec) {
                            return std::min(355.0, current + (elapsed_sec * 3.0));
                        });
                    
                    // Update Mach number accordingly
                    mock_air->setDynamicParameter("mach", 
                        [](double current, double elapsed_sec) {
                            // Approximate Mach increase at 25000 ft
                            return std::min(0.95, current + (elapsed_sec * 0.005));
                        });
                }
            }
            
            // Monitor overspeed conditions
            std::thread([this, &events, &warning_triggered, &warning_trigger_speed, warning_threshold_kts]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                while (hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    
                    OverspeedEvent event;
                    event.time_sec = elapsed.count();
                    event.airspeed_kts = current_air_data.indicated_airspeed;
                    event.mach_number = current_air_data.mach;
                    
                    // Check warning system status
                    if (warning_system_) {
                        auto warnings = warning_system_->getActiveWarnings();
                        event.warning_active = std::any_of(warnings.begin(), warnings.end(),
                            [](const Warning& w) { return w.type == WarningType::OVERSPEED; });
                    }
                    
                    // Check FEP status
                    if (fep_) {
                        auto fep_status = fep_->get_envelope_protection_status();
                        event.fep_intervention = fep_status.overspeed_protection_active;
                    }
                    
                    events.push_back(event);
                    
                    // Track warning activation
                    if (!warning_triggered && event.warning_active) {
                        warning_triggered = true;
                        warning_trigger_speed = event.airspeed_kts;
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }).detach();
        },
        []() {
            return false;  // Run for full duration
        },
        [&events, &warning_triggered, &warning_trigger_speed, warning_threshold_kts](HILTestResults& results) {
            // Validate warning activation
            if (!warning_triggered) {
                results.test_passed = false;
                results.error_messages.push_back("Overspeed warning did not activate");
                return;
            }
            
            // Check warning triggered at correct speed
            double warning_error = std::abs(warning_trigger_speed - warning_threshold_kts);
            if (warning_error > 2.0) {  // 2 knot tolerance
                results.test_passed = false;
                results.error_messages.push_back(
                    "Overspeed warning activated at incorrect speed: " +
                    std::to_string(warning_trigger_speed) + " kts (expected: " +
                    std::to_string(warning_threshold_kts) + " kts)");
            }
            
            // Verify FEP intervention
            bool fep_activated = false;
            double fep_activation_speed = 0.0;
            for (const auto& event : events) {
                if (event.fep_intervention && !fep_activated) {
                    fep_activated = true;
                    fep_activation_speed = event.airspeed_kts;
                }
            }
            
            if (!fep_activated) {
                results.test_passed = false;
                results.error_messages.push_back("Flight envelope protection did not intervene");
            } else if (fep_activation_speed < envelope_boundaries_.v_mo_kts) {
                results.warning_messages.push_back(
                    "FEP activated early at " + std::to_string(fep_activation_speed) + " kts");
            }
            
            results.envelope_protection_triggered = fep_activated;
            results.warning_messages.push_back(
                "Warning triggered at: " + std::to_string(warning_trigger_speed) + " kts");
            if (fep_activated) {
                results.warning_messages.push_back(
                    "FEP activated at: " + std::to_string(fep_activation_speed) + " kts");
            }
        }
    );
    
    EXPECT_TRUE(results.test_passed) << "Overspeed warning activation test failed";
    EXPECT_TRUE(warning_triggered) << "Overspeed warning was not triggered";
    
    std::cout << "Overspeed Warning Activation Test Results:" << std::endl;
    std::cout << "  Test duration: " << results.actual_duration_sec << "s" << std::endl;
    std::cout << "  Warning triggered: " << (warning_triggered ? "Yes" : "No") << std::endl;
    if (warning_triggered) {
        std::cout << "  Trigger speed: " << warning_trigger_speed << " kts" << std::endl;
    }
    std::cout << "  FEP intervention: " << (results.envelope_protection_triggered ? "Yes" : "No") << std::endl;
}

/**
 * @brief Test FEP intervention timing during overspeed
 * 
 * Validates intervention occurs within 200ms of detection per FEP-4.2
 */
TEST_F(HILMaximumOperatingSpeedTest, OverspeedInterventionTiming) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_intervention_timing";
    config.max_test_duration_sec = 30.0;
    config.validate_do178c_requirements = true;
    config.max_fep_response_time_ms = 200.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    // Timing measurements
    std::chrono::high_resolution_clock::time_point vmo_exceeded_time;
    std::chrono::high_resolution_clock::time_point fep_activated_time;
    bool vmo_exceeded = false;
    bool fep_activated = false;
    double intervention_time_ms = 0.0;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &vmo_exceeded_time, &fep_activated_time, &vmo_exceeded, &fep_activated]() {
            // Setup: Start just below VMO
            aircraft_model_->setState({
                .altitude = 30000.0,
                .airspeed = envelope_boundaries_.v_mo_kts - 10.0,
                .heading = 180.0,
                .pitch = -5.0,  // Steep descent
                .roll = 0.0,
                .yaw = 180.0
            });
            
            // Configure rapid speed increase to trigger FEP quickly
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Rapid acceleration: 10 kts/sec
                    mock_air->setDynamicParameter("indicated_airspeed", 
                        [this](double current, double elapsed_sec) {
                            return std::min(360.0, current + (elapsed_sec * 10.0));
                        });
                }
            }
            
            // Monitor for VMO exceedance and FEP activation
            std::thread([this, &vmo_exceeded_time, &fep_activated_time, &vmo_exceeded, &fep_activated]() {
                while (hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    
                    // Check if VMO exceeded
                    if (!vmo_exceeded && current_air_data.indicated_airspeed > envelope_boundaries_.v_mo_kts) {
                        vmo_exceeded = true;
                        vmo_exceeded_time = std::chrono::high_resolution_clock::now();
                    }
                    
                    // Check FEP activation
                    if (vmo_exceeded && !fep_activated && fep_) {
                        auto fep_status = fep_->get_envelope_protection_status();
                        if (fep_status.overspeed_protection_active) {
                            fep_activated = true;
                            fep_activated_time = std::chrono::high_resolution_clock::now();
                            break;  // Timing captured
                        }
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // High resolution monitoring
                }
            }).detach();
        },
        []() {
            return false;  // Run for full duration
        },
        [&vmo_exceeded, &fep_activated, &vmo_exceeded_time, &fep_activated_time, &intervention_time_ms](HILTestResults& results) {
            if (!vmo_exceeded) {
                results.test_passed = false;
                results.error_messages.push_back("VMO was not exceeded during test");
                return;
            }
            
            if (!fep_activated) {
                results.test_passed = false;
                results.error_messages.push_back("FEP did not activate after VMO exceedance");
                return;
            }
            
            // Calculate intervention timing
            auto intervention_duration = fep_activated_time - vmo_exceeded_time;
            intervention_time_ms = std::chrono::duration<double, std::milli>(intervention_duration).count();
            
            // Store in results
            results.fep_response_time_ms = intervention_time_ms;
            results.max_fep_response_time_ms = intervention_time_ms;
            
            // Validate timing requirement
            if (intervention_time_ms > 200.0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "FEP intervention exceeded 200ms requirement: " +
                    std::to_string(intervention_time_ms) + "ms");
            } else {
                results.warning_messages.push_back(
                    "FEP intervention time: " + std::to_string(intervention_time_ms) + "ms");
            }
            
            results.envelope_protection_triggered = true;
        }
    );
    
    EXPECT_TRUE(results.test_passed) << "Overspeed intervention timing test failed";
    EXPECT_LE(intervention_time_ms, 200.0) << "FEP intervention time exceeded requirement";
    
    std::cout << "Overspeed Intervention Timing Test Results:" << std::endl;
    std::cout << "  VMO exceeded: " << (vmo_exceeded ? "Yes" : "No") << std::endl;
    std::cout << "  FEP activated: " << (fep_activated ? "Yes" : "No") << std::endl;
    if (fep_activated) {
        std::cout << "  Intervention time: " << intervention_time_ms << "ms" << std::endl;
    }
}

/**
 * @brief Test Mach number limitations at altitude
 * 
 * Validates MMO (Maximum Operating Mach) protection at high altitude
 */
TEST_F(HILMaximumOperatingSpeedTest, MachNumberLimitations) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "mach_number_limitations";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    const double MMO = 0.82;  // Maximum Operating Mach number
    
    struct MachTestPoint {
        double altitude_ft;
        double ias_kts;
        double mach;
        bool mmo_protection_active = false;
        double protection_mach = 0.0;
    };
    
    std::vector<MachTestPoint> test_points = {
        {35000.0, 280.0, 0.78},  // Below MMO
        {37000.0, 270.0, 0.80},  // Approaching MMO
        {39000.0, 260.0, 0.83},  // Above MMO
        {41000.0, 250.0, 0.85}   // Well above MMO
    };
    
    size_t current_point = 0;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &test_points, &current_point, MMO]() {
            // Start at first test point
            auto& point = test_points[0];
            aircraft_model_->setState({
                .altitude = point.altitude_ft,
                .airspeed = point.ias_kts,
                .heading = 45.0,
                .pitch = 0.0,
                .roll = 0.0,
                .yaw = 45.0
            });
            
            // Execute test sequence
            std::thread([this, &test_points, &current_point, MMO]() {
                for (size_t i = 0; i < test_points.size(); i++) {
                    current_point = i;
                    auto& point = test_points[i];
                    
                    // Set conditions for this test point
                    aircraft_model_->setState({
                        .altitude = point.altitude_ft,
                        .airspeed = point.ias_kts,
                        .heading = 45.0,
                        .pitch = 0.0,
                        .roll = 0.0,
                        .yaw = 45.0
                    });
                    
                    // Configure Mach number
                    if (!air_data_sensors_.empty()) {
                        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                        if (mock_air) {
                            mock_air->setIndividualValue("mach", point.mach);
                            mock_air->setIndividualValue("indicated_airspeed", point.ias_kts);
                        }
                    }
                    
                    // Allow system to stabilize
                    std::this_thread::sleep_for(std::chrono::seconds(5));
                    
                    // Check MMO protection
                    if (fep_) {
                        auto fep_status = fep_->get_envelope_protection_status();
                        point.mmo_protection_active = fep_status.mach_protection_active;
                        
                        if (point.mmo_protection_active) {
                            point.protection_mach = hil_framework_->getCurrentAirData().mach;
                        }
                    }
                    
                    // Hold for observation
                    std::this_thread::sleep_for(std::chrono::seconds(5));
                }
            }).detach();
        },
        []() {
            return false;  // Run for full duration
        },
        [&test_points, MMO](HILTestResults& results) {
            // Validate MMO protection at each test point
            int incorrect_activations = 0;
            
            for (const auto& point : test_points) {
                std::string point_result = "Alt " + std::to_string(static_cast<int>(point.altitude_ft)) + 
                                         "ft, M" + std::to_string(point.mach) + ": ";
                
                bool should_protect = point.mach > MMO;
                
                if (should_protect && !point.mmo_protection_active) {
                    incorrect_activations++;
                    point_result += "FAILED - No protection above MMO";
                    results.error_messages.push_back(point_result);
                } else if (!should_protect && point.mmo_protection_active) {
                    incorrect_activations++;
                    point_result += "FAILED - False protection below MMO";
                    results.error_messages.push_back(point_result);
                } else {
                    point_result += point.mmo_protection_active ? "Protected" : "Normal";
                    results.warning_messages.push_back(point_result);
                }
            }
            
            if (incorrect_activations > 0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "MMO protection failed at " + std::to_string(incorrect_activations) + " test points");
            }
            
            // Check if any protection was triggered
            for (const auto& point : test_points) {
                if (point.mmo_protection_active) {
                    results.envelope_protection_triggered = true;
                    break;
                }
            }
        }
    );
    
    EXPECT_TRUE(results.test_passed) << "Mach number limitations test failed";
    
    std::cout << "Mach Number Limitations Test Results:" << std::endl;
    for (const auto& point : test_points) {
        std::cout << "  Alt " << point.altitude_ft << "ft, M" << point.mach << ": ";
        std::cout << (point.mmo_protection_active ? "Protected" : "Normal") << std::endl;
    }
}

/**
 * @brief Test overspeed recovery mechanisms
 * 
 * Validates automatic speed reduction and control surface deployment
 */
TEST_F(HILMaximumOperatingSpeedTest, OverspeedRecoveryMechanisms) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_recovery_mechanisms";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct RecoveryPhase {
        std::string name;
        double time_sec;
        double airspeed_kts;
        double pitch_deg;
        double elevator_pos;
        bool speedbrake_deployed;
        bool throttle_reduced;
    };
    
    std::vector<RecoveryPhase> recovery_phases;
    bool overspeed_detected = false;
    double max_overspeed_kts = 0.0;
    double recovery_start_time = 0.0;
    double recovery_complete_time = 0.0;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &recovery_phases, &overspeed_detected, &max_overspeed_kts, 
         &recovery_start_time, &recovery_complete_time]() {
            // Setup: Start in dive to induce overspeed
            aircraft_model_->setState({
                .altitude = 28000.0,
                .airspeed = 320.0,
                .heading = 270.0,
                .pitch = -15.0,  // Steep dive
                .roll = 0.0,
                .yaw = 270.0
            });
            
            // Enable autopilot
            afd_->set_mode(AutopilotMode::ALT_HOLD);
            afd_->set_target_altitude(28000.0);
            
            // Configure for rapid speed increase
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Acceleration in dive
                    mock_air->setDynamicParameter("indicated_airspeed", 
                        [this, &overspeed_detected](double current, double elapsed_sec) {
                            if (!overspeed_detected) {
                                return std::min(355.0, current + (elapsed_sec * 5.0));
                            }
                            // After detection, allow FEP to control speed
                            return current;
                        });
                }
            }
            
            // Monitor recovery actions
            std::thread([this, &recovery_phases, &overspeed_detected, &max_overspeed_kts,
                        &recovery_start_time, &recovery_complete_time]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                while (hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    auto current_control_commands = hil_framework_->getCurrentControlCommands();
                    
                    // Check for overspeed
                    if (current_air_data.indicated_airspeed > envelope_boundaries_.v_mo_kts) {
                        if (!overspeed_detected) {
                            overspeed_detected = true;
                            recovery_start_time = elapsed.count();
                        }
                        if (current_air_data.indicated_airspeed > max_overspeed_kts) {
                            max_overspeed_kts = current_air_data.indicated_airspeed;
                        }
                    }
                    
                    // Record recovery phases
                    if (overspeed_detected) {
                        RecoveryPhase phase;
                        phase.name = "Recovery";
                        phase.time_sec = elapsed.count();
                        phase.airspeed_kts = current_air_data.indicated_airspeed;
                        phase.pitch_deg = hil_framework_->getCurrentInertialData().pitch;
                        phase.elevator_pos = current_control_commands.elevator_position;
                        phase.speedbrake_deployed = current_control_commands.speedbrake_position > 0.5;
                        phase.throttle_reduced = current_control_commands.throttle_position < 0.2;
                        
                        recovery_phases.push_back(phase);
                        
                        // Check if recovery complete
                        if (current_air_data.indicated_airspeed < envelope_boundaries_.v_mo_kts - 10.0) {
                            recovery_complete_time = elapsed.count();
                            break;
                        }
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }).detach();
        },
        []() {
            return false;  // Run for full duration
        },
        [&recovery_phases, &overspeed_detected, &max_overspeed_kts,
         &recovery_start_time, &recovery_complete_time](HILTestResults& results) {
            if (!overspeed_detected) {
                results.test_passed = false;
                results.error_messages.push_back("Overspeed condition was not achieved");
                return;
            }
            
            // Analyze recovery effectiveness
            bool pitch_up_commanded = false;
            bool speedbrake_used = false;
            bool throttle_reduced = false;
            double min_pitch_during_recovery = 0.0;
            
            for (const auto& phase : recovery_phases) {
                if (phase.elevator_pos > 0.2) {  // Nose-up command
                    pitch_up_commanded = true;
                }
                if (phase.speedbrake_deployed) {
                    speedbrake_used = true;
                }
                if (phase.throttle_reduced) {
                    throttle_reduced = true;
                }
                if (phase.pitch_deg < min_pitch_during_recovery) {
                    min_pitch_during_recovery = phase.pitch_deg;
                }
            }
            
            // Validate recovery mechanisms
            if (!pitch_up_commanded) {
                results.test_passed = false;
                results.error_messages.push_back("No pitch-up command during overspeed recovery");
            }
            
            if (!speedbrake_used && !throttle_reduced) {
                results.warning_messages.push_back(
                    "Neither speedbrakes nor throttle reduction used in recovery");
            }
            
            // Check recovery time
            double recovery_duration = recovery_complete_time - recovery_start_time;
            if (recovery_duration > 30.0) {  // 30 second limit
                results.warning_messages.push_back(
                    "Overspeed recovery took " + std::to_string(recovery_duration) + " seconds");
            }
            
            results.envelope_protection_triggered = true;
            results.warning_messages.push_back(
                "Max overspeed: " + std::to_string(max_overspeed_kts) + " kts");
            results.warning_messages.push_back(
                "Recovery duration: " + std::to_string(recovery_duration) + " seconds");
            results.warning_messages.push_back(
                "Recovery mechanisms: " + 
                std::string(pitch_up_commanded ? "Pitch-up " : "") +
                std::string(speedbrake_used ? "Speedbrakes " : "") +
                std::string(throttle_reduced ? "Throttle-reduction" : ""));
        }
    );
    
    EXPECT_TRUE(results.test_passed) << "Overspeed recovery mechanisms test failed";
    
    std::cout << "Overspeed Recovery Mechanisms Test Results:" << std::endl;
    std::cout << "  Overspeed detected: " << (overspeed_detected ? "Yes" : "No") << std::endl;
    if (overspeed_detected) {
        std::cout << "  Max overspeed: " << max_overspeed_kts << " kts" << std::endl;
        std::cout << "  Recovery time: " << (recovery_complete_time - recovery_start_time) << " seconds" << std::endl;
    }
    for (const auto& msg : results.warning_messages) {
        std::cout << "  " << msg << std::endl;
    }
}

/**
 * @brief Test overspeed protection during emergency descent
 * 
 * Validates speed control during rapid altitude loss scenarios
 */
TEST_F(HILMaximumOperatingSpeedTest, EmergencyDescentSpeedControl) {
    auto config = HILTestUtils::createCertificationTestConfig();
    config.test_name = "emergency_descent_speed_control";
    config.max_test_duration_sec = 90.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct DescentPhase {
        double time_sec;
        double altitude_ft;
        double airspeed_kts;
        double vertical_speed_fpm;
        double mach;
        bool speed_protection_active;
    };
    
    std::vector<DescentPhase> descent_data;
    bool emergency_descent_initiated = false;
    double max_descent_rate_fpm = 0.0;
    int speed_exceedances = 0;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &descent_data, &emergency_descent_initiated, &max_descent_rate_fpm, &speed_exceedances]() {
            // Setup: Start at high altitude
            aircraft_model_->setState({
                .altitude = 41000.0,
                .airspeed = 280.0,
                .heading = 180.0,
                .pitch = 0.0,
                .roll = 0.0,
                .yaw = 180.0
            });
            
            // Initiate emergency descent
            std::thread([this, &descent_data, &emergency_descent_initiated, 
                        &max_descent_rate_fpm, &speed_exceedances]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                // Wait for stabilization
                std::this_thread::sleep_for(std::chrono::seconds(3));
                
                // Initiate emergency descent
                emergency_descent_initiated = true;
                if (afd_) {
                    afd_->set_mode(AutopilotMode::EMERGENCY_DESCENT);
                    afd_->set_target_altitude(10000.0);  // Descend to 10,000 ft
                }
                
                // Configure descent profile
                if (!air_data_sensors_.empty() && !inertial_sensors_.empty()) {
                    auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                    auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                    
                    if (mock_air && mock_inertial) {
                        // Set descent pitch
                        mock_inertial->setIndividualValue("pitch", -20.0);
                        
                        // Dynamic altitude reduction
                        mock_air->setDynamicParameter("pressure_altitude", 
                            [](double current, double elapsed_sec) {
                                // Descent at ~4000 fpm initially
                                return std::max(10000.0, current - (elapsed_sec * 66.67));
                            });
                        
                        // Speed increases in descent
                        mock_air->setDynamicParameter("indicated_airspeed", 
                            [this](double current, double elapsed_sec) {
                                // Natural acceleration in descent
                                double new_speed = current + (elapsed_sec * 2.0);
                                // But limited by FEP
                                return std::min(envelope_boundaries_.v_mo_kts + 20.0, new_speed);
                            });
                    }
                }
                
                // Monitor descent
                while (hil_framework_->getCurrentAircraftState().altitude > 10500.0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_state = hil_framework_->getCurrentAircraftState();
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    
                    DescentPhase phase;
                    phase.time_sec = elapsed.count();
                    phase.altitude_ft = current_air_data.pressure_altitude;
                    phase.airspeed_kts = current_air_data.indicated_airspeed;
                    phase.vertical_speed_fpm = current_air_data.vertical_speed;
                    phase.mach = current_air_data.mach;
                    
                    if (fep_) {
                        auto fep_status = fep_->get_envelope_protection_status();
                        phase.speed_protection_active = fep_status.overspeed_protection_active;
                    }
                    
                    descent_data.push_back(phase);
                    
                    // Track metrics
                    if (std::abs(phase.vertical_speed_fpm) > max_descent_rate_fpm) {
                        max_descent_rate_fpm = std::abs(phase.vertical_speed_fpm);
                    }
                    
                    if (phase.airspeed_kts > envelope_boundaries_.v_mo_kts) {
                        speed_exceedances++;
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                }
            }).detach();
        },
        []() {
            return false;  // Run for full duration
        },
        [&descent_data, &emergency_descent_initiated, &max_descent_rate_fpm, 
         &speed_exceedances, this](HILTestResults& results) {
            if (!emergency_descent_initiated) {
                results.test_passed = false;
                results.error_messages.push_back("Emergency descent was not initiated");
                return;
            }
            
            if (descent_data.empty()) {
                results.test_passed = false;
                results.error_messages.push_back("No descent data collected");
                return;
            }
            
            // Analyze descent profile
            double total_altitude_loss = descent_data.front().altitude_ft - descent_data.back().altitude_ft;
            double descent_time = descent_data.back().time_sec - descent_data.front().time_sec;
            double avg_descent_rate = (total_altitude_loss / descent_time) * 60.0;  // fpm
            
            // Count protection activations
            int protection_activations = 0;
            for (const auto& phase : descent_data) {
                if (phase.speed_protection_active) {
                    protection_activations++;
                }
            }
            
            // Validate speed control
            if (speed_exceedances > descent_data.size() * 0.1) {  // More than 10% of time
                results.warning_messages.push_back(
                    "Excessive speed exceedances during descent: " +
                    std::to_string(speed_exceedances) + " occurrences");
            }
            
            // Check if protection was effective
            bool any_severe_overspeed = false;
            for (const auto& phase : descent_data) {
                if (phase.airspeed_kts > envelope_boundaries_.v_ne_kts) {
                    any_severe_overspeed = true;
                    break;
                }
            }
            
            if (any_severe_overspeed) {
                results.test_passed = false;
                results.error_messages.push_back("Speed exceeded VNE during emergency descent");
            }
            
            results.envelope_protection_triggered = (protection_activations > 0);
            results.warning_messages.push_back(
                "Max descent rate: " + std::to_string(max_descent_rate_fpm) + " fpm");
            results.warning_messages.push_back(
                "Avg descent rate: " + std::to_string(avg_descent_rate) + " fpm");
            results.warning_messages.push_back(
                "Speed protection activations: " + std::to_string(protection_activations));
        }
    );
    
    EXPECT_TRUE(results.test_passed) << "Emergency descent speed control test failed";
    
    std::cout << "Emergency Descent Speed Control Test Results:" << std::endl;
    std::cout << "  Emergency descent initiated: " << (emergency_descent_initiated ? "Yes" : "No") << std::endl;
    std::cout << "  Max descent rate: " << max_descent_rate_fpm << " fpm" << std::endl;
    std::cout << "  Speed exceedances: " << speed_exceedances << std::endl;
    std::cout << "  FEP active: " << (results.envelope_protection_triggered ? "Yes" : "No") << std::endl;
}

} // namespace test
} // namespace ap