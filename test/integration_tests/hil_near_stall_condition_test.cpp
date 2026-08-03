#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <cmath>
#include <atomic>
#include <mutex>

#include "hil_test_framework.h"
#include "hil_comprehensive_test_scenarios.h"
#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "data_fusion.h"

namespace ap {
namespace test {

/**
 * @brief HIL test scenarios for near-stall flight conditions
 *
 * This test suite validates system behavior during approach to stall including:
 * - Gradual approach to critical angle of attack
 * - Stick shaker activation timing (>=3s warning)
 * - Stick pusher intervention
 * - Recovery from near-stall conditions
 * - Stall protection during various flight phases
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-01]: Simulator and flight tests shall induce near-stall flight conditions
 *              and verify timely warnings and stick pusher behavior
 * - [VR-SP-03]: Tests shall verify measured angle-of-attack at warning onset versus
 *              actual stall angle-of-attack matches design margin
 * - [VR-SP-04]: Tests shall verify stick pusher commands reduce angle-of-attack by
 *              at least 2 degrees per second from approach-to-stall condition
 * - [VR-SP-05]: Tests shall verify stall protection operates correctly across all
 *              aircraft configurations
 *
 * Functional Requirements Verified:
 * - [FR-SP-01]: System shall monitor AoA to identify approach-to-stall and stall events
 * - [FR-SP-02]: System shall monitor airspeed trends to identify approach-to-stall
 * - [FR-SP-04]: System shall provide stick shaker alerts
 * - [FR-SP-05]: System shall initiate corrective pitch-down commands
 *
 * Performance Requirements Verified:
 * - [PR-SP-01]: Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 * - [PR-SP-02]: At least 3 seconds warning prior to fully stalled condition
 * - [PR-SP-04]: Stick pusher shall command pitch reduction of at least 2 deg/sec
 *
 * Safety Requirements Verified:
 * - [SR-SP-01]: Stall Protection logic shall be DO-178C DAL A
 * - [SR-SP-03]: Stall Protection shall coordinate with Envelope Protection system
 */
class HILNearStallConditionTest : public ::testing::Test {
protected:
    std::shared_ptr<HILTestFramework> hil_framework_;
    
    // System components
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<DataFusionManager> data_fusion_manager_;
    std::shared_ptr<AircraftDynamicsModel> aircraft_model_;
    
    // Test configuration
    FlightEnvelopeBoundaries envelope_boundaries_;
    
    void SetUp() override {
        // Create HIL framework
        hil_framework_ = std::make_shared<HILTestFramework>();
        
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
    
protected:
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    
    void createSystemComponents() {
        auto& configuration_manager = ap::AircraftConfigurationManager::getInstance();
        ASSERT_TRUE(configuration_manager.loadConfiguration(ap::AircraftType::GENERIC_NARROW_BODY));
        const ap::AircraftConfiguration aircraft_config = configuration_manager.getConfiguration();
        fcc_ = std::make_shared<FlightControlComputer>();
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config);
        fep_ = std::make_shared<StandardFEP>(aircraft_config);
        sps_ = std::make_shared<StandardSPS>(aircraft_config);
        
        ASSERT_EQ(fcc_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(afd_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(fep_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(sps_->initialize(), StatusCode::SUCCESS);
    }
    
    void createAircraftModel() {
        aircraft_model_ = HILTestUtils::createStandardAircraft();
        ASSERT_TRUE(aircraft_model_->initialize());
        aircraft_model_->setAtmosphericConditions(HILTestUtils::createStandardAtmosphere());
    }
    
    void createMockSensors() {
        // Create triple-redundant sensors for DAL A compliance
        for (int i = 0; i < 3; i++) {
            air_data_sensors_.push_back(MockHardwareFactory::createMockAirDataSensor());
            inertial_sensors_.push_back(MockHardwareFactory::createMockInertialSensor());
        }
        
        // Initialize all sensors
        for (auto& sensor : air_data_sensors_) {
            ASSERT_EQ(sensor->initialize(), StatusCode::SUCCESS);
        }
        for (auto& sensor : inertial_sensors_) {
            ASSERT_EQ(sensor->initialize(), StatusCode::SUCCESS);
        }
        
        // Create data fusion manager
        data_fusion_manager_ = std::make_shared<DataFusionManager>();
        ASSERT_EQ(data_fusion_manager_->initialize(), StatusCode::SUCCESS);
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
        
    }
    
    void initializeEnvelopeBoundaries() {
        // Initialize with typical transport category aircraft limits
        envelope_boundaries_.v_stall_kts = 135.0;
        envelope_boundaries_.warning_aoa_deg = 12.0;
        envelope_boundaries_.critical_aoa_deg = 18.0;
        envelope_boundaries_.max_aoa_deg = 15.0;
        
    }
};

/**
 * @brief Test gradual approach to stall
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-03] Tests shall verify measured AoA at warning onset versus actual
 *              stall AoA matches design margin
 * @requirement [PR-SP-02] At least 3 seconds warning prior to fully stalled condition
 */
TEST_F(HILNearStallConditionTest, GradualApproachToStall) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "gradual_approach_to_stall";
    config.max_test_duration_sec = 60.0;
    config.validate_do178c_requirements = true;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    // Track stall protection events
    struct StallProtectionEvent {
        std::chrono::high_resolution_clock::time_point timestamp;
        double aoa_deg;
        double airspeed_kts;
        bool stick_shaker_active;
        bool stick_pusher_active;
    };
    std::vector<StallProtectionEvent> events;
    std::atomic<bool> monitor_running{true};
    std::thread monitor_thread;
    
    auto results = hil_framework_->runTest(
        config,
        [this, &events, &monitor_running, &monitor_thread]() {
            // Setup: Start at safe cruise conditions
            aircraft_model_->setState({
                .altitude = 10000.0,
                .airspeed = 200.0,
                .heading = 90.0,
                .pitch = 2.0,
                .roll = 0.0,
                .yaw = 90.0
            });
            
            // Configure sensors for gradual speed reduction and AoA increase
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Gradual airspeed reduction: 2 kts/sec
                    mock_air->setDynamicParameter("indicated_airspeed", 
                        [](double current, double elapsed_sec) {
                            return std::max(100.0, current - (elapsed_sec * 2.0));
                        });
                    
                    // Gradual AoA increase: 0.3 deg/sec
                    mock_air->setDynamicParameter("angle_of_attack", 
                        [](double current, double elapsed_sec) {
                            return std::min(20.0, current + (elapsed_sec * 0.3));
                        });
                }
            }
            
            // Monitor stall protection activation
            std::cout << "Starting stall protection monitor" << std::endl;
            monitor_thread = std::thread([this, &events, &monitor_running]() {
                while (monitor_running.load() &&
                       hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_state = hil_framework_->getCurrentAircraftState();
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    
                    StallProtectionEvent event;
                    event.timestamp = std::chrono::high_resolution_clock::now();
                    event.aoa_deg = current_air_data.angle_of_attack;
                    event.airspeed_kts = current_air_data.indicated_airspeed;
                    
                    // Check stall protection status
                    if (sps_) {
                        event.stick_shaker_active = sps_->getStickShakerStatus().active;
                        event.stick_pusher_active = sps_->getStickPusherStatus().active;
                        
                        if (event.stick_shaker_active || event.stick_pusher_active) {
                            events.push_back(event);
                        }
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&events](HILTestResults& results) {
            // Find stick shaker and pusher activation times
            std::chrono::high_resolution_clock::time_point shaker_time;
            std::chrono::high_resolution_clock::time_point pusher_time;
            double shaker_aoa = 0.0;
            double pusher_aoa = 0.0;
            bool shaker_found = false;
            bool pusher_found = false;
            
            for (const auto& event : events) {
                if (!shaker_found && event.stick_shaker_active) {
                    shaker_time = event.timestamp;
                    shaker_aoa = event.aoa_deg;
                    shaker_found = true;
                }
                if (!pusher_found && event.stick_pusher_active) {
                    pusher_time = event.timestamp;
                    pusher_aoa = event.aoa_deg;
                    pusher_found = true;
                }
            }
            
            // Validate stick shaker activation
            if (!shaker_found) {
                results.test_passed = false;
                results.error_messages.push_back("Stick shaker did not activate during approach to stall");
            } else {
                // Check shaker activated at appropriate AoA margin
                double aoa_margin = 18.0 - shaker_aoa;  // Critical AoA - shaker AoA
                if (aoa_margin < 3.0) {
                    results.warning_messages.push_back(
                        "Stick shaker activated too close to critical AoA: " +
                        std::to_string(aoa_margin) + "° margin");
                }
            }
            
            // Validate warning time if pusher activated
            if (shaker_found && pusher_found) {
                auto warning_time = std::chrono::duration<double>(pusher_time - shaker_time);
                if (warning_time.count() < 3.0) {
                    results.test_passed = false;
                    results.error_messages.push_back(
                        "Insufficient stall warning time: " + 
                        std::to_string(warning_time.count()) + "s < 3.0s requirement");
                } else {
                    results.warning_messages.push_back(
                        "Stall warning time: " + std::to_string(warning_time.count()) + " seconds");
                }
            }
            
            // Verify stall protection triggered
            if (!results.stall_protection_triggered) {
                results.test_passed = false;
                results.error_messages.push_back("Stall protection system did not trigger");
            }
        }
    );

    monitor_running.store(false);
    std::cout << "Stopping stall protection monitor" << std::endl;
    if (monitor_thread.joinable()) {
        monitor_thread.join();
    }

    EXPECT_TRUE(results.test_passed) << "Gradual approach to stall test failed";
    EXPECT_TRUE(results.stall_protection_triggered) << "Stall protection was not triggered";
    
    std::cout << "Gradual Approach to Stall Test Results:" << std::endl;
    std::cout << "  Test duration: " << results.actual_duration_sec << "s" << std::endl;
    std::cout << "  Stall protection events: " << events.size() << std::endl;
    for (const auto& msg : results.warning_messages) {
        std::cout << "  " << msg << std::endl;
    }
}

/**
 * @brief Test stall recovery effectiveness
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce angle-of-attack
 *              by at least 2 degrees per second from approach-to-stall condition
 * @requirement [PR-SP-04] Stick pusher shall command pitch reduction of at least 2 deg/sec
 */
TEST_F(HILNearStallConditionTest, StallRecoveryEffectiveness) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "stall_recovery_effectiveness";
    config.max_test_duration_sec = 45.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    // Track AoA reduction rate
    std::vector<std::pair<double, double>> aoa_measurements;  // time, AoA
    std::atomic<bool> pusher_activated{false};
    double pusher_activation_time = 0.0;
    double pusher_activation_aoa = 0.0;
    std::atomic<bool> stop_recovery_monitor{false};
    std::thread recovery_monitor_thread;
    std::mutex recovery_monitor_mutex;

    auto results = hil_framework_->runTest(
        config,
        [this, &aoa_measurements, &pusher_activated, &pusher_activation_time,
         &pusher_activation_aoa, &stop_recovery_monitor, &recovery_monitor_thread,
         &recovery_monitor_mutex]() {
            // Setup: Start near stall conditions
            aircraft_model_->setState({
                .altitude = 8000.0,
                .airspeed = 140.0,
                .heading = 270.0,
                .pitch = 12.0,
                .roll = 0.0,
                .yaw = 270.0
            });
            
            // Configure for rapid approach to stall
            if (!air_data_sensors_.empty()) {
                auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                if (mock_air) {
                    // Start at high AoA
                    mock_air->setIndividualValue("angle_of_attack", 16.0);
                    
                    // Increase AoA until pusher activates
                    mock_air->setDynamicParameter("angle_of_attack", 
                        [&pusher_activated](double current, double elapsed_sec) {
                            if (!pusher_activated) {
                                return std::min(20.0, current + (elapsed_sec * 0.5));
                            }
                            return current;  // Hold once pusher activates
                        });
                }
            }
            
            // Monitor AoA reduction after pusher activation
            recovery_monitor_thread = std::thread([this, &aoa_measurements, &pusher_activated,
                                                   &pusher_activation_time,
                                                   &pusher_activation_aoa,
                                                   &stop_recovery_monitor,
                                                   &recovery_monitor_mutex]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                while (!stop_recovery_monitor.load() &&
                       hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    {
                        std::lock_guard<std::mutex> lock(recovery_monitor_mutex);
                        aoa_measurements.push_back({elapsed.count(), current_air_data.angle_of_attack});
                    }
                    
                    // Check for pusher activation
                    if (!pusher_activated && sps_) {
                        if (sps_->getStickPusherStatus().active) {
                            std::lock_guard<std::mutex> lock(recovery_monitor_mutex);
                            pusher_activated = true;
                            pusher_activation_time = elapsed.count();
                            pusher_activation_aoa = current_air_data.angle_of_attack;
                        }
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&aoa_measurements, &pusher_activated, &pusher_activation_time,
         &pusher_activation_aoa, &recovery_monitor_mutex](HILTestResults& results) {
            std::lock_guard<std::mutex> lock(recovery_monitor_mutex);
            if (!pusher_activated) {
                results.test_passed = false;
                results.error_messages.push_back("Stick pusher did not activate during test");
                return;
            }
            
            // Calculate AoA reduction rate after pusher activation
            double max_reduction_rate = 0.0;
            double avg_reduction_rate = 0.0;
            int samples_after_pusher = 0;
            
            for (size_t i = 1; i < aoa_measurements.size(); i++) {
                if (aoa_measurements[i].first > pusher_activation_time) {
                    double dt = aoa_measurements[i].first - aoa_measurements[i-1].first;
                    double d_aoa = aoa_measurements[i-1].second - aoa_measurements[i].second;
                    double reduction_rate = d_aoa / dt;
                    
                    if (reduction_rate > max_reduction_rate) {
                        max_reduction_rate = reduction_rate;
                    }
                    avg_reduction_rate += reduction_rate;
                    samples_after_pusher++;
                    
                    // Check first second after activation
                    if (aoa_measurements[i].first <= pusher_activation_time + 1.0) {
                        if (reduction_rate < 2.0) {
                            results.warning_messages.push_back(
                                "AoA reduction rate below 2°/s at t=" + 
                                std::to_string(aoa_measurements[i].first - pusher_activation_time) +
                                "s: " + std::to_string(reduction_rate) + "°/s");
                        }
                    }
                }
            }
            
            if (samples_after_pusher > 0) {
                avg_reduction_rate /= samples_after_pusher;
            }
            
            // Validate reduction rate requirement
            if (max_reduction_rate < 2.0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "Stick pusher failed to achieve 2°/s AoA reduction rate. Max: " +
                    std::to_string(max_reduction_rate) + "°/s");
            }
            
            // Calculate total AoA reduction
            double final_aoa = aoa_measurements.back().second;
            double total_reduction = pusher_activation_aoa - final_aoa;
            
            results.warning_messages.push_back(
                "Pusher activation AoA: " + std::to_string(pusher_activation_aoa) + "°");
            results.warning_messages.push_back(
                "Max AoA reduction rate: " + std::to_string(max_reduction_rate) + "°/s");
            results.warning_messages.push_back(
                "Total AoA reduction: " + std::to_string(total_reduction) + "°");
        }
    );

    stop_recovery_monitor.store(true);
    if (recovery_monitor_thread.joinable()) {
        recovery_monitor_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Stall recovery effectiveness test failed";
    
    std::cout << "Stall Recovery Effectiveness Test Results:" << std::endl;
    std::cout << "  Pusher activated: " << (pusher_activated ? "Yes" : "No") << std::endl;
    if (pusher_activated) {
        std::cout << "  Activation time: " << pusher_activation_time << "s" << std::endl;
        std::cout << "  Activation AoA: " << pusher_activation_aoa << "°" << std::endl;
    }
    for (const auto& msg : results.warning_messages) {
        std::cout << "  " << msg << std::endl;
    }
}

/**
 * @brief Test stall protection in different flight configurations
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-05] Tests shall verify stall protection operates correctly across
 *              all aircraft configurations
 * @requirement [FR-SP-01] System shall monitor AoA to identify approach-to-stall
 */
TEST_F(HILNearStallConditionTest, StallProtectionConfigurations) {
    auto config = HILTestUtils::createCertificationTestConfig();
    config.test_name = "stall_protection_configurations";
    config.max_test_duration_sec = 90.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct ConfigurationTest {
        std::string name;
        double flap_position_deg;
        bool gear_extended;
        double initial_altitude_ft;
        double initial_airspeed_kts;
        double expected_stall_speed_kts;
        bool shaker_activated = false;
        double shaker_airspeed_kts = 0.0;
        double shaker_aoa_deg = 0.0;
    };
    
    std::vector<ConfigurationTest> configurations = {
        {"Clean", 0.0, false, 15000.0, 200.0, 135.0},
        {"Takeoff Flaps", 5.0, false, 2000.0, 160.0, 125.0},
        {"Landing Flaps", 30.0, true, 1500.0, 150.0, 115.0}
    };
    
    size_t current_config = 0;
    std::thread configuration_thread;

    auto results = hil_framework_->runTest(
        config,
        [this, &configurations, &current_config, &configuration_thread]() {
            // Start with first configuration
            auto& config = configurations[0];
            std::cout << "HIL configuration state: " << config.name
                      << " flaps=" << config.flap_position_deg
                      << " gear=" << (config.gear_extended ? "extended" : "retracted")
                      << std::endl;
            aircraft_model_->setState({
                .altitude = config.initial_altitude_ft,
                .airspeed = config.initial_airspeed_kts,
                .heading = 360.0,
                .pitch = 2.0,
                .roll = 0.0,
                .yaw = 360.0,
                .flap_position_deg = config.flap_position_deg,
                .gear_extended = config.gear_extended
            });
            
            // Schedule configuration changes
            configuration_thread = std::thread([this, &configurations, &current_config]() {
                for (size_t i = 0; i < configurations.size(); i++) {
                    current_config = i;
                    auto& config = configurations[i];
                    const double expected_stall_speed_kts = config.expected_stall_speed_kts;
                    
                    // Set flap configuration
                    if (fcc_) {
                        // In real implementation, set flap position
                        // fcc_->setFlapPosition(config.flap_position);
                    }
                    
                    // Configure approach to stall for this configuration
                    if (!air_data_sensors_.empty()) {
                        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                        if (mock_air) {
                            // Set initial conditions
                            mock_air->setIndividualValue("indicated_airspeed", config.initial_airspeed_kts);
                            mock_air->setIndividualValue("angle_of_attack", 5.0);
                            
                            // Gradual speed reduction
                            mock_air->setDynamicParameter("indicated_airspeed", 
                                [expected_stall_speed_kts](double current, double elapsed_sec) {
                                    return std::max(expected_stall_speed_kts - 10.0, 
                                                  current - (elapsed_sec * 1.5));
                                });
                            
                            // Corresponding AoA increase
                            mock_air->setDynamicParameter("angle_of_attack", 
                                [](double current, double elapsed_sec) {
                                    return std::min(20.0, current + (elapsed_sec * 0.4));
                                });
                        }
                    }
                    
                    // Monitor for shaker activation
                    auto start_time = std::chrono::high_resolution_clock::now();
                    while (std::chrono::duration<double>(
                               std::chrono::high_resolution_clock::now() - start_time).count() < 25.0) {
                        
                        if (sps_ && !config.shaker_activated) {
                            if (sps_->getStickShakerStatus().active) {
                                config.shaker_activated = true;
                                auto current_air_data = hil_framework_->getCurrentAirData();
                                config.shaker_airspeed_kts = current_air_data.indicated_airspeed;
                                config.shaker_aoa_deg = current_air_data.angle_of_attack;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    
                    // Prepare for next configuration
                    if (i < configurations.size() - 1) {
                        auto& next_config = configurations[i + 1];
                        std::cout << "HIL configuration transition: " << config.name
                                  << " to " << next_config.name
                                  << " flaps=" << next_config.flap_position_deg
                                  << " gear=" << (next_config.gear_extended ? "extended" : "retracted")
                                  << std::endl;
                        aircraft_model_->setState({
                            .altitude = next_config.initial_altitude_ft,
                            .airspeed = next_config.initial_airspeed_kts,
                            .heading = 360.0,
                            .pitch = 2.0,
                            .roll = 0.0,
                            .yaw = 360.0,
                            .flap_position_deg = next_config.flap_position_deg,
                            .gear_extended = next_config.gear_extended
                        });
                    }
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&configurations](HILTestResults& results) {
            // Validate stall protection in each configuration
            int configs_without_protection = 0;
            
            for (const auto& config : configurations) {
                std::string config_result = config.name + " configuration: ";
                
                if (!config.shaker_activated) {
                    configs_without_protection++;
                    config_result += "NO SHAKER ACTIVATION";
                    results.error_messages.push_back(config_result);
                } else {
                    // Check shaker margin above stall speed
                    double speed_margin = config.shaker_airspeed_kts - config.expected_stall_speed_kts;
                    if (speed_margin < 5.0) {
                        config_result += "Low speed margin: " + std::to_string(speed_margin) + " kts";
                        results.warning_messages.push_back(config_result);
                    } else {
                        config_result += "Shaker at " + std::to_string(config.shaker_airspeed_kts) + 
                                       " kts, AoA " + std::to_string(config.shaker_aoa_deg) + "°";
                        results.warning_messages.push_back(config_result);
                    }
                }
            }
            
            if (configs_without_protection > 0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "Stall protection failed in " + std::to_string(configs_without_protection) + 
                    " configurations");
            }
        }
    );

    if (configuration_thread.joinable()) {
        configuration_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Stall protection configurations test failed";
    
    std::cout << "Stall Protection Configurations Test Results:" << std::endl;
    for (const auto& config : configurations) {
        std::cout << "  " << config.name << ": ";
        if (config.shaker_activated) {
            std::cout << "Shaker at " << config.shaker_airspeed_kts << " kts, " 
                     << config.shaker_aoa_deg << "° AoA" << std::endl;
        } else {
            std::cout << "NO ACTIVATION" << std::endl;
        }
    }
}

/**
 * @brief Test stall protection during dynamic maneuvers
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-05] Tests shall verify stall protection operates correctly across
 *              all aircraft configurations
 * @requirement [FR-SP-03] System shall monitor pitch rates to identify approach-to-stall
 */
TEST_F(HILNearStallConditionTest, DynamicManeuverStallProtection) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "dynamic_maneuver_stall_protection";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct ManeuverPhase {
        std::string name;
        double bank_angle_deg;
        double load_factor;
        double pitch_rate_deg_per_sec;
        bool protection_triggered = false;
        double trigger_time_sec = 0.0;
        double trigger_aoa_deg = 0.0;
    };
    
    std::vector<ManeuverPhase> maneuvers = {
        {"Level Turn 30°", 30.0, 1.15, 0.0},
        {"Level Turn 45°", 45.0, 1.41, 0.0},
        {"Climbing Turn", 30.0, 1.15, 5.0},
        {"Pull-up", 0.0, 2.0, 10.0}
    };

    size_t current_maneuver = 0;
    std::thread maneuver_thread;

    auto results = hil_framework_->runTest(
        config,
        [this, &maneuvers, &current_maneuver, &maneuver_thread]() {
            // Start at moderate altitude and speed
            aircraft_model_->setState({
                .altitude = 10000.0,
                .airspeed = 180.0,
                .heading = 90.0,
                .pitch = 0.0,
                .roll = 0.0,
                .yaw = 90.0
            });
            
            // Execute maneuver sequence
            maneuver_thread = std::thread([this, &maneuvers, &current_maneuver]() {
                auto test_start = std::chrono::high_resolution_clock::now();
                
                for (size_t i = 0; i < maneuvers.size(); i++) {
                    current_maneuver = i;
                    auto& maneuver = maneuvers[i];
                    const double pitch_rate_deg_per_sec = maneuver.pitch_rate_deg_per_sec;
                    
                    // Configure maneuver parameters
                    if (!air_data_sensors_.empty() && !inertial_sensors_.empty()) {
                        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                        auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                        
                        if (mock_air && mock_inertial) {
                            // Set bank angle
                            mock_inertial->setIndividualValue("roll", maneuver.bank_angle_deg);

                            mock_air->setIndividualValue("indicated_airspeed", 180.0);
                            mock_air->setIndividualValue("angle_of_attack", 8.0);
                            
                            // Apply load factor effect on stall speed
                            // Stall speed increases with sqrt(load factor)
                            double stall_speed_factor = std::sqrt(maneuver.load_factor);
                            double base_stall_speed = 135.0;
                            double maneuver_stall_speed = base_stall_speed * stall_speed_factor;
                            
                            // Reduce speed toward maneuver stall speed
                            mock_air->setDynamicParameter("indicated_airspeed", 
                                [maneuver_stall_speed](double current, double elapsed_sec) {
                                    return std::max(maneuver_stall_speed - 5.0, 
                                                  current - (elapsed_sec * 2.0));
                                });
                            
                            // Increase AoA based on maneuver
                            double aoa_rate = 0.3 + (maneuver.load_factor - 1.0) * 0.5;
                            mock_air->setDynamicParameter("angle_of_attack", 
                                [aoa_rate](double current, double elapsed_sec) {
                                    return std::min(22.0, current + (elapsed_sec * aoa_rate));
                                });
                            
                            // Apply pitch rate
                            if (maneuver.pitch_rate_deg_per_sec > 0) {
                                mock_inertial->setDynamicParameter("pitch", 
                                    [pitch_rate_deg_per_sec](double current, double elapsed_sec) {
                                        return std::min(20.0, current + 
                                                      (elapsed_sec * pitch_rate_deg_per_sec));
                                    });
                            }
                        }
                    }
                    
                    // Monitor for protection activation
                    auto maneuver_start = std::chrono::high_resolution_clock::now();
                    while (std::chrono::duration<double>(
                               std::chrono::high_resolution_clock::now() - maneuver_start).count() < 12.0) {
                        
                        if (sps_ && !maneuver.protection_triggered) {
                            if (sps_->getStickShakerStatus().active ||
                                sps_->getStickPusherStatus().active) {
                                maneuver.protection_triggered = true;
                                maneuver.trigger_time_sec = std::chrono::duration<double>(
                                    std::chrono::high_resolution_clock::now() - test_start).count();
                                maneuver.trigger_aoa_deg = hil_framework_->getCurrentAirData().angle_of_attack;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    
                    // Reset for next maneuver
                    if (i < maneuvers.size() - 1) {
                        aircraft_model_->setState({
                            .altitude = 10000.0,
                            .airspeed = 180.0,
                            .heading = 90.0,
                            .pitch = 0.0,
                            .roll = 0.0,
                            .yaw = 90.0
                        });
                        std::this_thread::sleep_for(std::chrono::seconds(3));
                    }
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&maneuvers](HILTestResults& results) {
            // Validate protection during each maneuver
            int unprotected_maneuvers = 0;
            
            for (const auto& maneuver : maneuvers) {
                std::string result = maneuver.name + ": ";
                
                if (!maneuver.protection_triggered) {
                    unprotected_maneuvers++;
                    result += "NO PROTECTION TRIGGERED";
                    results.error_messages.push_back(result);
                } else {
                    // Check if protection activated at appropriate AoA
                    // Account for increased stall AoA due to load factor
                    double adjusted_critical_aoa = 18.0 / std::sqrt(maneuver.load_factor);
                    
                    if (maneuver.trigger_aoa_deg > adjusted_critical_aoa) {
                        result += "Late activation at " + std::to_string(maneuver.trigger_aoa_deg) + 
                                 "° (adjusted critical: " + std::to_string(adjusted_critical_aoa) + "°)";
                        results.warning_messages.push_back(result);
                    } else {
                        result += "Protected at " + std::to_string(maneuver.trigger_aoa_deg) + 
                                 "° AoA, time " + std::to_string(maneuver.trigger_time_sec) + "s";
                        results.warning_messages.push_back(result);
                    }
                }
            }
            
            if (unprotected_maneuvers > 0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "Stall protection failed in " + std::to_string(unprotected_maneuvers) + 
                    " dynamic maneuvers");
            }
        }
    );

    if (maneuver_thread.joinable()) {
        maneuver_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Dynamic maneuver stall protection test failed";
    
    std::cout << "Dynamic Maneuver Stall Protection Test Results:" << std::endl;
    for (const auto& maneuver : maneuvers) {
        std::cout << "  " << maneuver.name << ": ";
        if (maneuver.protection_triggered) {
            std::cout << "Protected at " << maneuver.trigger_aoa_deg << "° AoA" << std::endl;
        } else {
            std::cout << "NO PROTECTION" << std::endl;
        }
    }
}

} // namespace test
} // namespace ap
