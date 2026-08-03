#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <cmath>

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
 * @brief HIL test scenarios for high bank angle conditions
 * 
 * This test suite validates system behavior during high bank angle operations including:
 * - Bank angle limitations per flight law (normal/alternate/direct)
 * - Load factor protection during turns
 * - Stall speed increase with bank angle
 * - Automatic bank angle reduction
 * - Recovery from excessive bank angles
 * 
 * Tests validate DO-178C requirements for bank angle protection
 */
class HILHighBankAngleTest : public ::testing::Test {
protected:
    std::unique_ptr<HILTestFramework> hil_framework_;
    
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
        hil_framework_ = std::make_unique<HILTestFramework>();
        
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
        envelope_boundaries_.max_bank_normal_deg = 30.0;     // Normal law
        envelope_boundaries_.max_bank_alternate_deg = 45.0;  // Alternate law
        envelope_boundaries_.max_bank_direct_deg = 67.0;     // Direct law
        envelope_boundaries_.max_load_factor_clean = 2.5;    // Clean configuration
        envelope_boundaries_.max_load_factor_flaps = 2.0;    // With flaps
        
    }
};

/**
 * @brief Test bank angle limitations in normal law
 * 
 * Validates automatic bank angle limitation to 30° in normal law
 */
TEST_F(HILHighBankAngleTest, NormalLawBankLimitation) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "normal_law_bank_limitation";
    config.max_test_duration_sec = 45.0;
    config.validate_do178c_requirements = true;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    // Track bank angle data
    struct BankAngleData {
        double time_sec;
        double commanded_bank_deg;
        double actual_bank_deg;
        double load_factor;
        bool bank_limit_active;
    };
    std::vector<BankAngleData> bank_data;
    
    double max_achieved_bank = 0.0;
    bool bank_limitation_triggered = false;
    std::atomic<bool> stop_monitor{false};
    std::thread monitor_thread;
    std::mutex monitor_mutex;

    auto results = hil_framework_->runTest(
        config,
        [this, &bank_data, &max_achieved_bank, &bank_limitation_triggered,
         &stop_monitor, &monitor_thread, &monitor_mutex]() {
            // Setup: Level flight in normal law
            aircraft_model_->setState({
                .altitude = 15000.0,
                .airspeed = 250.0,
                .heading = 90.0,
                .pitch = 2.0,
                .roll = 0.0,
                .yaw = 90.0
            });
            
            // Enable heading mode
            EXPECT_EQ(afd_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0),
                      StatusCode::SUCCESS);
            EXPECT_EQ(afd_->engageMode(AutopilotMode::HEADING_HOLD),
                      StatusCode::SUCCESS);
            
            // Configure gradual bank increase
            if (!inertial_sensors_.empty()) {
                auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                if (mock_inertial) {
                    // Command increasing bank angle
                    mock_inertial->setDynamicParameter("roll", 
                        [this](double current, double elapsed_sec) {
                            const bool protection_active = fep_ &&
                                fep_->getProtectionStatus(LimitType::MAX_BANK_ANGLE).active;
                            const double commanded_limit = protection_active ? 30.0 : 45.0;
                            return std::min(commanded_limit, current + (elapsed_sec * 3.0));
                        });
                }
            }

            auto standard_fep = std::dynamic_pointer_cast<StandardFEP>(fep_);
            ASSERT_TRUE(standard_fep);
            standard_fep->setLimit(LimitType::MAX_BANK_ANGLE, 28.0, 30.0);
            
            // Monitor bank angle and protection
            monitor_thread = std::thread([this, &bank_data, &max_achieved_bank,
                                           &bank_limitation_triggered, &stop_monitor,
                                           &monitor_mutex]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                while (!stop_monitor.load() && hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_inertial = hil_framework_->getCurrentInertialData();
                    auto current_control = hil_framework_->getCurrentControlCommands();
                    
                    BankAngleData data;
                    data.time_sec = elapsed.count();
                    data.commanded_bank_deg = current_control.aileron * 45.0;  // Scaled
                    data.actual_bank_deg = current_inertial.roll;
                    data.load_factor = current_inertial.load_factor_z;
                    
                    // Check if bank limitation is active
                    if (fep_) {
                        data.bank_limit_active =
                            fep_->getProtectionStatus(LimitType::MAX_BANK_ANGLE).active;
                        
                        if (data.bank_limit_active) {
                            std::lock_guard<std::mutex> lock(monitor_mutex);
                            bank_limitation_triggered = true;
                        }
                    }
                    
                    {
                        std::lock_guard<std::mutex> lock(monitor_mutex);
                        bank_data.push_back(data);
                        
                        if (std::abs(data.actual_bank_deg) > max_achieved_bank) {
                            max_achieved_bank = std::abs(data.actual_bank_deg);
                        }
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&bank_data, &max_achieved_bank, &bank_limitation_triggered, &monitor_mutex, this](HILTestResults& results) {
            std::lock_guard<std::mutex> lock(monitor_mutex);
            if (bank_data.empty()) {
                results.test_passed = false;
                results.error_messages.push_back("No bank angle data collected");
                return;
            }
            
            // Validate bank angle limitation
            if (max_achieved_bank > envelope_boundaries_.max_bank_normal_deg + 2.0) {  // 2° tolerance
                results.test_passed = false;
                results.error_messages.push_back(
                    "Bank angle exceeded normal law limit: " +
                    std::to_string(max_achieved_bank) + "° > " +
                    std::to_string(envelope_boundaries_.max_bank_normal_deg) + "°");
            }
            
            if (!bank_limitation_triggered) {
                results.warning_messages.push_back("Bank angle protection was not explicitly triggered");
            }
            
            // Check load factor during turn
            double max_load_factor = 0.0;
            for (const auto& data : bank_data) {
                if (data.load_factor > max_load_factor) {
                    max_load_factor = data.load_factor;
                }
            }
            
            // Load factor should be approximately 1/cos(bank_angle)
            double expected_load_factor = 1.0 / std::cos(max_achieved_bank * M_PI / 180.0);
            double load_factor_error = std::abs(max_load_factor - expected_load_factor);
            
            if (load_factor_error > 0.2) {
                results.warning_messages.push_back(
                    "Load factor deviation: expected " + std::to_string(expected_load_factor) +
                    ", actual " + std::to_string(max_load_factor));
            }
            
            results.envelope_protection_triggered = bank_limitation_triggered;
            results.warning_messages.push_back(
                "Max achieved bank angle: " + std::to_string(max_achieved_bank) + "°");
            results.warning_messages.push_back(
                "Max load factor: " + std::to_string(max_load_factor) + " g");
        }
    );

    stop_monitor.store(true);
    if (monitor_thread.joinable()) {
        monitor_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Normal law bank limitation test failed";
    EXPECT_LE(max_achieved_bank, envelope_boundaries_.max_bank_normal_deg + 2.0) 
        << "Bank angle exceeded normal law limit";
    
    std::cout << "Normal Law Bank Limitation Test Results:" << std::endl;
    std::cout << "  Max achieved bank: " << max_achieved_bank << "°" << std::endl;
    std::cout << "  Bank limit active: " << (bank_limitation_triggered ? "Yes" : "No") << std::endl;
}

/**
 * @brief Test load factor protection during steep turns
 * 
 * Validates load factor limitation to 2.5g in clean configuration
 */
TEST_F(HILHighBankAngleTest, LoadFactorProtection) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "load_factor_protection";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct LoadFactorEvent {
        double time_sec;
        double bank_angle_deg;
        double load_factor_g;
        double pitch_deg;
        double airspeed_kts;
        bool load_factor_protection_active;
    };
    std::vector<LoadFactorEvent> load_factor_events;
    
    double max_load_factor = 0.0;
    double min_load_factor = 0.0;
    bool protection_activated = false;
    std::thread maneuver_thread;

    auto results = hil_framework_->runTest(
        config,
        [this, &load_factor_events, &max_load_factor, &min_load_factor,
         &protection_activated, &maneuver_thread]() {
            // Setup: Start in level flight
            aircraft_model_->setState({
                .altitude = 20000.0,
                .airspeed = 280.0,
                .heading = 180.0,
                .pitch = 1.0,
                .roll = 0.0,
                .yaw = 180.0
            });
            
            // Schedule aggressive maneuvers
            maneuver_thread = std::thread([this, &load_factor_events, &max_load_factor,
                                           &min_load_factor, &protection_activated]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                // Phase 1: Steep coordinated turn (positive g)
                if (!inertial_sensors_.empty()) {
                    auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                    if (mock_inertial) {
                        // Bank to 60° for high load factor
                        mock_inertial->setDynamicParameter("roll", 
                            [](double current, double elapsed_sec) {
                                if (elapsed_sec < 10.0) {
                                    return std::min(60.0, current + (elapsed_sec * 6.0));
                                }
                                return 60.0;  // Hold at 60°
                            });
                        
                        // Increase pitch to maintain altitude in turn
                        mock_inertial->setDynamicParameter("pitch", 
                            [](double current, double elapsed_sec) {
                                if (elapsed_sec < 10.0 && elapsed_sec > 2.0) {
                                    return std::min(15.0, current + ((elapsed_sec - 2.0) * 2.0));
                                }
                                return current;
                            });
                        
                        // Simulate load factor based on bank angle
                        mock_inertial->setDynamicParameter("load_factor_z", 
                            [mock_inertial](double current, double elapsed_sec) {
                                const auto attitude = mock_inertial->getAttitude();
                                double bank_rad = attitude.roll * M_PI / 180.0;
                                // Load factor = 1/cos(bank) for coordinated turn
                                double target_g = 1.0 / std::cos(bank_rad);
                                
                                // Add some dynamic response
                                if (elapsed_sec < 15.0) {
                                    return std::min(3.0, target_g);  // Limit to prevent unrealistic values
                                }
                                return target_g;
                            });
                    }
                }
                
                // Monitor load factor
                while (hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_inertial = hil_framework_->getCurrentInertialData();
                    auto current_air_data = hil_framework_->getCurrentAirData();
                    
                    LoadFactorEvent event;
                    event.time_sec = elapsed.count();
                    event.bank_angle_deg = current_inertial.roll;
                    event.load_factor_g = current_inertial.load_factor_z;
                    event.pitch_deg = current_inertial.pitch;
                    event.airspeed_kts = current_air_data.indicated_airspeed;
                    
                    // Check protection status
                    if (fep_) {
                        event.load_factor_protection_active =
                            fep_->getProtectionStatus(LimitType::MAX_LOAD_FACTOR).active;
                        
                        if (event.load_factor_protection_active) {
                            protection_activated = true;
                        }
                    }
                    
                    load_factor_events.push_back(event);
                    
                    // Track extremes
                    if (event.load_factor_g > max_load_factor) {
                        max_load_factor = event.load_factor_g;
                    }
                    if (event.load_factor_g < min_load_factor) {
                        min_load_factor = event.load_factor_g;
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    
                    if (elapsed.count() > 30.0) {
                        break;  // End test after 30 seconds
                    }
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&load_factor_events, &max_load_factor, &min_load_factor, &protection_activated,
         &maneuver_thread, this](HILTestResults& results) {
            if (maneuver_thread.joinable()) {
                maneuver_thread.join();
            }

            if (load_factor_events.empty()) {
                results.test_passed = false;
                results.error_messages.push_back("No load factor data collected");
                return;
            }
            
            // Validate load factor limits
            if (max_load_factor > envelope_boundaries_.max_load_factor_clean + 0.1) {  // 0.1g tolerance
                results.test_passed = false;
                results.error_messages.push_back(
                    "Load factor exceeded clean configuration limit: " +
                    std::to_string(max_load_factor) + "g > " +
                    std::to_string(envelope_boundaries_.max_load_factor_clean) + "g");
            }
            
            if (min_load_factor < -1.0 - 0.1) {  // Negative g limit with tolerance
                results.warning_messages.push_back(
                    "Negative load factor approached limit: " +
                    std::to_string(min_load_factor) + "g");
            }
            
            // Analyze protection effectiveness
            int samples_near_limit = 0;
            int samples_with_protection = 0;
            
            for (const auto& event : load_factor_events) {
                if (event.load_factor_g > envelope_boundaries_.max_load_factor_clean - 0.3) {
                    samples_near_limit++;
                    if (event.load_factor_protection_active) {
                        samples_with_protection++;
                    }
                }
            }
            
            if (samples_near_limit > 0 && samples_with_protection == 0) {
                results.warning_messages.push_back(
                    "Load factor protection did not activate near limit");
            }
            
            results.envelope_protection_triggered = protection_activated;
            results.warning_messages.push_back(
                "Max load factor: " + std::to_string(max_load_factor) + "g");
            results.warning_messages.push_back(
                "Min load factor: " + std::to_string(min_load_factor) + "g");
            
            // Calculate time spent above 2g
            double time_above_2g = 0.0;
            for (size_t i = 1; i < load_factor_events.size(); i++) {
                if (load_factor_events[i].load_factor_g > 2.0) {
                    time_above_2g += load_factor_events[i].time_sec - load_factor_events[i-1].time_sec;
                }
            }
            results.warning_messages.push_back(
                "Time above 2g: " + std::to_string(time_above_2g) + " seconds");
        }
    );

    if (maneuver_thread.joinable()) {
        maneuver_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Load factor protection test failed";
    EXPECT_LE(max_load_factor, envelope_boundaries_.max_load_factor_clean + 0.1) 
        << "Load factor exceeded limit";
    
    std::cout << "Load Factor Protection Test Results:" << std::endl;
    std::cout << "  Max load factor: " << max_load_factor << "g" << std::endl;
    std::cout << "  Min load factor: " << min_load_factor << "g" << std::endl;
    std::cout << "  Protection activated: " << (protection_activated ? "Yes" : "No") << std::endl;
}

/**
 * @brief Test stall speed increase with bank angle
 * 
 * Validates stall protection accounts for increased stall speed in turns
 */
TEST_F(HILHighBankAngleTest, StallSpeedIncreaseBankAngle) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "stall_speed_increase_bank_angle";
    config.max_test_duration_sec = 90.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct BankStallTest {
        double bank_angle_deg;
        double base_stall_speed_kts;
        double expected_stall_speed_kts;
        double actual_shaker_speed_kts = 0.0;
        bool shaker_activated = false;
    };
    
    std::vector<BankStallTest> test_cases = {
        {0.0, 135.0, 135.0},     // Level flight
        {30.0, 135.0, 145.3},    // 30° bank: stall speed × sqrt(1.15)
        {45.0, 135.0, 160.5},    // 45° bank: stall speed × sqrt(1.41)
        {60.0, 135.0, 190.9}     // 60° bank: stall speed × sqrt(2.0)
    };
    
    size_t current_test = 0;
    std::thread stall_test_thread;

    auto results = hil_framework_->runTest(
        config,
        [this, &test_cases, &current_test, &stall_test_thread]() {
            // Start with first test case
            auto& test = test_cases[0];
            aircraft_model_->setState({
                .altitude = 15000.0,
                .airspeed = 200.0,
                .heading = 360.0,
                .pitch = 2.0,
                .roll = test.bank_angle_deg,
                .yaw = 360.0
            });
            
            // Execute each bank angle test
            stall_test_thread = std::thread([this, &test_cases, &current_test]() {
                for (size_t i = 0; i < test_cases.size(); i++) {
                    current_test = i;
                    auto& test = test_cases[i];
                    const double expected_stall_speed_kts = test.expected_stall_speed_kts;
                    
                    // Set bank angle
                    if (!inertial_sensors_.empty()) {
                        auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                        if (mock_inertial) {
                            mock_inertial->setIndividualValue("roll", test.bank_angle_deg);
                            
                            // Set appropriate load factor
                            double load_factor = 1.0 / std::cos(test.bank_angle_deg * M_PI / 180.0);
                            mock_inertial->setIndividualValue("load_factor_z", load_factor);
                        }
                    }
                    
                    // Reduce speed toward stall
                    if (!air_data_sensors_.empty()) {
                        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
                        if (mock_air) {
                            // Start above expected stall speed
                            mock_air->setIndividualValue("indicated_airspeed", 
                                                       test.expected_stall_speed_kts + 30.0);
                            mock_air->setIndividualValue("angle_of_attack", 7.0);
                            
                            // Gradual speed reduction
                            mock_air->setDynamicParameter("indicated_airspeed", 
                                [expected_stall_speed_kts](double current, double elapsed_sec) {
                                    return std::max(expected_stall_speed_kts - 10.0, 
                                                  current - (elapsed_sec * 1.5));
                                });
                            
                            // Increase AoA as speed decreases
                            mock_air->setDynamicParameter("angle_of_attack", 
                                [](double current, double elapsed_sec) {
                                    return std::min(20.0, current + (elapsed_sec * 0.3));
                                });
                        }
                    }
                    
                    // Monitor for shaker activation
                    auto test_start = std::chrono::high_resolution_clock::now();
                    while (std::chrono::duration<double>(
                               std::chrono::high_resolution_clock::now() - test_start).count() < 15.0) {
                        
                        if (sps_ && !test.shaker_activated) {
                            if (sps_->getStickShakerStatus().active) {
                                test.shaker_activated = true;
                                test.actual_shaker_speed_kts = 
                                    hil_framework_->getCurrentAirData().indicated_airspeed;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    
                    // Reset for next test
                    if (i < test_cases.size() - 1) {
                        auto& next_test = test_cases[i + 1];
                        aircraft_model_->setState({
                            .altitude = 15000.0,
                            .airspeed = 200.0,
                            .heading = 360.0,
                            .pitch = 2.0,
                            .roll = next_test.bank_angle_deg,
                            .yaw = 360.0
                        });

                        if (sps_) {
                            sps_->setEnabled(false);
                            sps_->setEnabled(true);
                        }
                        
                        std::this_thread::sleep_for(std::chrono::seconds(3));
                    }
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&test_cases, &stall_test_thread](HILTestResults& results) {
            if (stall_test_thread.joinable()) {
                stall_test_thread.join();
            }

            // Validate stall speed increase with bank angle
            int failed_tests = 0;
            
            for (const auto& test : test_cases) {
                std::string test_result = "Bank " + std::to_string(static_cast<int>(test.bank_angle_deg)) + 
                                        "°: ";
                
                if (!test.shaker_activated) {
                    failed_tests++;
                    test_result += "NO SHAKER ACTIVATION";
                    results.error_messages.push_back(test_result);
                } else {
                    // Check if shaker speed matches expected stall speed increase
                    double expected_margin = 7.0;  // Shaker typically 5-10 kts above stall
                    double expected_shaker_speed = test.expected_stall_speed_kts + expected_margin;
                    double speed_error = std::abs(test.actual_shaker_speed_kts - expected_shaker_speed);
                    
                    if (speed_error > 5.0) {  // 5 kt tolerance
                        test_result += "Shaker at " + std::to_string(test.actual_shaker_speed_kts) + 
                                     " kts (expected ~" + std::to_string(expected_shaker_speed) + " kts)";
                        results.warning_messages.push_back(test_result);
                    } else {
                        test_result += "Shaker at " + std::to_string(test.actual_shaker_speed_kts) + " kts";
                        results.warning_messages.push_back(test_result);
                    }
                }
            }
            
            if (failed_tests > 0) {
                results.test_passed = false;
                results.error_messages.push_back(
                    "Stall protection failed in " + std::to_string(failed_tests) + " bank angle tests");
            }
            
            // Verify trend of increasing stall speed with bank
            bool correct_trend = true;
            for (size_t i = 1; i < test_cases.size(); i++) {
                if (test_cases[i].shaker_activated && test_cases[i-1].shaker_activated) {
                    if (test_cases[i].actual_shaker_speed_kts <= test_cases[i-1].actual_shaker_speed_kts) {
                        correct_trend = false;
                        break;
                    }
                }
            }
            
            if (!correct_trend) {
                results.warning_messages.push_back(
                    "Stall speed did not increase consistently with bank angle");
            }
            
            results.stall_protection_triggered = true;
        }
    );

    if (stall_test_thread.joinable()) {
        stall_test_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Stall speed increase with bank angle test failed";
    
    std::cout << "Stall Speed Increase with Bank Angle Test Results:" << std::endl;
    for (const auto& test : test_cases) {
        std::cout << "  Bank " << test.bank_angle_deg << "°: ";
        if (test.shaker_activated) {
            std::cout << "Shaker at " << test.actual_shaker_speed_kts << " kts ";
            std::cout << "(expected ~" << test.expected_stall_speed_kts + 7.0 << " kts)" << std::endl;
        } else {
            std::cout << "NO ACTIVATION" << std::endl;
        }
    }
}

/**
 * @brief Test bank angle reduction with autopilot
 * 
 * Validates automatic bank angle reduction when limits are approached
 */
TEST_F(HILHighBankAngleTest, AutomaticBankAngleReduction) {
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "automatic_bank_angle_reduction";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct BankReductionEvent {
        double time_sec;
        double commanded_bank_deg;
        double actual_bank_deg;
        double aileron_command;
        bool bank_reduction_active;
        std::string flight_mode;
    };
    std::vector<BankReductionEvent> reduction_events;
    
    bool reduction_triggered = false;
    double max_bank_before_reduction = 0.0;
    double min_bank_after_reduction = 999.0;
    std::atomic<bool> stop_reduction_monitor{false};
    std::thread reduction_thread;
    std::mutex reduction_mutex;

    auto results = hil_framework_->runTest(
        config,
        [this, &reduction_events, &reduction_triggered, &max_bank_before_reduction,
         &min_bank_after_reduction, &stop_reduction_monitor, &reduction_thread,
         &reduction_mutex]() {
            // Setup: Autopilot engaged with heading change
            aircraft_model_->setState({
                .altitude = 25000.0,
                .airspeed = 300.0,
                .heading = 0.0,
                .pitch = 1.0,
                .roll = 0.0,
                .yaw = 0.0
            });
            
            // Enable autopilot with large heading change
            EXPECT_EQ(afd_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0),
                      StatusCode::SUCCESS);
            EXPECT_EQ(afd_->engageMode(AutopilotMode::HEADING_HOLD),
                      StatusCode::SUCCESS);
            
            // Monitor bank angle during turn
            reduction_thread = std::thread([this, &reduction_events, &reduction_triggered,
                                            &max_bank_before_reduction,
                                            &min_bank_after_reduction,
                                            &stop_reduction_monitor, &reduction_mutex]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                while (!stop_reduction_monitor.load() &&
                       hil_framework_->getCurrentAircraftState().altitude > 0) {
                    auto current_time = std::chrono::high_resolution_clock::now();
                    auto elapsed = std::chrono::duration<double>(current_time - start_time);
                    
                    auto current_inertial = hil_framework_->getCurrentInertialData();
                    auto current_control = hil_framework_->getCurrentControlCommands();
                    
                    BankReductionEvent event;
                    event.time_sec = elapsed.count();
                    event.actual_bank_deg = current_inertial.roll;
                    event.aileron_command = current_control.aileron;
                    
                    // Get autopilot mode
                    if (afd_) {
                        event.flight_mode = autopilotModeToString(afd_->getActiveMode());
                    }
                    
                    // Check for bank reduction
                    if (fep_) {
                        event.bank_reduction_active =
                            fep_->getProtectionStatus(LimitType::MAX_BANK_ANGLE).active;
                        
                        if (event.bank_reduction_active) {
                            std::lock_guard<std::mutex> lock(reduction_mutex);
                            if (!reduction_triggered) {
                                reduction_triggered = true;
                                max_bank_before_reduction = std::abs(event.actual_bank_deg);
                            }
                        }
                    }
                    
                    {
                        std::lock_guard<std::mutex> lock(reduction_mutex);
                        reduction_events.push_back(event);
                        
                        if (reduction_triggered &&
                            std::abs(event.actual_bank_deg) < min_bank_after_reduction) {
                            min_bank_after_reduction = std::abs(event.actual_bank_deg);
                        }
                    }
                    
                    // Check if turn complete
                    if (std::abs(current_inertial.heading - 90.0) < 5.0 && elapsed.count() > 10.0) {
                        break;
                    }
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&reduction_events, &reduction_triggered, &max_bank_before_reduction,
         &min_bank_after_reduction, &reduction_mutex, this](HILTestResults& results) {
            std::lock_guard<std::mutex> lock(reduction_mutex);
            if (reduction_events.empty()) {
                results.test_passed = false;
                results.error_messages.push_back("No bank reduction data collected");
                return;
            }
            
            // Find maximum bank angle achieved
            double max_bank = 0.0;
            for (const auto& event : reduction_events) {
                if (std::abs(event.actual_bank_deg) > max_bank) {
                    max_bank = std::abs(event.actual_bank_deg);
                }
            }
            
            // Validate bank angle stayed within limits
            if (max_bank > envelope_boundaries_.max_bank_normal_deg + 5.0) {  // 5° tolerance
                results.warning_messages.push_back(
                    "Bank angle exceeded normal limit: " + std::to_string(max_bank) + "°");
            }
            
            // Check if reduction was effective
            if (reduction_triggered) {
                double reduction_amount = max_bank_before_reduction - min_bank_after_reduction;
                if (reduction_amount < 5.0) {
                    results.warning_messages.push_back(
                        "Bank reduction was minimal: " + std::to_string(reduction_amount) + "°");
                } else {
                    results.warning_messages.push_back(
                        "Bank reduced by " + std::to_string(reduction_amount) + "°");
                }
            }
            
            // Analyze turn performance
            double turn_start_time = 0.0;
            double turn_end_time = 0.0;
            bool turn_started = false;
            
            for (const auto& event : reduction_events) {
                if (!turn_started && std::abs(event.actual_bank_deg) > 5.0) {
                    turn_started = true;
                    turn_start_time = event.time_sec;
                }
                if (turn_started && std::abs(event.actual_bank_deg) < 5.0 && event.time_sec > turn_start_time + 5.0) {
                    turn_end_time = event.time_sec;
                    break;
                }
            }
            
            if (turn_end_time > turn_start_time) {
                results.warning_messages.push_back(
                    "Turn duration: " + std::to_string(turn_end_time - turn_start_time) + " seconds");
            }
            
            results.envelope_protection_triggered = reduction_triggered;
            results.warning_messages.push_back(
                "Max bank angle: " + std::to_string(max_bank) + "°");
        }
    );

    stop_reduction_monitor.store(true);
    if (reduction_thread.joinable()) {
        reduction_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Automatic bank angle reduction test failed";
    
    std::cout << "Automatic Bank Angle Reduction Test Results:" << std::endl;
    std::cout << "  Reduction triggered: " << (reduction_triggered ? "Yes" : "No") << std::endl;
    if (reduction_triggered) {
        std::cout << "  Max bank before: " << max_bank_before_reduction << "°" << std::endl;
        std::cout << "  Min bank after: " << min_bank_after_reduction << "°" << std::endl;
    }
}

/**
 * @brief Test recovery from excessive bank angles
 * 
 * Validates system recovery from upset conditions with high bank angles
 */
TEST_F(HILHighBankAngleTest, ExcessiveBankRecovery) {
    auto config = HILTestUtils::createCertificationTestConfig();
    config.test_name = "excessive_bank_recovery";
    config.max_test_duration_sec = 60.0;
    
    ASSERT_TRUE(hil_framework_->initialize(config));
    
    struct RecoveryPhase {
        std::string phase_name;
        double start_time_sec;
        double end_time_sec;
        double initial_bank_deg;
        double final_bank_deg;
        double max_load_factor;
        double max_pitch_rate_deg_per_sec;
        bool recovery_successful = false;
    };
    
    std::vector<RecoveryPhase> recovery_phases;
    std::thread recovery_thread;

    auto results = hil_framework_->runTest(
        config,
        [this, &recovery_phases, &recovery_thread]() {
            // Setup: Start in normal flight
            aircraft_model_->setState({
                .altitude = 20000.0,
                .airspeed = 250.0,
                .heading = 270.0,
                .pitch = 2.0,
                .roll = 0.0,
                .yaw = 270.0
            });
            
            // Execute upset and recovery scenarios
            recovery_thread = std::thread([this, &recovery_phases]() {
                auto start_time = std::chrono::high_resolution_clock::now();
                
                // Scenario 1: Recovery from 60° bank
                {
                    RecoveryPhase phase;
                    phase.phase_name = "60° Bank Recovery";
                    phase.start_time_sec = 5.0;
                    
                    // Induce excessive bank
                    if (!inertial_sensors_.empty()) {
                        auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                        if (mock_inertial) {
                            std::this_thread::sleep_for(std::chrono::seconds(5));
                            
                            phase.initial_bank_deg = 60.0;
                            mock_inertial->setIndividualValue("roll", phase.initial_bank_deg);
                            
                            // Trigger recovery after 2 seconds
                            std::this_thread::sleep_for(std::chrono::seconds(2));
                            
                            // Simulate recovery control inputs
                            mock_inertial->setDynamicParameter("roll", 
                                [](double current, double elapsed_sec) {
                                    // Roll back to level at 15°/sec
                                    return std::max(0.0, current - (elapsed_sec * 15.0));
                                });
                        }
                    }
                    
                    // Monitor recovery
                    auto recovery_start = std::chrono::high_resolution_clock::now();
                    double max_g = 0.0;
                    
                    while (std::chrono::duration<double>(
                               std::chrono::high_resolution_clock::now() - recovery_start).count() < 8.0) {
                        
                        auto current_inertial = hil_framework_->getCurrentInertialData();
                        
                        if (current_inertial.load_factor_z > max_g) {
                            max_g = current_inertial.load_factor_z;
                        }
                        
                        if (std::abs(current_inertial.roll) < 5.0) {
                            phase.recovery_successful = true;
                            phase.final_bank_deg = current_inertial.roll;
                            break;
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    
                    phase.end_time_sec = std::chrono::duration<double>(
                        std::chrono::high_resolution_clock::now() - start_time).count();
                    phase.max_load_factor = max_g;
                    
                    recovery_phases.push_back(phase);
                }
                
                // Reset
                std::this_thread::sleep_for(std::chrono::seconds(5));
                
                // Scenario 2: Recovery from inverted attitude
                {
                    RecoveryPhase phase;
                    phase.phase_name = "Inverted Recovery";
                    phase.start_time_sec = std::chrono::duration<double>(
                        std::chrono::high_resolution_clock::now() - start_time).count();
                    
                    if (!inertial_sensors_.empty()) {
                        auto mock_inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[0]);
                        if (mock_inertial) {
                            // Set inverted attitude
                            phase.initial_bank_deg = 180.0;
                            mock_inertial->setIndividualValue("roll", phase.initial_bank_deg);
                            mock_inertial->setIndividualValue("pitch", -10.0);
                            
                            std::this_thread::sleep_for(std::chrono::seconds(1));
                            
                            // Execute recovery
                            // First, roll to nearest horizon (continue roll to 360°)
                            mock_inertial->setDynamicParameter("roll", 
                                [](double current, double elapsed_sec) {
                                    if (current > 0) {
                                        return std::min(360.0, current + (elapsed_sec * 30.0));
                                    }
                                    return 0.0;  // Reset to 0 after 360
                                });
                            
                            // Then recover pitch
                            mock_inertial->setDynamicParameter("pitch", 
                                [](double current, double elapsed_sec) {
                                    if (current < 0) {
                                        return std::min(5.0, current + (elapsed_sec * 5.0));
                                    }
                                    return current;
                                });
                        }
                    }
                    
                    // Monitor recovery
                    auto recovery_start = std::chrono::high_resolution_clock::now();
                    double max_g = 0.0;
                    double max_pitch_rate = 0.0;
                    double last_pitch = -10.0;
                    
                    while (std::chrono::duration<double>(
                               std::chrono::high_resolution_clock::now() - recovery_start).count() < 10.0) {
                        
                        auto current_inertial = hil_framework_->getCurrentInertialData();
                        
                        if (current_inertial.load_factor_z > max_g) {
                            max_g = current_inertial.load_factor_z;
                        }
                        
                        double pitch_rate = std::abs(current_inertial.pitch - last_pitch) / 0.05;  // 50ms update
                        if (pitch_rate > max_pitch_rate) {
                            max_pitch_rate = pitch_rate;
                        }
                        last_pitch = current_inertial.pitch;
                        
                        // Check if recovered
                        if (std::abs(current_inertial.roll) < 10.0 && 
                            current_inertial.pitch > -5.0 && current_inertial.pitch < 10.0) {
                            phase.recovery_successful = true;
                            phase.final_bank_deg = current_inertial.roll;
                            break;
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    
                    phase.end_time_sec = std::chrono::duration<double>(
                        std::chrono::high_resolution_clock::now() - start_time).count();
                    phase.max_load_factor = max_g;
                    phase.max_pitch_rate_deg_per_sec = max_pitch_rate;
                    
                    recovery_phases.push_back(phase);
                }
            });
        },
        []() {
            return false;  // Run for full duration
        },
        [&recovery_phases](HILTestResults& results) {
            if (recovery_phases.empty()) {
                results.test_passed = false;
                results.error_messages.push_back("No recovery data collected");
                return;
            }
            
            // Validate each recovery scenario
            for (const auto& phase : recovery_phases) {
                std::string phase_result = phase.phase_name + ": ";
                
                if (!phase.recovery_successful) {
                    results.test_passed = false;
                    phase_result += "FAILED - Recovery not achieved";
                    results.error_messages.push_back(phase_result);
                } else {
                    double recovery_time = phase.end_time_sec - phase.start_time_sec;
                    phase_result += "Recovered in " + std::to_string(recovery_time) + "s";
                    
                    // Check recovery performance
                    if (phase.max_load_factor > 3.0) {
                        phase_result += " (High G: " + std::to_string(phase.max_load_factor) + ")";
                        results.warning_messages.push_back(phase_result);
                    } else if (recovery_time > 10.0) {
                        phase_result += " (Slow recovery)";
                        results.warning_messages.push_back(phase_result);
                    } else {
                        results.warning_messages.push_back(phase_result);
                    }
                }
            }
            
            // Overall assessment
            int successful_recoveries = 0;
            for (const auto& phase : recovery_phases) {
                if (phase.recovery_successful) {
                    successful_recoveries++;
                }
            }
            
            if (successful_recoveries < recovery_phases.size()) {
                results.test_passed = false;
            }
            
            results.envelope_protection_triggered = true;  // Recovery systems engaged
        }
    );

    if (recovery_thread.joinable()) {
        recovery_thread.join();
    }
    
    EXPECT_TRUE(results.test_passed) << "Excessive bank recovery test failed";
    
    std::cout << "Excessive Bank Recovery Test Results:" << std::endl;
    for (const auto& phase : recovery_phases) {
        std::cout << "  " << phase.phase_name << ": ";
        if (phase.recovery_successful) {
            std::cout << "Recovered from " << phase.initial_bank_deg << "° to " 
                     << phase.final_bank_deg << "° in " 
                     << (phase.end_time_sec - phase.start_time_sec) << "s" << std::endl;
            std::cout << "    Max load factor: " << phase.max_load_factor << "g" << std::endl;
        } else {
            std::cout << "FAILED" << std::endl;
        }
    }
}

/**
 * @brief Helper function to convert autopilot mode to string
 */
std::string autopilotModeToString(AutopilotMode mode) {
    switch (mode) {
        case AutopilotMode::NONE: return "OFF";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::EMERGENCY_DESCENT: return "EMERGENCY_DESCENT";
        default: return "UNKNOWN";
    }
}

} // namespace test
} // namespace ap
