#ifndef MOCK_HARDWARE_TEST_FIXTURE_H
#define MOCK_HARDWARE_TEST_FIXTURE_H

#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <functional>
#include <vector>

#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "sensor_interface.h"
#include "data_fusion.h"

namespace ap {
namespace test {

/**
 * @brief Base test fixture for hardware interface testing
 * 
 * Provides common setup for testing with mock hardware interfaces
 */
class MockHardwareTestFixture : public ::testing::Test {
protected:
    // Mock hardware components
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    std::shared_ptr<MockFlightControlComputer> fcc_;
    std::shared_ptr<MockTimingSource> timing_source_;
    
    // Control stop flag for background thread
    bool should_stop_ = false;
    std::thread background_thread_;
    
    virtual void SetUp() override {
        // Create default mock components
        air_data_sensors_ = MockSensorsFactory::createNormalAirDataSensors(2);
        inertial_sensors_ = MockSensorsFactory::createNormalInertialSensors(2);
        fcc_ = MockHardwareFactory::createMockFlightControlComputer("normal");
        timing_source_ = MockHardwareFactory::createMockTimingSource(50.0); // 50Hz default
    }
    
    virtual void TearDown() override {
        // Stop any running background thread
        stopBackgroundThread();
    }
    
    // Start a background thread that periodically updates mock hardware
    void startBackgroundThread(const std::function<void()>& update_func, int update_rate_hz = 50) {
        should_stop_ = false;
        background_thread_ = std::thread([this, update_func, update_rate_hz]() {
            auto interval = std::chrono::milliseconds(1000 / update_rate_hz);
            auto next_time = std::chrono::steady_clock::now();
            
            while (!should_stop_) {
                // Call the provided update function
                update_func();
                
                // Calculate time until next update
                next_time += interval;
                auto now = std::chrono::steady_clock::now();
                
                if (next_time > now) {
                    std::this_thread::sleep_until(next_time);
                } else {
                    // We're running behind, reset next_time
                    next_time = now + interval;
                }
            }
        });
    }
    
    // Stop the background thread
    void stopBackgroundThread() {
        if (background_thread_.joinable()) {
            should_stop_ = true;
            background_thread_.join();
        }
    }
    
    // Measure execution time of a function
    template<typename Func>
    std::chrono::microseconds measureExecutionTime(Func func) {
        auto start = std::chrono::high_resolution_clock::now();
        func();
        auto end = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    }
    
    // Get dynamic cast pointer to MockAirDataSensor
    std::shared_ptr<MockAirDataSensor> getMockAirDataSensor(size_t index = 0) {
        if (index >= air_data_sensors_.size()) {
            return nullptr;
        }
        return std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[index]);
    }
    
    // Get dynamic cast pointer to MockInertialSensor
    std::shared_ptr<MockInertialSensor> getMockInertialSensor(size_t index = 0) {
        if (index >= inertial_sensors_.size()) {
            return nullptr;
        }
        return std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[index]);
    }
    
    // Create standard test data
    AirData createStandardAirData() {
        AirData data;
        data.indicated_airspeed = 250.0;
        data.calibrated_airspeed = 250.0;
        data.true_airspeed = 250.0;
        data.mach = 0.5;
        data.pressure_altitude = 20000.0;
        data.barometric_altitude = 20000.0;
        data.vertical_speed = 0.0;
        data.angle_of_attack = 5.0;
        data.angle_of_sideslip = 0.0;
        data.static_pressure = 1013.25;
        data.dynamic_pressure = 300.0;
        data.total_temperature = 15.0;
        data.static_temperature = 5.0;
        data.timestamp = std::chrono::system_clock::now();
        return data;
    }
    
    InertialData createStandardInertialData() {
        InertialData data;
        data.pitch = 5.0;
        data.roll = 0.0;
        data.yaw = 90.0;  // East heading
        data.pitch_rate = 0.0;
        data.roll_rate = 0.0;
        data.yaw_rate = 0.0;
        data.x_acceleration = 0.0;
        data.y_acceleration = 0.0;
        data.z_acceleration = -9.81;  // 1g downward
        data.latitude = 0.0;
        data.longitude = 0.0;
        data.ground_speed = 250.0;
        data.ground_track = 90.0;  // East
        data.timestamp = std::chrono::system_clock::now();
        return data;
    }
    
    AutopilotCommands createStandardAutopilotCommands() {
        AutopilotCommands cmds;
        cmds.altitude_mode_active = true;
        cmds.target_altitude = 20000.0;
        cmds.heading_mode_active = true;
        cmds.target_heading = 90.0;
        cmds.speed_mode_active = true;
        cmds.target_speed = 250.0;
        cmds.pitch_mode_active = false;
        cmds.target_pitch = 0.0;
        cmds.roll_mode_active = false;
        cmds.target_roll = 0.0;
        return cmds;
    }
};

/**
 * @brief Test fixture for Flight Control Computer testing
 */
class FCCMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    // Additional FCC-specific setup
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
        
        // Any additional FCC-specific setup
    }
    
    // Test the FCC latency requirement
    void testFCCLatency() {
        // Configure standard test data
        auto air_data = createStandardAirData();
        auto inertial_data = createStandardInertialData();
        auto autopilot_commands = createStandardAutopilotCommands();
        
        // Measure FCC processing time
        auto execution_time = measureExecutionTime([&]() {
            fcc_->compute_control_commands(air_data, inertial_data, autopilot_commands);
        });
        
        // Verify latency requirements (20ms max)
        EXPECT_LE(execution_time.count(), 20000); // 20ms = 20000µs
    }
    
    // Test elevator control accuracy
    void testElevatorControl(double target_pitch) {
        // Configure autopilot to command specific pitch
        auto autopilot_commands = createStandardAutopilotCommands();
        autopilot_commands.altitude_mode_active = false;
        autopilot_commands.pitch_mode_active = true;
        autopilot_commands.target_pitch = target_pitch;
        
        // Configure sensors
        auto air_data = createStandardAirData();
        auto inertial_data = createStandardInertialData();
        inertial_data.pitch = 0.0; // Start at zero pitch
        
        // Apply sensor data to mocks
        auto mock_air = getMockAirDataSensor();
        auto mock_inertial = getMockInertialSensor();
        if (mock_air && mock_inertial) {
            mock_air->setAirData(air_data);
            mock_inertial->setInertialData(inertial_data);
        }
        
        // Run multiple iterations to let elevator respond
        for (int i = 0; i < 10; i++) {
            // Update sensors
            if (mock_inertial) {
                inertial_data = mock_inertial->read();
                // Simulate aircraft response to elevator (simplified)
                double elevator_position = fcc_->getElevatorActuator().getCurrentPosition();
                inertial_data.pitch_rate = elevator_position * 0.1; // Simple relationship
                inertial_data.pitch += inertial_data.pitch_rate * 0.02; // 20ms integration
                mock_inertial->setInertialData(inertial_data);
            }
            
            // Run FCC
            fcc_->compute_control_commands(air_data, inertial_data, autopilot_commands);
            
            // Update actuators
            fcc_->getElevatorActuator().update();
            
            // Sleep to simulate real-time
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        // Check final elevator position matches expected direction
        double elevator_position = fcc_->getElevatorActuator().getCurrentPosition();
        if (target_pitch > 0) {
            EXPECT_GT(elevator_position, 0.0); // Positive elevator for nose up
        } else if (target_pitch < 0) {
            EXPECT_LT(elevator_position, 0.0); // Negative elevator for nose down
        }
    }
};

/**
 * @brief Test fixture for Autopilot Flight Director testing
 */
class AFDMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    std::shared_ptr<AutopilotFlightDirector> afd_;
    
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
        
        // Create AFD
        afd_ = std::make_shared<AutopilotFlightDirector>();
        
        // Initialize AFD
        ASSERT_TRUE(afd_->initialize());
    }
    
    // Test mode transition timing
    void testModeTransitionTiming(AutopilotMode from_mode, AutopilotMode to_mode) {
        // Set initial mode
        afd_->set_mode(from_mode);
        EXPECT_EQ(afd_->get_current_mode(), from_mode);
        
        // Measure time to transition
        auto transition_time = measureExecutionTime([&]() {
            afd_->set_mode(to_mode);
        });
        
        // Verify transition completes within 1 second
        EXPECT_LE(transition_time.count(), 1000000); // 1s = 1000000µs
        
        // Verify final mode
        EXPECT_EQ(afd_->get_current_mode(), to_mode);
    }
    
    // Test pilot override detection
    void testPilotOverrideDetection() {
        // Set an autopilot mode
        afd_->set_mode(AutopilotMode::ALT_HOLD);
        
        // Simulate pilot input
        afd_->process_pilot_input(true);
        
        // Verify mode changes or suspends within time limit
        auto start_time = std::chrono::high_resolution_clock::now();
        bool override_detected = false;
        
        // Poll for up to 200ms (timeout safety)
        for (int i = 0; i < 20; i++) {
            if (afd_->get_current_mode() != AutopilotMode::ALT_HOLD) {
                override_detected = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        
        auto end_time = std::chrono::high_resolution_clock::now();
        auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        
        // Verify override was detected
        EXPECT_TRUE(override_detected);
        
        // Verify timing requirement (< 100ms)
        EXPECT_LE(detection_time.count(), 100);
    }
};

/**
 * @brief Test fixture for Sensor Interface and Data Fusion testing
 */
class SensorDataFusionMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    std::shared_ptr<DataFusionManager> data_fusion_manager_;
    
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
        
        // Create data fusion manager
        data_fusion_manager_ = std::make_shared<DataFusionManager>();
        
        // Initialize with sensors
        ASSERT_TRUE(data_fusion_manager_->initialize(air_data_sensors_, inertial_sensors_));
    }
    
    // Test sensor update rate
    void testSensorUpdateRate() {
        std::vector<std::chrono::system_clock::time_point> timestamps;
        
        // Collect timestamps over 1 second
        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start_time).count() < 1) {
            
            auto fused_data = data_fusion_manager_->get_fused_data();
            timestamps.push_back(fused_data.air_data.timestamp);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        
        // Count unique timestamps (approximate update rate)
        std::sort(timestamps.begin(), timestamps.end());
        auto last = std::unique(timestamps.begin(), timestamps.end());
        timestamps.erase(last, timestamps.end());
        
        // Verify update rate >= 40Hz
        EXPECT_GE(timestamps.size(), 40);
    }
    
    // Test sensor data validation
    void testSensorDataValidation() {
        // Configure inconsistent sensors
        air_data_sensors_ = MockSensorsFactory::createInconsistentAirDataSensors();
        ASSERT_TRUE(data_fusion_manager_->initialize(air_data_sensors_, inertial_sensors_));
        
        // Get fused data - should still be valid despite inconsistencies
        auto fused_data = data_fusion_manager_->get_fused_data();
        
        // Verify data is valid
        EXPECT_TRUE(data_fusion_manager_->is_data_valid());
        
        // Introduce total failure
        for (auto& sensor : air_data_sensors_) {
            auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                mock_sensor->setValid(false);
            }
        }
        
        // Get fused data - should be invalid now
        fused_data = data_fusion_manager_->get_fused_data();
        
        // Verify invalid data detection
        EXPECT_FALSE(data_fusion_manager_->is_data_valid());
    }
    
    // Test sensor fusion pipeline latency
    void testFusionPipelineLatency() {
        // Measure latency from sensor timestamp to fusion output
        auto mock_air = getMockAirDataSensor();
        
        if (mock_air) {
            // Get current sensor time
            auto before_time = std::chrono::system_clock::now();
            
            // Trigger sensor update
            auto air_data = mock_air->read();
            
            // Process fusion
            auto execution_time = measureExecutionTime([&]() {
                data_fusion_manager_->get_fused_data();
            });
            
            auto after_time = std::chrono::system_clock::now();
            
            // Total pipeline latency
            auto total_latency = std::chrono::duration_cast<std::chrono::milliseconds>(after_time - air_data.timestamp);
            
            // Verify end-to-end latency requirement (< 50ms)
            EXPECT_LE(total_latency.count(), 50);
        }
    }
};

/**
 * @brief Test fixture for Flight Envelope Protection testing
 */
class FEPMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
        
        // Create FEP
        fep_ = std::make_shared<FlightEnvelopeProtection>();
        
        // Initialize FEP
        ASSERT_TRUE(fep_->initialize());
    }
    
    // Test overspeed protection
    void testOverspeedProtection() {
        // Configure for overspeed
        air_data_sensors_ = MockSensorsFactory::createOverspeedTestAirDataSensors(350.0);
        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
        
        // Standard inertial data
        auto inertial_data = createStandardInertialData();
        
        // Create control commands (nose down)
        ControlCommands cmds;
        cmds.elevator_command = -10.0; // Nose down command (would worsen overspeed)
        
        // Process through FEP
        auto start_time = std::chrono::high_resolution_clock::now();
        auto protected_cmds = fep_->protect_commands(
            mock_air->read(), inertial_data, cmds);
        auto end_time = std::chrono::high_resolution_clock::now();
        auto response_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        
        // Verify timing requirement (< 200ms)
        EXPECT_LE(response_time.count(), 200);
        
        // Verify protection response - elevator command should be modified
        EXPECT_GT(protected_cmds.elevator_command, cmds.elevator_command);
    }
    
    // Test approach to stall protection
    void testStallProtection() {
        // Configure for approach to stall
        air_data_sensors_ = MockSensorsFactory::createStallTestAirDataSensors(14.0);
        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
        
        // Standard inertial data (with high pitch attitude)
        auto inertial_data = createStandardInertialData();
        inertial_data.pitch = 15.0;
        
        // Create control commands (nose up)
        ControlCommands cmds;
        cmds.elevator_command = 10.0; // Nose up command (would worsen stall condition)
        
        // Process through FEP
        auto start_time = std::chrono::high_resolution_clock::now();
        auto protected_cmds = fep_->protect_commands(
            mock_air->read(), inertial_data, cmds);
        auto end_time = std::chrono::high_resolution_clock::now();
        auto response_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        
        // Verify timing requirement (< 200ms)
        EXPECT_LE(response_time.count(), 200);
        
        // Verify protection response - elevator command should be modified
        EXPECT_LT(protected_cmds.elevator_command, cmds.elevator_command);
    }
    
    // Test overbank protection
    void testOverbankProtection() {
        // Configure for excessive bank
        auto inertial_data = createStandardInertialData();
        inertial_data.roll = 45.0; // Excessive bank angle
        
        auto mock_inertial = getMockInertialSensor();
        if (mock_inertial) {
            mock_inertial->setInertialData(inertial_data);
        }
        
        // Create control commands (more roll)
        ControlCommands cmds;
        cmds.aileron_command = 10.0; // Command to increase bank further
        
        // Process through FEP
        auto air_data = createStandardAirData();
        auto protected_cmds = fep_->protect_commands(air_data, inertial_data, cmds);
        
        // Verify protection response - aileron command should be modified
        EXPECT_LT(protected_cmds.aileron_command, cmds.aileron_command);
    }
};

/**
 * @brief Test fixture for Stall Protection System testing
 */
class SPSMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    std::shared_ptr<StallProtectionSystem> sps_;
    
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
        
        // Create SPS
        sps_ = std::make_shared<StallProtectionSystem>();
        
        // Initialize SPS
        ASSERT_TRUE(sps_->initialize());
    }
    
    // Test stick shaker activation
    void testStickShakerActivation() {
        // Configure approaching stall
        air_data_sensors_ = MockSensorsFactory::createStallTestAirDataSensors(12.0); // Just below critical AOA
        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
        
        if (mock_air) {
            auto air_data = mock_air->read();
            
            // Process SPS
            auto sps_status = sps_->process(air_data);
            
            // Verify stick shaker activation
            EXPECT_TRUE(sps_status.stick_shaker_active);
            EXPECT_FALSE(sps_status.stick_pusher_active);
        }
    }
    
    // Test stick pusher activation
    void testStickPusherActivation() {
        // Configure critical AoA
        air_data_sensors_ = MockSensorsFactory::createStallTestAirDataSensors(15.0); // Above critical AOA
        auto mock_air = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
        
        if (mock_air) {
            auto air_data = mock_air->read();
            
            // First process should activate shaker
            auto sps_status = sps_->process(air_data);
            EXPECT_TRUE(sps_status.stick_shaker_active);
            
            // Wait for pusher delay
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            
            // Second process should activate pusher
            sps_status = sps_->process(air_data);
            
            // Verify stick pusher activation
            EXPECT_TRUE(sps_status.stick_pusher_active);
        }
    }
    
    // Test warning time requirement
    void testStallWarningTime() {
        // Use dynamic sensors with increasing AoA
        air_data_sensors_ = MockSensorsFactory::createDynamicAirDataSensors();
        
        // Start background thread to update sensors and process SPS
        bool shaker_activated = false;
        bool fully_stalled = false;
        std::chrono::steady_clock::time_point shaker_time;
        std::chrono::steady_clock::time_point stall_time;
        
        startBackgroundThread([&]() {
            // Update dynamic sensor parameters
            for (auto& sensor : air_data_sensors_) {
                auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
                if (mock_sensor) {
                    mock_sensor->updateDynamicParameters();
                }
            }
            
            // Get data from first sensor
            auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
            if (mock_sensor) {
                auto air_data = mock_sensor->read();
                
                // Process SPS
                auto sps_status = sps_->process(air_data);
                
                // Record shaker activation time
                if (sps_status.stick_shaker_active && !shaker_activated) {
                    shaker_activated = true;
                    shaker_time = std::chrono::steady_clock::now();
                }
                
                // Check for full stall condition (AoA > 15 degrees)
                if (air_data.angle_of_attack > 15.0 && !fully_stalled) {
                    fully_stalled = true;
                    stall_time = std::chrono::steady_clock::now();
                }
            }
        }, 50);
        
        // Run for up to 10 seconds
        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start_time).count() < 10) {
            
            // Exit if both events have occurred
            if (shaker_activated && fully_stalled) {
                break;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
        // Stop background thread
        stopBackgroundThread();
        
        // Verify both events occurred
        EXPECT_TRUE(shaker_activated);
        EXPECT_TRUE(fully_stalled);
        
        // Calculate warning time
        auto warning_time = std::chrono::duration_cast<std::chrono::seconds>(stall_time - shaker_time);
        
        // Verify at least 3 seconds warning
        EXPECT_GE(warning_time.count(), 3);
    }
};

} // namespace test
} // namespace ap

#endif // MOCK_HARDWARE_TEST_FIXTURE_H