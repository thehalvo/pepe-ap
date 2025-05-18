#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>

#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "test_fixtures.h"

namespace ap {
namespace test {

/**
 * @brief Example integration test that shows how to use mock hardware interfaces
 * 
 * This test demonstrates the integration between Flight Envelope Protection
 * and Stall Protection using the mock hardware interfaces.
 */
class HardwareIntegrationExample : public FEPStallProtectionFixture {
protected:
    // Mock hardware components
    std::shared_ptr<MockAirDataSensor> mock_air_sensor_;
    std::shared_ptr<MockInertialSensor> mock_inertial_sensor_;
    std::shared_ptr<MockFlightControlComputer> mock_fcc_;
    std::shared_ptr<MockTimingSource> mock_timing_;
    
    // Test components
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Control variables
    bool should_stop_ = false;
    std::thread test_thread_;
    
    void SetUp() override {
        // Initialize base fixture
        FEPStallProtectionFixture::SetUp();
        
        // Create mock hardware
        mock_air_sensor_ = MockHardwareFactory::createMockAirDataSensor("normal");
        mock_inertial_sensor_ = MockHardwareFactory::createMockInertialSensor("normal");
        mock_fcc_ = MockHardwareFactory::createMockFlightControlComputer("normal");
        mock_timing_ = MockHardwareFactory::createMockTimingSource(50.0);
        
        // Create components
        fep_ = std::make_shared<FlightEnvelopeProtection>();
        sps_ = std::make_shared<StallProtectionSystem>();
        
        // Initialize components
        ASSERT_TRUE(fep_->initialize());
        ASSERT_TRUE(sps_->initialize());
    }
    
    void TearDown() override {
        // Stop test thread if running
        if (test_thread_.joinable()) {
            should_stop_ = true;
            test_thread_.join();
        }
        
        FEPStallProtectionFixture::TearDown();
    }
    
    // Start background test thread that simulates flight conditions and processes components
    void startTestThread() {
        should_stop_ = false;
        test_thread_ = std::thread([this]() {
            while (!should_stop_) {
                // Wait for next frame time
                mock_timing_->waitForNextTick();
                
                // Update dynamic parameters if configured
                mock_air_sensor_->updateDynamicParameters();
                mock_inertial_sensor_->updateDynamicParameters();
                
                // Read sensor data
                AirData air_data = mock_air_sensor_->read();
                InertialData inertial_data = mock_inertial_sensor_->read();
                
                // Process Stall Protection
                StallProtectionStatus sps_status = sps_->process(air_data);
                
                // Create basic control commands
                ControlCommands cmds;
                cmds.elevator_command = 0.0;
                cmds.aileron_command = 0.0;
                cmds.rudder_command = 0.0;
                cmds.throttle_command = 0.5;
                
                // Apply stick pusher if active
                if (sps_status.stick_pusher_active) {
                    cmds.elevator_command = -10.0; // Strong nose down command
                }
                
                // Process through Flight Envelope Protection
                ControlCommands protected_cmds = fep_->protect_commands(air_data, inertial_data, cmds);
                
                // Process through FCC
                mock_fcc_->compute_control_commands(air_data, inertial_data, {});
                
                // Update control surface actuators
                mock_fcc_->getElevatorActuator().update();
                mock_fcc_->getAileronActuator().update();
                mock_fcc_->getRudderActuator().update();
            }
        });
    }
};

/**
 * @brief Test that demonstrates the FEP and SPS coordination during an approach to stall
 */
TEST_F(HardwareIntegrationExample, ApproachToStallTest) {
    // Configure for an increasing AoA scenario
    mock_air_sensor_->setDynamicParameter("angle_of_attack", 
        [](double current, double elapsed_sec) {
            return current + (elapsed_sec * 0.5); // Increase by 0.5 degrees per second
        });
    
    mock_air_sensor_->setDynamicParameter("indicated_airspeed", 
        [](double current, double elapsed_sec) {
            return std::max(120.0, current - (elapsed_sec * 2.0)); // Decrease gradually
        });
    
    // Set up data recording
    std::vector<double> aoa_history;
    std::vector<bool> shaker_history;
    std::vector<bool> pusher_history;
    std::vector<double> elevator_history;
    
    // Start test thread
    startTestThread();
    
    // Record data for 15 seconds
    for (int i = 0; i < 15; i++) {
        // Sleep for 1 second
        std::this_thread::sleep_for(std::chrono::seconds(1));
        
        // Record data point
        AirData air_data = mock_air_sensor_->read();
        StallProtectionStatus sps_status = sps_->process(air_data);
        double elevator_position = mock_fcc_->getElevatorActuator().getCurrentPosition();
        
        aoa_history.push_back(air_data.angle_of_attack);
        shaker_history.push_back(sps_status.stick_shaker_active);
        pusher_history.push_back(sps_status.stick_pusher_active);
        elevator_history.push_back(elevator_position);
        
        // Print status
        std::cout << "Time " << i << "s: AoA=" << air_data.angle_of_attack
                  << ", Speed=" << air_data.indicated_airspeed
                  << ", Shaker=" << sps_status.stick_shaker_active
                  << ", Pusher=" << sps_status.stick_pusher_active
                  << ", Elevator=" << elevator_position << std::endl;
    }
    
    // Stop test thread
    should_stop_ = true;
    if (test_thread_.joinable()) {
        test_thread_.join();
    }
    
    // Check when stick shaker activated
    bool shaker_activated = false;
    int shaker_time = -1;
    for (size_t i = 0; i < shaker_history.size(); i++) {
        if (shaker_history[i]) {
            shaker_activated = true;
            shaker_time = static_cast<int>(i);
            break;
        }
    }
    
    // Check when stick pusher activated
    bool pusher_activated = false;
    int pusher_time = -1;
    for (size_t i = 0; i < pusher_history.size(); i++) {
        if (pusher_history[i]) {
            pusher_activated = true;
            pusher_time = static_cast<int>(i);
            break;
        }
    }
    
    // Find when elevator position changed significantly negative (envelope protection)
    bool envelope_protection_activated = false;
    int envelope_time = -1;
    for (size_t i = 0; i < elevator_history.size(); i++) {
        if (elevator_history[i] < -5.0) {
            envelope_protection_activated = true;
            envelope_time = static_cast<int>(i);
            break;
        }
    }
    
    // Verify stick shaker activated before pusher
    EXPECT_TRUE(shaker_activated);
    EXPECT_TRUE(pusher_activated);
    EXPECT_LT(shaker_time, pusher_time);
    
    // Verify there was sufficient warning time (at least 3 seconds)
    if (shaker_time >= 0 && pusher_time >= 0) {
        EXPECT_GE(pusher_time - shaker_time, 3);
    }
    
    // Verify FEP also activated
    EXPECT_TRUE(envelope_protection_activated);
    
    // Verify AoA was high when protections activated
    if (shaker_time >= 0) {
        EXPECT_GE(aoa_history[shaker_time], 12.0);
    }
    
    if (pusher_time >= 0) {
        EXPECT_GE(aoa_history[pusher_time], 15.0);
    }
}

} // namespace test
} // namespace ap