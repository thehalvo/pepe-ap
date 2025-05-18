#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>

#include "mock_hardware_test_fixture.h"

namespace ap {
namespace test {

class MockHardwareTest : public MockHardwareTestFixture {
protected:
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
    }
};

//
// Sensor Mock Tests
//

TEST_F(MockHardwareTest, AirDataSensorBasicOperation) {
    auto sensor = getMockAirDataSensor();
    ASSERT_NE(sensor, nullptr);
    
    // Test initialization
    EXPECT_TRUE(sensor->initialize());
    EXPECT_TRUE(sensor->is_valid());
    
    // Test basic read operation
    AirData data = sensor->read();
    EXPECT_GT(data.indicated_airspeed, 0.0);
    EXPECT_GT(data.pressure_altitude, 0.0);
    EXPECT_GE(data.angle_of_attack, 0.0);
}

TEST_F(MockHardwareTest, InertialSensorBasicOperation) {
    auto sensor = getMockInertialSensor();
    ASSERT_NE(sensor, nullptr);
    
    // Test initialization
    EXPECT_TRUE(sensor->initialize());
    EXPECT_TRUE(sensor->is_valid());
    
    // Test basic read operation
    InertialData data = sensor->read();
    EXPECT_NE(data.pitch, 0.0); // Should have default pitch value
    EXPECT_EQ(data.roll, 0.0);  // Should start at zero roll
    EXPECT_GE(data.yaw, 0.0);   // Should have valid heading
}

TEST_F(MockHardwareTest, AirDataSensorFailureSimulation) {
    auto sensor = getMockAirDataSensor();
    ASSERT_NE(sensor, nullptr);
    
    // Simulate failure
    sensor->simulateFailure();
    
    // Next read should indicate failure
    sensor->read();
    EXPECT_FALSE(sensor->is_valid());
}

TEST_F(MockHardwareTest, InertialSensorNoiseSimulation) {
    auto sensor = getMockInertialSensor();
    ASSERT_NE(sensor, nullptr);
    
    // Set up initial reference state
    InertialData ref_data;
    ref_data.pitch = 10.0;
    ref_data.roll = 0.0;
    ref_data.yaw = 90.0;
    sensor->setInertialData(ref_data);
    
    // Read without noise
    InertialData clean_data = sensor->read();
    EXPECT_DOUBLE_EQ(clean_data.pitch, 10.0);
    EXPECT_DOUBLE_EQ(clean_data.roll, 0.0);
    EXPECT_DOUBLE_EQ(clean_data.yaw, 90.0);
    
    // Enable noise
    sensor->enableNoise(true, 0.05); // 5% noise
    
    // Read with noise
    InertialData noisy_data = sensor->read();
    
    // Data should be different but close to reference
    EXPECT_NE(noisy_data.pitch, 10.0);
    EXPECT_NE(noisy_data.roll, 0.0);
    EXPECT_NE(noisy_data.yaw, 90.0);
    
    // Noise should be within reasonable bounds
    EXPECT_NEAR(noisy_data.pitch, 10.0, 2.0);
    EXPECT_NEAR(noisy_data.roll, 0.0, 2.0);
    EXPECT_NEAR(noisy_data.yaw, 90.0, 2.0);
}

TEST_F(MockHardwareTest, AirDataSensorDynamicUpdate) {
    auto sensor = getMockAirDataSensor();
    ASSERT_NE(sensor, nullptr);
    
    // Configure dynamic AoA increase
    sensor->setDynamicParameter("angle_of_attack", 
        [](double current, double elapsed_sec) {
            return current + elapsed_sec; // Increase by 1 degree per second
        });
    
    // Get initial value
    double initial_aoa = sensor->read().angle_of_attack;
    
    // Wait a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // Update dynamic parameter
    sensor->updateDynamicParameters();
    
    // Read new value
    double updated_aoa = sensor->read().angle_of_attack;
    
    // Should have increased
    EXPECT_GT(updated_aoa, initial_aoa);
    EXPECT_NEAR(updated_aoa, initial_aoa + 0.5, 0.1); // ~0.5 seconds elapsed
}

//
// Actuator Mock Tests
//

TEST_F(MockHardwareTest, ControlSurfaceActuatorBasicOperation) {
    // Create actuator directly for testing
    MockControlSurfaceActuator elevator(MockControlSurfaceActuator::ActuatorType::ELEVATOR);
    
    // Test initial position
    EXPECT_DOUBLE_EQ(elevator.getCurrentPosition(), 0.0);
    
    // Command a position
    elevator.setCommandedPosition(10.0);
    
    // Position shouldn't change until update is called
    EXPECT_DOUBLE_EQ(elevator.getCurrentPosition(), 0.0);
    
    // Update actuator
    elevator.update();
    
    // Position should move toward commanded position but not reach it immediately
    double position = elevator.getCurrentPosition();
    EXPECT_GT(position, 0.0);
    EXPECT_LT(position, 10.0);
    
    // Multiple updates should eventually reach target
    for (int i = 0; i < 10; i++) {
        elevator.update();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Should be very close to target now
    EXPECT_NEAR(elevator.getCurrentPosition(), 10.0, 0.1);
}

TEST_F(MockHardwareTest, ControlSurfaceActuatorFailureModes) {
    MockControlSurfaceActuator rudder(MockControlSurfaceActuator::ActuatorType::RUDDER);
    
    // Set initial position
    rudder.setCommandedPosition(5.0);
    rudder.update();
    
    // Verify initial position
    EXPECT_GT(rudder.getCurrentPosition(), 0.0);
    
    // Test stuck actuator
    double position_before_stuck = rudder.getCurrentPosition();
    rudder.setFailureMode(MockControlSurfaceActuator::FailureMode::STUCK);
    
    // Command new position
    rudder.setCommandedPosition(15.0);
    rudder.update();
    
    // Position should not change
    EXPECT_DOUBLE_EQ(rudder.getCurrentPosition(), position_before_stuck);
    
    // Test runaway actuator
    rudder.setFailureMode(MockControlSurfaceActuator::FailureMode::RUNAWAY);
    
    // Update multiple times
    for (int i = 0; i < 5; i++) {
        rudder.update();
    }
    
    // Position should move toward maximum limit
    EXPECT_GT(rudder.getCurrentPosition(), position_before_stuck);
}

TEST_F(MockHardwareTest, ControlSurfaceActuatorRateLimits) {
    MockControlSurfaceActuator aileron(MockControlSurfaceActuator::ActuatorType::AILERON);
    
    // Set a low rate limit
    aileron.setRateLimit(10.0); // 10 degrees per second
    
    // Command large position change
    aileron.setCommandedPosition(30.0);
    
    // Measure time and position change
    auto start_time = std::chrono::high_resolution_clock::now();
    aileron.update(); // First update
    
    // Wait 100ms
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    aileron.update(); // Second update
    auto end_time = std::chrono::high_resolution_clock::now();
    
    // Calculate elapsed time in seconds
    double elapsed_sec = std::chrono::duration<double>(end_time - start_time).count();
    
    // Position change should respect rate limit
    double position = aileron.getCurrentPosition();
    EXPECT_GT(position, 0.0);
    
    // Position change per second should be close to rate limit
    double rate = position / elapsed_sec;
    EXPECT_NEAR(rate, 10.0, 2.0);
}

//
// Flight Control Computer Mock Tests
//

TEST_F(MockHardwareTest, FCCBasicOperation) {
    // Standard test inputs
    auto air_data = createStandardAirData();
    auto inertial_data = createStandardInertialData();
    auto autopilot_commands = createStandardAutopilotCommands();
    
    // Test initialization
    EXPECT_TRUE(fcc_->initialize());
    EXPECT_TRUE(fcc_->is_valid());
    EXPECT_EQ(fcc_->get_current_mode(), FlightControlComputer::OperatingMode::NORMAL);
    
    // Test basic control command computation
    ControlCommands cmds = fcc_->compute_control_commands(
        air_data, inertial_data, autopilot_commands);
    
    // Commands should be valid
    EXPECT_FALSE(std::isnan(cmds.elevator_command));
    EXPECT_FALSE(std::isnan(cmds.aileron_command));
    EXPECT_FALSE(std::isnan(cmds.rudder_command));
}

TEST_F(MockHardwareTest, FCCModeDegradation) {
    // Set degraded mode
    fcc_->setOperatingMode(FlightControlComputer::OperatingMode::DEGRADED);
    EXPECT_EQ(fcc_->get_current_mode(), FlightControlComputer::OperatingMode::DEGRADED);
    
    // Standard test inputs
    auto air_data = createStandardAirData();
    auto inertial_data = createStandardInertialData();
    auto autopilot_commands = createStandardAutopilotCommands();
    
    // Test control command computation in degraded mode
    ControlCommands cmds = fcc_->compute_control_commands(
        air_data, inertial_data, autopilot_commands);
    
    // Commands should still be valid
    EXPECT_FALSE(std::isnan(cmds.elevator_command));
    EXPECT_FALSE(std::isnan(cmds.aileron_command));
    EXPECT_FALSE(std::isnan(cmds.rudder_command));
}

TEST_F(MockHardwareTest, FCCFaultInjection) {
    // Inject elevator fault
    fcc_->injectFault("elevator", "stuck");
    
    // Standard test inputs
    auto air_data = createStandardAirData();
    auto inertial_data = createStandardInertialData();
    auto autopilot_commands = createStandardAutopilotCommands();
    
    // Get initial elevator position
    double initial_position = fcc_->getElevatorActuator().getCurrentPosition();
    
    // Compute commands multiple times
    for (int i = 0; i < 5; i++) {
        fcc_->compute_control_commands(air_data, inertial_data, autopilot_commands);
        fcc_->getElevatorActuator().update();
    }
    
    // Elevator position should not change due to stuck fault
    EXPECT_DOUBLE_EQ(fcc_->getElevatorActuator().getCurrentPosition(), initial_position);
    
    // Clear faults
    fcc_->clearFaults();
    
    // Compute commands again
    for (int i = 0; i < 5; i++) {
        fcc_->compute_control_commands(air_data, inertial_data, autopilot_commands);
        fcc_->getElevatorActuator().update();
    }
    
    // Elevator position should now change
    EXPECT_NE(fcc_->getElevatorActuator().getCurrentPosition(), initial_position);
}

TEST_F(MockHardwareTest, FCCProcessingDelay) {
    // Set a processing delay
    fcc_->setProcessingDelay(15); // 15ms delay
    
    // Standard test inputs
    auto air_data = createStandardAirData();
    auto inertial_data = createStandardInertialData();
    auto autopilot_commands = createStandardAutopilotCommands();
    
    // Measure execution time
    auto start_time = std::chrono::high_resolution_clock::now();
    
    fcc_->compute_control_commands(air_data, inertial_data, autopilot_commands);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Execution time should be at least the configured delay
    EXPECT_GE(execution_time.count(), 15);
}

//
// Timing Source Mock Tests
//

TEST_F(MockHardwareTest, TimingSourceBasicOperation) {
    // Create timing source with 100Hz (10ms interval)
    MockTimingSource timing(100.0);
    
    // Test timing of multiple ticks
    auto start_time = std::chrono::steady_clock::now();
    
    for (int i = 0; i < 10; i++) {
        timing.waitForNextTick();
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // 10 ticks at 10ms each should be approximately 100ms
    EXPECT_NEAR(total_time.count(), 100, 20); // Allow 20ms tolerance
}

TEST_F(MockHardwareTest, TimingSourceJitter) {
    // Create timing source with 100Hz and jitter
    MockTimingSource timing(100.0);
    timing.enableJitter(true, 2000); // 2ms jitter
    
    // Collect tick intervals
    std::vector<int64_t> intervals;
    auto last_time = std::chrono::steady_clock::now();
    
    for (int i = 0; i < 10; i++) {
        timing.waitForNextTick();
        
        auto now = std::chrono::steady_clock::now();
        auto interval = std::chrono::duration_cast<std::chrono::microseconds>(now - last_time).count();
        intervals.push_back(interval);
        
        last_time = now;
    }
    
    // Calculate interval statistics
    double sum = 0.0;
    for (auto interval : intervals) {
        sum += interval;
    }
    double mean = sum / intervals.size();
    
    double variance = 0.0;
    for (auto interval : intervals) {
        variance += (interval - mean) * (interval - mean);
    }
    variance /= intervals.size();
    double stddev = std::sqrt(variance);
    
    // Standard deviation should be significant due to jitter
    EXPECT_GT(stddev, 500.0); // At least 0.5ms std dev
}

//
// Sensor Factory Tests
//

TEST_F(MockHardwareTest, SensorFactoryNormalSensors) {
    auto air_sensors = MockSensorsFactory::createNormalAirDataSensors(3);
    EXPECT_EQ(air_sensors.size(), 3);
    
    // All sensors should be valid
    for (auto& sensor : air_sensors) {
        EXPECT_TRUE(sensor->initialize());
        EXPECT_TRUE(sensor->is_valid());
    }
}

TEST_F(MockHardwareTest, SensorFactoryPartialFailure) {
    auto air_sensors = MockSensorsFactory::createPartialFailureAirDataSensors(2, 1);
    EXPECT_EQ(air_sensors.size(), 3);
    
    // Count valid sensors
    int valid_count = 0;
    for (auto& sensor : air_sensors) {
        sensor->initialize();
        if (sensor->is_valid()) {
            valid_count++;
        }
    }
    
    EXPECT_EQ(valid_count, 2);
}

TEST_F(MockHardwareTest, SensorFactoryStallTestSensors) {
    double test_aoa = 15.0;
    auto air_sensors = MockSensorsFactory::createStallTestAirDataSensors(test_aoa);
    
    for (auto& sensor : air_sensors) {
        auto data = sensor->read();
        EXPECT_NEAR(data.angle_of_attack, test_aoa, 0.1);
        EXPECT_LT(data.indicated_airspeed, 200.0); // Should be low airspeed
    }
}

TEST_F(MockHardwareTest, SensorFactoryOverspeedTestSensors) {
    double test_airspeed = 380.0;
    auto air_sensors = MockSensorsFactory::createOverspeedTestAirDataSensors(test_airspeed);
    
    for (auto& sensor : air_sensors) {
        auto data = sensor->read();
        EXPECT_NEAR(data.indicated_airspeed, test_airspeed, 1.0);
        EXPECT_GT(data.mach, 0.8); // Should be high Mach
    }
}

//
// Hardware Factory Tests
//

TEST_F(MockHardwareTest, HardwareFactoryConfigureForNormalFlight) {
    auto air_sensor = MockHardwareFactory::createMockAirDataSensor();
    auto inertial_sensor = MockHardwareFactory::createMockInertialSensor();
    auto fcc = MockHardwareFactory::createMockFlightControlComputer();
    
    // Configure for normal flight
    MockHardwareFactory::configureForNormalFlight(air_sensor, inertial_sensor, fcc);
    
    // Verify air data
    auto air_data = air_sensor->read();
    EXPECT_NEAR(air_data.indicated_airspeed, 250.0, 1.0);
    EXPECT_NEAR(air_data.pressure_altitude, 20000.0, 10.0);
    EXPECT_NEAR(air_data.angle_of_attack, 5.0, 0.1);
    
    // Verify inertial data
    auto inertial_data = inertial_sensor->read();
    EXPECT_NEAR(inertial_data.pitch, 5.0, 0.1);
    EXPECT_NEAR(inertial_data.roll, 0.0, 0.1);
    EXPECT_NEAR(inertial_data.yaw, 90.0, 0.1);
    
    // Verify FCC mode
    EXPECT_EQ(fcc->get_current_mode(), FlightControlComputer::OperatingMode::NORMAL);
}

TEST_F(MockHardwareTest, HardwareFactoryConfigureForApproachToStall) {
    auto air_sensor = MockHardwareFactory::createMockAirDataSensor();
    auto inertial_sensor = MockHardwareFactory::createMockInertialSensor();
    auto fcc = MockHardwareFactory::createMockFlightControlComputer();
    
    // Configure for approach to stall
    MockHardwareFactory::configureForApproachToStall(air_sensor, inertial_sensor, fcc);
    
    // Verify air data
    auto air_data = air_sensor->read();
    EXPECT_NEAR(air_data.indicated_airspeed, 120.0, 1.0); // Low airspeed
    EXPECT_GT(air_data.angle_of_attack, 13.0);            // High AoA
    
    // Verify inertial data
    auto inertial_data = inertial_sensor->read();
    EXPECT_GT(inertial_data.pitch, 14.0);                 // High pitch
    EXPECT_GT(inertial_data.pitch_rate, 0.0);             // Increasing pitch
}

TEST_F(MockHardwareTest, HardwareFactoryConfigureForSensorFailure) {
    auto air_sensor = MockHardwareFactory::createMockAirDataSensor();
    auto inertial_sensor = MockHardwareFactory::createMockInertialSensor();
    auto fcc = MockHardwareFactory::createMockFlightControlComputer();
    
    // Configure for sensor failure
    MockHardwareFactory::configureForSensorFailure(air_sensor, inertial_sensor, fcc);
    
    // Verify air data sensor is invalid
    EXPECT_FALSE(air_sensor->is_valid());
    
    // Inertial sensor should still be valid
    EXPECT_TRUE(inertial_sensor->is_valid());
}

} // namespace test
} // namespace ap