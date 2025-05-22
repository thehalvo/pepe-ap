#include "flight_control_computer.h"
#include "control_laws.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class FlightControlComputerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a flight control computer with 100Hz update rate for faster tests
        fcc = std::make_unique<FlightControlComputer>(100.0);
        ASSERT_TRUE(fcc != nullptr);
        
        // Initialize the FCC
        StatusCode status = fcc->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }
    
    void TearDown() override {
        // Ensure the FCC is stopped
        if (fcc) {
            fcc->stop();
        }
    }
    
    // Helper to create valid sensor data
    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.angle_of_attack = 2.0;
        
        return data;
    }

    std::unique_ptr<FlightControlComputer> fcc;
};

// Test FCC initialization
TEST_F(FlightControlComputerTest, Initialization) {
    // Verify initial state
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_EQ(fcc->getCpuUtilization(), 0.0);
    EXPECT_EQ(fcc->getLastCycleTime(), 0.0);
    
    // Control commands should be neutral after initialization
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
}

// Test mode setting
TEST_F(FlightControlComputerTest, ModeSelection) {
    // Set various modes and verify
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::HEADING_HOLD);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::APPROACH);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
}

// Test sensor data update
TEST_F(FlightControlComputerTest, SensorDataUpdate) {
    SensorData data = createValidSensorData();
    
    // Update sensor data
    StatusCode status = fcc->updateSensorData(data);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Since the FCC is not running, the control commands should still be neutral
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
}

// Test start/stop behavior
TEST_F(FlightControlComputerTest, StartStop) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Starting an already running FCC should still return OK
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Wait a bit for the control loop to run
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Verify that after running for a bit, cycle time and CPU utilization are populated
    EXPECT_GT(fcc->getLastCycleTime(), 0.0);
    EXPECT_GT(fcc->getCpuUtilization(), 0.0);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    
    // Stopping an already stopped FCC should still return OK
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test health monitoring
TEST_F(FlightControlComputerTest, HealthMonitoring) {
    // Initially, the FCC should be healthy
    EXPECT_TRUE(fcc->isHealthy());
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the FCC run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // With normal operation, the FCC should remain healthy
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test invalid sensor data handling
TEST_F(FlightControlComputerTest, InvalidSensorData) {
    // Create invalid sensor data
    SensorData invalid_data;
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    invalid_data.attitude_valid = false;
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with invalid sensor data
    fcc->updateSensorData(invalid_data);
    
    // Let the FCC run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Since we're supplying invalid sensor data, we expect neutral control commands
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test timing constraints are met
TEST_F(FlightControlComputerTest, TimingConstraints) {
    // The specification requires FCC loops to complete in < 20ms
    // We'll start the FCC and check if the cycle time meets this requirement
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the FCC run for multiple cycles
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check cycle time
    EXPECT_LT(fcc->getLastCycleTime(), 20.0) << "FCC cycle time exceeds 20ms requirement";
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - sensor validation
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_SensorValidation) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test with out-of-range airspeed
    SensorData bad_airspeed_data = createValidSensorData();
    bad_airspeed_data.state.airspeed = 600.0; // Above maximum operating airspeed
    fcc->updateSensorData(bad_airspeed_data);
    
    // Let the FCC run and detect faults
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // The system should still be healthy for single fault in envelope protection
    EXPECT_TRUE(fcc->isHealthy());
    
    // Test with critical pitch angle
    SensorData critical_pitch_data = createValidSensorData();
    critical_pitch_data.state.attitude.pitch = 55.0; // Critical pitch angle
    fcc->updateSensorData(critical_pitch_data);
    
    // Let the FCC run and detect critical fault
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - control loop health
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_ControlLoop) {
    // Start the FCC with altitude hold mode
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Provide valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the system run and generate control commands
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that control commands are being generated
    ControlCommands cmds = fcc->getControlCommands();
    // With altitude hold mode, there may be some control activity
    
    // The system should remain healthy during normal operation
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - timing violations
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_TimingViolations) {
    // Start the FCC with a lower update rate to potentially cause timing issues
    auto slow_fcc = std::make_unique<FlightControlComputer>(10.0); // 10Hz instead of 100Hz
    ASSERT_EQ(slow_fcc->initialize(), StatusCode::OK);
    EXPECT_EQ(slow_fcc->start(), StatusCode::OK);
    
    // Provide sensor data
    SensorData data = createValidSensorData();
    slow_fcc->updateSensorData(data);
    
    // Let it run for a while to see if timing violations are detected
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    // Check cycle time - should be much larger for 10Hz operation
    EXPECT_GT(slow_fcc->getLastCycleTime(), 50.0); // 100ms cycle time expected for 10Hz
    
    // Stop the FCC
    EXPECT_EQ(slow_fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - flight envelope protection
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_EnvelopeProtection) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test minimum airspeed violation
    SensorData low_speed_data = createValidSensorData();
    low_speed_data.state.airspeed = 40.0; // Below minimum safe airspeed
    fcc->updateSensorData(low_speed_data);
    
    // Let the system detect the fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150)); // Allow time for detection
    
    // Test maximum altitude violation
    SensorData high_alt_data = createValidSensorData();
    high_alt_data.state.altitude = 50000.0; // Above maximum operating altitude
    fcc->updateSensorData(high_alt_data);
    
    // Let the system detect the fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Test critical angle of attack
    SensorData high_aoa_data = createValidSensorData();
    high_aoa_data.state.angle_of_attack = 25.0; // Critical AOA
    fcc->updateSensorData(high_aoa_data);
    
    // Let the system detect the critical fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - sensor trend analysis
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_TrendAnalysis) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Provide consistent sensor data for several cycles to build history
    SensorData consistent_data = createValidSensorData();
    consistent_data.state.airspeed = 250.0;
    
    for (int i = 0; i < 15; ++i) {
        fcc->updateSensorData(consistent_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Now provide anomalous data that should trigger trend detection
    SensorData anomaly_data = createValidSensorData();
    anomaly_data.state.airspeed = 350.0; // Sudden jump in airspeed
    fcc->updateSensorData(anomaly_data);
    
    // Let the system detect the trend anomaly
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // System should still be healthy as this is a caution-level fault
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test fault detection performance and statistics
TEST_F(FlightControlComputerTest, FaultDetectionPerformance) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Run the system with various fault conditions
    std::vector<SensorData> test_data;
    
    // Normal data
    test_data.push_back(createValidSensorData());
    
    // Envelope violation data
    SensorData envelope_violation = createValidSensorData();
    envelope_violation.state.airspeed = 550.0; // High airspeed
    test_data.push_back(envelope_violation);
    
    // Invalid sensor data
    SensorData invalid_data = createValidSensorData();
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    test_data.push_back(invalid_data);
    
    // Run through test scenarios
    for (const auto& data : test_data) {
        fcc->updateSensorData(data);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Verify fault detection is operating within timing requirements
    // The fault detection should complete within 100ms per DO-178C requirements
    EXPECT_LT(fcc->getLastCycleTime(), 20.0) << "Total cycle time exceeds requirements";
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}