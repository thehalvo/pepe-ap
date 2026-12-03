#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "../fcc_memory_protection_test_support.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace ap;
using namespace testing;

class EnhancedFCCIntegrationTest : public Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.max_speed = 250.0;
        config_.stall_speed = 65.0;
        config_.approach_category = "B";
        
        // Create FCC with 50Hz update rate
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(test::connectSimulationMemoryProtection(*fcc_));
        
        // Create and configure FEP
        fep_ = createFEP(config_);
        fep_->initialize();
        
        // Create and configure SPS
        sps_ = createSPS(config_);
        sps_->initialize();
        
        // Set aircraft configuration and safety systems
        fcc_->setAircraftConfiguration(config_);
        fcc_->setFEP(fep_);
        fcc_->setSPS(sps_);
        
        // Initialize FCC
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
        
        // Create valid sensor data
        sensor_data_.state.attitude = {0.0, 0.0, 0.0}; // Level flight
        sensor_data_.state.pitch_rate = 0.0;
        sensor_data_.state.roll_rate = 0.0;
        sensor_data_.state.yaw_rate = 0.0;
        sensor_data_.state.airspeed = 120.0;
        sensor_data_.state.altitude = 5000.0;
        sensor_data_.state.angle_of_attack = 3.0;
        sensor_data_.state.sideslip_angle = 0.0;
        sensor_data_.airspeed_valid = true;
        sensor_data_.altitude_valid = true;
        sensor_data_.attitude_valid = true;
        sensor_data_.aoa_valid = true;
        sensor_data_.rates_valid = true;
    }
    
    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    SensorData sensor_data_;
};

// Test basic FCC operation
TEST_F(EnhancedFCCIntegrationTest, BasicOperation) {
    // Start the FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Update sensor data
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Set targets
    fcc_->setTargets(5100.0, 90.0, 0.0); // Climb 100 feet, heading 90
    
    // Let it run for a short time
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that FCC is healthy
    EXPECT_TRUE(fcc_->isHealthy());
    
    // Get control commands
    ControlCommands commands = fcc_->getControlCommands();
    
    // Commands should be valid
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
    EXPECT_GE(commands.aileron, -1.0);
    EXPECT_LE(commands.aileron, 1.0);
    EXPECT_GE(commands.rudder, -1.0);
    EXPECT_LE(commands.rudder, 1.0);
    
    // Stop the FCC
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test timing requirements (20ms cycle time)
TEST_F(EnhancedFCCIntegrationTest, TimingRequirements) {
    // Start the FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Set mode and targets
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(5200.0, 180.0, 500.0);
    
    // Update sensor data continuously and monitor timing
    auto start_time = std::chrono::steady_clock::now();
    int update_count = 0;
    
    for (int i = 0; i < 50; ++i) { // Run for 50 cycles
        // Update sensor data
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
        
        // Sleep for one cycle (20ms)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        
        // Check cycle time
        double cycle_time = fcc_->getLastCycleTime();
        EXPECT_LT(cycle_time, 20.0) << "Cycle time exceeds 20ms requirement";
        
        update_count++;
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Should have completed in approximately 1 second (50 * 20ms)
    EXPECT_LT(duration.count(), 1200); // Allow some tolerance
    EXPECT_GT(duration.count(), 800);
    
    // CPU utilization should be under 70%
    EXPECT_LT(fcc_->getCpuUtilization(), 70.0);
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test all autopilot modes
TEST_F(EnhancedFCCIntegrationTest, AllAutopilotModes) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Test each autopilot mode
    std::vector<AutopilotMode> modes = {
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };
    
    for (AutopilotMode mode : modes) {
        // Set mode
        ASSERT_EQ(fcc_->setMode(mode), StatusCode::OK);
        EXPECT_EQ(fcc_->getMode(), mode);
        
        // Set appropriate targets
        switch (mode) {
            case AutopilotMode::ALTITUDE_HOLD:
                fcc_->setTargets(5500.0, 0.0, 0.0);
                break;
            case AutopilotMode::HEADING_HOLD:
                fcc_->setTargets(5000.0, 270.0, 0.0);
                break;
            case AutopilotMode::CLIMB:
                fcc_->setTargets(6000.0, 0.0, 1000.0);
                break;
            case AutopilotMode::DESCENT:
                fcc_->setTargets(4000.0, 0.0, -800.0);
                break;
            case AutopilotMode::APPROACH:
                fcc_->setTargets(3000.0, 90.0, -500.0);
                break;
            case AutopilotMode::GO_AROUND:
                fcc_->setTargets(4000.0, 0.0, 1500.0);
                break;
            default:
                break;
        }
        
        // Update sensor data
        ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
        
        // Let it run briefly
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        
        // Check commands are valid
        ControlCommands commands = fcc_->getControlCommands();
        EXPECT_TRUE(std::isfinite(commands.elevator));
        EXPECT_TRUE(std::isfinite(commands.aileron));
        EXPECT_TRUE(std::isfinite(commands.rudder));
        EXPECT_GE(commands.elevator, -1.0);
        EXPECT_LE(commands.elevator, 1.0);
        EXPECT_GE(commands.aileron, -1.0);
        EXPECT_LE(commands.aileron, 1.0);
        EXPECT_GE(commands.rudder, -1.0);
        EXPECT_LE(commands.rudder, 1.0);
        
        // FCC should remain healthy
        EXPECT_TRUE(fcc_->isHealthy());
    }
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test flight phase adaptation
TEST_F(EnhancedFCCIntegrationTest, FlightPhaseAdaptation) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Test takeoff phase
    sensor_data_.state.altitude = 500.0; // Low altitude
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::CLIMB), StatusCode::OK);
    fcc_->setFlightPhase(FlightPhase::TAKEOFF);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::TAKEOFF);
    
    // Test cruise phase
    sensor_data_.state.altitude = 8000.0; // Cruise altitude
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setFlightPhase(FlightPhase::CRUISE);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::CRUISE);
    
    // Test approach phase
    sensor_data_.state.altitude = 2000.0; // Approach altitude
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    fcc_->setFlightPhase(FlightPhase::APPROACH);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::APPROACH);
    
    // FCC should remain healthy throughout
    EXPECT_TRUE(fcc_->isHealthy());
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test safety system integration
TEST_F(EnhancedFCCIntegrationTest, SafetySystemIntegration) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Test near-stall condition
    sensor_data_.state.airspeed = 70.0; // Near stall speed
    sensor_data_.state.angle_of_attack = 15.0; // High AoA
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(6000.0, 0.0, 0.0); // Request climb
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Safety systems should limit commands
    ControlCommands commands = fcc_->getControlCommands();
    
    // Commands should still be valid but potentially limited
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
    
    // Test overspeed condition
    sensor_data_.state.airspeed = 240.0; // Near max speed
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    fcc_->setTargets(4000.0, 0.0, 0.0); // Request descent
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    commands = fcc_->getControlCommands();
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test fault tolerance
TEST_F(EnhancedFCCIntegrationTest, FaultTolerance) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Start with valid operation
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(5100.0, 90.0, 0.0);
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_TRUE(fcc_->isHealthy());
    
    // Inject invalid sensor data
    SensorData invalid_data = sensor_data_;
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    
    StatusCode status = fcc_->updateSensorData(invalid_data);
    EXPECT_EQ(status, StatusCode::ERROR_SENSOR_FAILURE);
    
    // Let it run briefly with invalid data
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Should still generate safe commands
    ControlCommands commands = fcc_->getControlCommands();
    EXPECT_TRUE(std::isfinite(commands.elevator));
    EXPECT_TRUE(std::isfinite(commands.aileron));
    EXPECT_TRUE(std::isfinite(commands.rudder));
    
    // Restore valid data
    ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test tracking accuracy requirements
TEST_F(EnhancedFCCIntegrationTest, TrackingAccuracy) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Test altitude hold accuracy (±50 ft requirement)
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(5000.0, 0.0, 0.0); // Hold current altitude
    
    // Run for several cycles to let it settle
    for (int i = 0; i < 20; ++i) {
        ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Check that altitude error would be within requirements
    // (In a real test, we'd have a flight dynamics model to verify this)
    ControlCommands commands = fcc_->getControlCommands();
    EXPECT_LT(std::abs(commands.elevator), 0.5); // Should not need large corrections
    
    // Test heading hold accuracy (±2° requirement)
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    fcc_->setTargets(5000.0, 0.0, 0.0); // Hold current heading (0°)
    
    for (int i = 0; i < 20; ++i) {
        ASSERT_EQ(fcc_->updateSensorData(sensor_data_), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    commands = fcc_->getControlCommands();
    EXPECT_LT(std::abs(commands.aileron), 0.3); // Should not need large corrections
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

// Test concurrent operation and thread safety
TEST_F(EnhancedFCCIntegrationTest, ThreadSafety) {
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(5200.0, 45.0, 0.0);
    
    // Run concurrent operations
    std::atomic<bool> stop_test{false};
    std::atomic<int> sensor_updates{0};
    std::atomic<int> command_reads{0};
    
    // Thread 1: Update sensor data
    std::thread sensor_thread([&]() {
        SensorData data = sensor_data_;
        while (!stop_test) {
            data.timestamp = std::chrono::steady_clock::now();
            fcc_->updateSensorData(data);
            sensor_updates++;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    
    // Thread 2: Read control commands
    std::thread command_thread([&]() {
        while (!stop_test) {
            ControlCommands commands = fcc_->getControlCommands();
            EXPECT_TRUE(std::isfinite(commands.elevator));
            EXPECT_TRUE(std::isfinite(commands.aileron));
            EXPECT_TRUE(std::isfinite(commands.rudder));
            command_reads++;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    
    // Let it run for a short time
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    stop_test = true;
    
    sensor_thread.join();
    command_thread.join();
    
    // Should have processed many updates
    EXPECT_GT(sensor_updates, 10);
    EXPECT_GT(command_reads, 20);
    
    // FCC should remain healthy
    EXPECT_TRUE(fcc_->isHealthy());
    
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
}

} // namespace (anonymous)

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
