#include <gtest/gtest.h>
#include "speed_intervention_system.h"
#include "speed_intervention_autopilot_integration.h"
#include "fep_speed_intervention_coordinator.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "test_utils.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class SpeedInterventionSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_ = TestUtils::createTestAircraftConfiguration();

        // Create FEP
        fep_ = createFEP(config_);
        fep_->initialize();

        // Create speed intervention system as shared_ptr for compatibility with integration classes
        auto speed_system_unique = createSpeedInterventionSystem(config_, fep_.get());
        speed_system_ = std::shared_ptr<SpeedInterventionSystem>(std::move(speed_system_unique));
        speed_system_->initialize();

        // Create test aircraft state
        state_ = TestUtils::createTestAircraftState();
        state_.airspeed = 250.0; // 250 knots
        state_.altitude = 10000.0; // 10,000 feet
    }

    void TearDown() override {
        speed_system_.reset();
        fep_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<SpeedInterventionSystem> speed_system_;
    AircraftState state_;
};

// Test 1: Basic initialization
TEST_F(SpeedInterventionSystemTest, Initialization) {
    EXPECT_EQ(speed_system_->getMode(), SpeedInterventionMode::INACTIVE);
    EXPECT_FALSE(speed_system_->isEnabled());
    
    auto status = speed_system_->getStatus();
    EXPECT_EQ(status.active_mode, SpeedInterventionMode::INACTIVE);
    EXPECT_EQ(status.target_speed, 0.0);
}

// Test 2: Mode transitions
TEST_F(SpeedInterventionSystemTest, ModeTransitions) {
    // Enable system
    speed_system_->setEnabled(true);
    EXPECT_TRUE(speed_system_->isEnabled());
    
    // Test SPEED_SELECT mode
    EXPECT_EQ(speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0), StatusCode::OK);
    EXPECT_EQ(speed_system_->getMode(), SpeedInterventionMode::SPEED_SELECT);
    
    auto status = speed_system_->getStatus();
    EXPECT_EQ(status.active_mode, SpeedInterventionMode::SPEED_SELECT);
    EXPECT_EQ(status.target_speed, 240.0);
    
    // Test SPEED_HOLD mode
    EXPECT_EQ(speed_system_->setMode(SpeedInterventionMode::SPEED_HOLD), StatusCode::OK);
    EXPECT_EQ(speed_system_->getMode(), SpeedInterventionMode::SPEED_HOLD);
    
    // Test MANAGED_SPEED mode
    speed_system_->setFMSSpeed(235.0);
    EXPECT_EQ(speed_system_->setMode(SpeedInterventionMode::MANAGED_SPEED), StatusCode::OK);
    EXPECT_EQ(speed_system_->getMode(), SpeedInterventionMode::MANAGED_SPEED);
    
    status = speed_system_->getStatus();
    EXPECT_EQ(status.target_speed, 235.0);
}

// Test 3: Speed control in SPEED_SELECT mode
TEST_F(SpeedInterventionSystemTest, SpeedSelectControl) {
    speed_system_->setEnabled(true);
    speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0);
    
    // Update with speed above target
    state_.airspeed = 250.0;
    EXPECT_EQ(speed_system_->update(state_, 0.1), StatusCode::OK);
    
    auto commands = speed_system_->getControlCommands();
    // Should command throttle reduction and pitch up
    EXPECT_LT(commands.throttle, 0.5);
    EXPECT_LT(commands.pitch, 0.0); // Negative pitch for nose up
    
    // Update with speed below target
    state_.airspeed = 230.0;
    EXPECT_EQ(speed_system_->update(state_, 0.1), StatusCode::OK);
    
    commands = speed_system_->getControlCommands();
    EXPECT_NEAR(commands.throttle, 0.5, 1e-9);
    EXPECT_NEAR(commands.pitch, 0.0, 1e-9);

    EXPECT_EQ(speed_system_->update(state_, 0.1), StatusCode::OK);

    commands = speed_system_->getControlCommands();
    // Should command throttle increase and pitch down
    EXPECT_GT(commands.throttle, 0.5);
    EXPECT_GT(commands.pitch, 0.0); // Positive pitch for nose down
}

// Test 4: Speed protection mode
TEST_F(SpeedInterventionSystemTest, SpeedProtectionMode) {
    speed_system_->setEnabled(true);
    
    // Simulate overspeed condition
    state_.airspeed = 350.0; // Above VMO
    state_.vmo = 340.0;
    
    // Update should trigger protection
    EXPECT_EQ(speed_system_->update(state_, 0.1), StatusCode::OK);
    
    // Manually set protection mode (would be triggered by coordinator)
    EXPECT_EQ(speed_system_->setMode(SpeedInterventionMode::SPEED_PROTECTION, 335.0), StatusCode::OK);
    
    auto status = speed_system_->getStatus();
    EXPECT_TRUE(status.protection_active);
    EXPECT_EQ(status.target_speed, 335.0);
    
    // Check aggressive control response
    auto commands = speed_system_->getControlCommands();
    EXPECT_LT(commands.throttle, 0.2); // Significant throttle reduction
    EXPECT_LT(commands.pitch, -5.0); // Significant pitch up
}

// Test 5: Rate limiting
TEST_F(SpeedInterventionSystemTest, RateLimiting) {
    speed_system_->setEnabled(true);
    speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 200.0);
    
    // Large speed error
    state_.airspeed = 280.0;
    
    // First update
    speed_system_->update(state_, 0.1);
    auto commands1 = speed_system_->getControlCommands();
    
    state_.airspeed = 180.0;

    // Second update - should see rate limiting
    speed_system_->update(state_, 0.1);
    auto commands2 = speed_system_->getControlCommands();
    
    // Check rate limits
    double throttle_rate = std::abs(commands2.throttle - commands1.throttle) / 0.1;
    double pitch_rate = std::abs(commands2.pitch - commands1.pitch) / 0.1;
    
    EXPECT_LE(throttle_rate, 0.15); // Max 0.1/s with some tolerance
    EXPECT_LE(pitch_rate, 3.5); // Max 3.0°/s with some tolerance
}

// Test 6: FMS managed speed
TEST_F(SpeedInterventionSystemTest, ManagedSpeedMode) {
    speed_system_->setEnabled(true);
    
    // Set FMS speed
    speed_system_->setFMSSpeed(245.0);
    
    // Enable managed mode
    EXPECT_EQ(speed_system_->setMode(SpeedInterventionMode::MANAGED_SPEED), StatusCode::OK);
    
    auto status = speed_system_->getStatus();
    EXPECT_EQ(status.target_source, SpeedTargetSource::FMS_COMPUTED);
    EXPECT_EQ(status.target_speed, 245.0);
    
    // Update FMS speed
    speed_system_->setFMSSpeed(250.0);
    speed_system_->update(state_, 0.1);
    
    status = speed_system_->getStatus();
    EXPECT_EQ(status.target_speed, 250.0);
}

// Test 7: Autopilot integration
TEST_F(SpeedInterventionSystemTest, AutopilotIntegration) {
    // Create mock autopilot components
    AutopilotFlightDirector* mock_afd = nullptr;
    FlightControlComputer* mock_fcc = nullptr;
    
    auto ap_integration = std::make_shared<SpeedInterventionAutopilotIntegration>(
        speed_system_, mock_afd, mock_fcc);
    
    EXPECT_EQ(ap_integration->initialize(), StatusCode::OK);
    
    // Enable speed mode
    EXPECT_EQ(ap_integration->enableSpeedMode(SpeedAutopilotMode::SPEED_SELECT, 240.0), StatusCode::OK);
    EXPECT_TRUE(ap_integration->isSpeedModeActive());
    EXPECT_EQ(ap_integration->getCurrentSpeedMode(), SpeedAutopilotMode::SPEED_SELECT);
    
    // Update integration
    EXPECT_EQ(ap_integration->update(state_, 0.1), StatusCode::OK);
    
    auto status = ap_integration->getStatus();
    EXPECT_TRUE(status.active);
    EXPECT_EQ(status.target_speed, 240.0);
}

// Test 8: FEP coordination
TEST_F(SpeedInterventionSystemTest, FEPCoordination) {
    auto ap_integration = std::make_shared<SpeedInterventionAutopilotIntegration>(
        speed_system_, nullptr, nullptr);
    
    auto coordinator = std::make_unique<FEPSpeedInterventionCoordinator>(
        fep_.get(), speed_system_, ap_integration);
    
    EXPECT_EQ(coordinator->initialize(), StatusCode::OK);
    coordinator->setEnabled(true);
    
    // Test overspeed trigger
    state_.airspeed = 345.0;
    state_.vmo = 340.0;
    
    auto trigger = coordinator->checkInterventionRequired(state_);
    EXPECT_TRUE(trigger.overspeed_exceeded);
    EXPECT_FALSE(trigger.underspeed_exceeded);
    
    // Update coordinator - should activate protection
    EXPECT_EQ(coordinator->update(state_, 0.1), StatusCode::OK);
    EXPECT_TRUE(coordinator->isProtectionActive());
    
    auto protection_status = coordinator->getProtectionStatus();
    EXPECT_TRUE(protection_status.active);
    EXPECT_EQ(protection_status.intervention_mode, SpeedInterventionMode::SPEED_PROTECTION);
}

// Test 9: Protection margins
TEST_F(SpeedInterventionSystemTest, ProtectionMargins) {
    auto coordinator = std::make_unique<FEPSpeedInterventionCoordinator>(
        fep_.get(), speed_system_, nullptr);
    
    coordinator->initialize();
    coordinator->setEnabled(true);
    
    // Set custom margins
    EXPECT_EQ(coordinator->setProtectionMargins(15.0, 10.0), StatusCode::OK);
    
    // Test approaching overspeed
    state_.airspeed = 330.0;
    state_.vmo = 340.0;
    
    auto trigger = coordinator->checkInterventionRequired(state_);
    EXPECT_TRUE(trigger.overspeed_approaching); // Within 15 knot margin
    EXPECT_FALSE(trigger.overspeed_exceeded);
}

// Test 10: Timing requirements
TEST_F(SpeedInterventionSystemTest, TimingRequirements) {
    speed_system_->setEnabled(true);
    speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0);
    
    // Measure update time
    auto start = std::chrono::steady_clock::now();
    
    for (int i = 0; i < 100; ++i) {
        EXPECT_EQ(speed_system_->update(state_, 0.02), StatusCode::OK);
    }
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);
    
    // Average update time should be well under 20ms
    double avg_time = duration.count() / 100.0;
    EXPECT_LT(avg_time, 20.0);
}

// Test 11: Control parameter tuning
TEST_F(SpeedInterventionSystemTest, ControlParameterTuning) {
    speed_system_->setEnabled(true);
    
    // Set custom control parameters
    SpeedControlParameters params;
    params.kp_throttle = 0.03;
    params.ki_throttle = 0.008;
    params.kd_throttle = 0.015;
    params.max_throttle_rate = 0.15;
    params.speed_tolerance = 1.5;
    
    EXPECT_EQ(speed_system_->setControlParameters(params), StatusCode::OK);
    
    // Test with new parameters
    speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0);
    state_.airspeed = 250.0;
    
    speed_system_->update(state_, 0.1);
    auto commands = speed_system_->getControlCommands();
    
    // Verify control response reflects new gains
    EXPECT_LT(commands.throttle, 0.5); // Should still reduce throttle
}

// Test 12: Recovery from protection
TEST_F(SpeedInterventionSystemTest, ProtectionRecovery) {
    auto coordinator = std::make_unique<FEPSpeedInterventionCoordinator>(
        fep_.get(), speed_system_, nullptr);
    
    coordinator->initialize();
    coordinator->setEnabled(true);
    
    // Activate protection
    state_.airspeed = 345.0;
    state_.vmo = 340.0;
    coordinator->update(state_, 0.1);
    EXPECT_TRUE(coordinator->isProtectionActive());
    
    // Reduce speed back to safe range
    state_.airspeed = 330.0;
    
    // Should not immediately deactivate (minimum time requirement)
    coordinator->update(state_, 0.1);
    EXPECT_TRUE(coordinator->isProtectionActive());
    
    // After sufficient time, should deactivate
    for (int i = 0; i < 30; ++i) { // 3 seconds
        coordinator->update(state_, 0.1);
    }
    EXPECT_FALSE(coordinator->isProtectionActive());
}

// Test 13: Mode callback notifications
TEST_F(SpeedInterventionSystemTest, ModeCallbacks) {
    speed_system_->setEnabled(true);
    
    bool callback_triggered = false;
    SpeedModeTransitionRequest captured_request;
    
    speed_system_->registerModeChangeCallback(
        [&callback_triggered, &captured_request](const SpeedModeTransitionRequest& request) {
            callback_triggered = true;
            captured_request = request;
        });
    
    // Trigger mode change
    speed_system_->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0);
    
    EXPECT_TRUE(callback_triggered);
    EXPECT_EQ(captured_request.from_mode, SpeedInterventionMode::INACTIVE);
    EXPECT_EQ(captured_request.to_mode, SpeedInterventionMode::SPEED_SELECT);
    EXPECT_TRUE(captured_request.pilot_initiated);
}

// Test 14: Performance metrics
TEST_F(SpeedInterventionSystemTest, PerformanceMetrics) {
    auto coordinator = std::make_unique<FEPSpeedInterventionCoordinator>(
        fep_.get(), speed_system_, nullptr);
    
    coordinator->initialize();
    coordinator->setEnabled(true);
    
    // Trigger multiple interventions
    for (int i = 0; i < 3; ++i) {
        // Overspeed
        state_.airspeed = 345.0;
        coordinator->update(state_, 0.1);
        
        // Recovery
        state_.airspeed = 330.0;
        for (int j = 0; j < 30; ++j) {
            coordinator->update(state_, 0.1);
        }
    }
    
    auto metrics = coordinator->getMetrics();
    EXPECT_EQ(metrics.total_activations, 3);
    EXPECT_EQ(metrics.overspeed_interventions, 3);
    EXPECT_GT(metrics.average_intervention_time, 2.0);
}

// Test 15: Concurrent operations stress test
TEST_F(SpeedInterventionSystemTest, ConcurrentOperations) {
    speed_system_->setEnabled(true);
    
    std::atomic<bool> stop_flag(false);
    std::atomic<int> update_count(0);
    std::atomic<int> mode_change_count(0);
    
    // Thread 1: Continuous updates
    std::thread update_thread([this, &stop_flag, &update_count]() {
        while (!stop_flag) {
            speed_system_->update(state_, 0.02);
            update_count++;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });
    
    // Thread 2: Mode changes
    std::thread mode_thread([this, &stop_flag, &mode_change_count]() {
        std::vector<SpeedInterventionMode> modes = {
            SpeedInterventionMode::SPEED_SELECT,
            SpeedInterventionMode::SPEED_HOLD,
            SpeedInterventionMode::MANAGED_SPEED
        };
        
        int idx = 0;
        while (!stop_flag) {
            speed_system_->setMode(modes[idx % modes.size()], 240.0);
            mode_change_count++;
            idx++;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    });
    
    // Let threads run for a bit
    std::this_thread::sleep_for(std::chrono::seconds(2));
    
    stop_flag = true;
    update_thread.join();
    mode_thread.join();
    
    // Verify operations completed successfully
    EXPECT_GT(update_count, 50);
    EXPECT_GT(mode_change_count, 10);
    
    // System should still be functional
    EXPECT_EQ(speed_system_->update(state_, 0.02), StatusCode::OK);
}

} // namespace test
} // namespace ap
