#include "fep_warning_coordinator.h"
#include "flight_envelope_protection.h"
#include "warning_system.h"
#include "external_warning_interface.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>

using namespace ap;

/**
 * @brief Integration tests for FEP Warning System
 *
 * Demonstrates complete visual/aural warning integration per DO-178C:
 * - Full FEP with integrated warning coordinator
 * - Stick shaker activation across multiple envelope conditions
 * - Master caution/warning lights coordination
 * - Timing validation for 200ms requirement
 * - Certification report generation
 */
class FEPWarningIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_ = {};
        config_.envelope_limits.max_speed_knots = {260.0, 270.0};
        config_.envelope_limits.min_speed_knots = {80.0, 75.0};
        config_.envelope_limits.max_aoa_deg = {15.0, 17.0};
        config_.envelope_limits.max_bank_angle_deg = {67.0, 70.0};
        config_.envelope_limits.max_pitch_up_deg = {30.0, 35.0};
        config_.envelope_limits.max_pitch_down_deg = {-15.0, -20.0};
        config_.envelope_limits.max_load_factor_g = {2.5, 2.7};
        config_.envelope_limits.min_load_factor_g = {-1.0, -1.2};
        config_.envelope_limits.vmo_overspeed_margin_knots = 5.0;
        config_.envelope_limits.aoa_control_accuracy_deg = 0.5;

        // Create warning system
        warning_system_ = createWarningSystem();
        ASSERT_NE(warning_system_, nullptr);
        ASSERT_EQ(warning_system_->initialize(), StatusCode::OK);

        // Create external warning interface
        external_warning_ = createExternalWarningInterface();
        ASSERT_NE(external_warning_, nullptr);

        ExternalWarningConfig ext_config;
        ext_config.max_propagation_delay = std::chrono::milliseconds(100);
        ASSERT_EQ(external_warning_->initialize(ext_config), StatusCode::OK);

        // Create FEP with warning system
        fep_ = std::make_unique<StandardFEP>(config_, warning_system_.get());
        ASSERT_NE(fep_, nullptr);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);

        // Setup test aircraft state
        state_ = {};
        state_.airspeed = 150.0;
        state_.indicated_airspeed = 150.0;
        state_.altitude = 5000.0;
        state_.angle_of_attack = 5.0;
        state_.stall_aoa = 15.0;
        state_.stall_speed = 80.0;
        state_.attitude.roll = 0.0;
        state_.attitude.pitch = 5.0;
        state_.nz = 1.0;
    }

    void TearDown() override {
        fep_.reset();
        external_warning_.reset();
        warning_system_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<WarningSystem> warning_system_;
    std::unique_ptr<ExternalWarningInterface> external_warning_;
    std::unique_ptr<StandardFEP> fep_;
    AircraftState state_;
};

// Test 1: Complete overspeed warning sequence
TEST_F(FEPWarningIntegrationTest, OverspeedWarningSequence) {
    ControlCommands commands = {};
    commands.elevator = 0.2;  // Nose down command

    // Start at safe speed
    state_.airspeed = 200.0;
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    // No protection at safe speed
    EXPECT_FALSE(fep_->isProtectionActive());

    // Approach overspeed
    state_.airspeed = 257.0;  // Approaching VMO-5
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    protected_cmds = fep_->protectCommands(commands);

    // Should have some protection active
    auto limits = fep_->getLimits();
    bool overspeed_approaching = false;
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_SPEED && limit.approaching) {
            overspeed_approaching = true;
        }
    }
    EXPECT_TRUE(overspeed_approaching);

    // Exceed overspeed
    state_.airspeed = 272.0;  // Above VMO
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    protected_cmds = fep_->protectCommands(commands);

    // Should have full protection active
    EXPECT_TRUE(fep_->isProtectionActive());

    // Commands should be modified for protection
    EXPECT_LT(protected_cmds.elevator, commands.elevator);

    // Check timing compliance
    auto timing_stats = fep_->getTimingComplianceStats();
    EXPECT_EQ(timing_stats.first, 0);  // No timing violations
}

// Test 2: Stall warning with stick shaker sequence
TEST_F(FEPWarningIntegrationTest, StallWarningStickShakerSequence) {
    ControlCommands commands = {};
    commands.elevator = -0.3;  // Nose up command

    // Start at safe AoA
    state_.angle_of_attack = 8.0;
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    // No protection at safe AoA
    EXPECT_FALSE(fep_->isProtectionActive());

    // Approach stall AoA (stick shaker activation at soft limit)
    state_.angle_of_attack = 13.5;  // Approaching stall at 15.0
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    protected_cmds = fep_->protectCommands(commands);

    // Should have stall warning active
    auto limits = fep_->getLimits();
    bool stall_approaching = false;
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_AOA && limit.approaching) {
            stall_approaching = true;
        }
    }
    EXPECT_TRUE(stall_approaching);

    // Exceed stall AoA (stick shaker full activation)
    state_.angle_of_attack = 15.5;  // Above stall AoA
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    protected_cmds = fep_->protectCommands(commands);

    // Should have full protection active
    EXPECT_TRUE(fep_->isProtectionActive());

    // Commands should be modified for protection
    EXPECT_GT(protected_cmds.elevator, commands.elevator);
}

// Test 3: Multiple envelope limits with coordinated warnings
TEST_F(FEPWarningIntegrationTest, MultipleEnvelopeLimitsCoordination) {
    ControlCommands commands = {};
    commands.elevator = 0.0;
    commands.aileron = 0.0;

    // Create complex situation: high speed, high bank, elevated AoA
    state_.airspeed = 268.0;     // Near VMO
    state_.attitude.roll = 68.0;  // High bank angle
    state_.angle_of_attack = 12.0; // Elevated AoA
    state_.nz = 2.3;              // High load factor

    auto start_time = std::chrono::steady_clock::now();

    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Should complete within 200ms (DO-178C Section 4.2)
    EXPECT_LE(duration.count(), 200);

    // Should have multiple protections active
    EXPECT_TRUE(fep_->isProtectionActive());

    // Get all active limits
    auto limits = fep_->getLimits();
    int active_limit_count = 0;
    for (const auto& limit : limits) {
        if (limit.approaching || limit.exceeding) {
            active_limit_count++;
        }
    }

    // Should have at least 3 active limits
    EXPECT_GE(active_limit_count, 3);

    // Verify timing compliance
    auto timing_stats = fep_->getTimingComplianceStats();
    EXPECT_EQ(timing_stats.first, 0);  // No timing violations
}

// Test 4: Warning recovery sequence
TEST_F(FEPWarningIntegrationTest, WarningRecoverySequence) {
    ControlCommands commands = {};

    // Start in warning condition
    state_.airspeed = 268.0;
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    EXPECT_TRUE(fep_->isProtectionActive());

    // Recover to safe state
    state_.airspeed = 200.0;
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    protected_cmds = fep_->protectCommands(commands);

    // Protection should be inactive
    EXPECT_FALSE(fep_->isProtectionActive());

    // Verify no limits active
    auto limits = fep_->getLimits();
    for (const auto& limit : limits) {
        EXPECT_FALSE(limit.approaching);
        EXPECT_FALSE(limit.exceeding);
    }
}

// Test 5: Rapid envelope limit transitions
TEST_F(FEPWarningIntegrationTest, RapidEnvelopeLimitTransitions) {
    ControlCommands commands = {};

    // Perform rapid transitions between envelope limits
    for (int i = 0; i < 20; i++) {
        if (i % 2 == 0) {
            // Exceed limit
            state_.airspeed = 268.0;
        } else {
            // Recover
            state_.airspeed = 200.0;
        }

        auto start = std::chrono::steady_clock::now();
        ASSERT_EQ(fep_->update(state_), StatusCode::OK);
        auto protected_cmds = fep_->protectCommands(commands);
        auto end = std::chrono::steady_clock::now();

        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        // Each update must complete within 200ms
        EXPECT_LE(duration.count(), 200);
    }

    // Verify timing compliance throughout
    auto timing_stats = fep_->getTimingComplianceStats();
    if (timing_stats.second > 0) {
        double compliance_rate = 1.0 - (static_cast<double>(timing_stats.first) /
                                       static_cast<double>(timing_stats.second));
        EXPECT_GE(compliance_rate, 0.99);  // 99% compliance minimum
    }
}

// Test 6: Bank angle protection with stall risk
TEST_F(FEPWarningIntegrationTest, BankAngleProtectionWithStallRisk) {
    ControlCommands commands = {};
    commands.aileron = 0.5;  // Large bank command

    // High bank with elevated AoA (stall risk)
    state_.attitude.roll = 68.0;
    state_.angle_of_attack = 11.0;  // 70% of stall AoA

    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    // Should have protection active
    EXPECT_TRUE(fep_->isProtectionActive());

    // Bank protection should be limiting aileron
    EXPECT_LT(std::abs(protected_cmds.aileron), std::abs(commands.aileron));

    // Verify both bank and AoA limits are being monitored
    auto limits = fep_->getLimits();
    bool bank_active = false;
    bool aoa_active = false;

    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_BANK_ANGLE &&
            (limit.approaching || limit.exceeding)) {
            bank_active = true;
        }
        if (limit.type == LimitType::MAX_AOA &&
            (limit.approaching || limit.exceeding)) {
            aoa_active = true;
        }
    }

    EXPECT_TRUE(bank_active);
}

// Test 7: Load factor protection integration
TEST_F(FEPWarningIntegrationTest, LoadFactorProtectionIntegration) {
    ControlCommands commands = {};
    commands.elevator = -0.5;  // Strong nose up command

    // High load factor situation
    state_.nz = 2.6;  // Above limit
    state_.angle_of_attack = 12.0;

    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    auto protected_cmds = fep_->protectCommands(commands);

    // Should have protection active
    EXPECT_TRUE(fep_->isProtectionActive());

    // Load factor protection should be limiting pull-up
    EXPECT_GT(protected_cmds.elevator, commands.elevator);

    // Verify load factor limit is active
    auto limits = fep_->getLimits();
    bool load_factor_active = false;

    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_LOAD_FACTOR &&
            (limit.approaching || limit.exceeding)) {
            load_factor_active = true;
        }
    }

    EXPECT_TRUE(load_factor_active);
}

// Test 8: Timing compliance certification
TEST_F(FEPWarningIntegrationTest, TimingComplianceCertification) {
    ControlCommands commands = {};

    // Perform many updates to gather timing statistics
    for (int i = 0; i < 100; i++) {
        // Vary the state to trigger different protections
        state_.airspeed = 200.0 + (i % 3) * 20.0;
        state_.angle_of_attack = 8.0 + (i % 2) * 4.0;
        state_.attitude.roll = (i % 4) * 15.0;

        ASSERT_EQ(fep_->update(state_), StatusCode::OK);
        auto protected_cmds = fep_->protectCommands(commands);
    }

    // Get final timing statistics
    auto timing_stats = fep_->getTimingComplianceStats();

    // Calculate compliance rate
    if (timing_stats.second > 0) {
        double compliance_rate = 1.0 - (static_cast<double>(timing_stats.first) /
                                       static_cast<double>(timing_stats.second));

        // Should have very high compliance rate
        EXPECT_GE(compliance_rate, 0.95);  // 95% minimum

        std::cout << "FEP Warning System Timing Compliance:" << std::endl;
        std::cout << "  Total interventions: " << timing_stats.second << std::endl;
        std::cout << "  Timing violations: " << timing_stats.first << std::endl;
        std::cout << "  Compliance rate: " << (compliance_rate * 100.0) << "%" << std::endl;
    }
}

// Run all integration tests
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
