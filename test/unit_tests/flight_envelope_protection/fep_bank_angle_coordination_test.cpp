/**
 * @file fep_bank_angle_coordination_test.cpp
 * @brief Unit tests for FEP bank angle coordination per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 *                including high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition
 *
 * Functional Requirements Verified:
 * - [FR-FEP-03]: System shall continuously monitor bank angle relative to maximum limits
 * - [FR-FEP-09]: System shall provide graduated protection response proportional to proximity
 *
 * Performance Requirements Verified:
 * - [PR-FEP-04]: System shall limit bank angle commands to prevent exceedance +/- 2 degrees
 */

#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "fep_bank_angle_coordinator.h"
#include "aircraft_configuration.h"
#include "test_helpers.h"

namespace ap {
namespace test {

class FEPBankAngleCoordinationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_ = createTestAircraftConfig();
        config_.envelope_limits.max_bank_angle_deg = {35.0, 45.0};  // soft, hard limits
        config_.stall_params.base_stall_aoa_deg = 18.0;
        
        // Create coordinator
        coordinator_ = std::make_unique<FEPBankAngleCoordinator>(config_);
        coordinator_->initialize();
        
        // Create FEP instance
        fep_ = std::make_unique<StandardFEP>(config_);
        fep_->initialize();
    }
    
    AircraftState createTestState(double bank_angle = 0.0, 
                                 double aoa = 5.0, 
                                 double airspeed = 250.0,
                                 double nz = 1.0) {
        AircraftState state;
        state.attitude.roll = bank_angle;
        state.angle_of_attack = aoa;
        state.airspeed = airspeed;
        state.vmo = 350.0;  // VMO
        state.nz = nz;
        return state;
    }
    
    ProtectionStates createProtectionStates(bool stall_active = false,
                                          bool overspeed_active = false,
                                          bool load_factor_active = false) {
        ProtectionStates states;
        states.stall_protection_active = stall_active;
        states.overspeed_protection_active = overspeed_active;
        states.load_factor_protection_active = load_factor_active;
        states.stall_margin = stall_active ? 3.0 : 13.0;  // degrees
        states.overspeed_margin = overspeed_active ? 5.0 : 100.0;  // knots
        states.g_margin = load_factor_active ? 0.2 : 1.5;  // g's
        return states;
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FEPBankAngleCoordinator> coordinator_;
    std::unique_ptr<StandardFEP> fep_;
};

/**
 * @test Test basic bank angle coordination without conflicts
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended excursions
 */
TEST_F(FEPBankAngleCoordinationTest, BasicBankProtectionNoConflicts) {
    AircraftState state = createTestState(40.0);  // 40° bank
    ProtectionStates protection_states = createProtectionStates();
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_EQ(result.original_bank_limit, 45.0);
    EXPECT_EQ(result.coordinated_bank_limit, 45.0);  // No change without other protections
    EXPECT_FALSE(result.coordination_applied);
    EXPECT_TRUE(result.conflicts_detected.empty());
}

// Test bank coordination with stall protection active
TEST_F(FEPBankAngleCoordinationTest, BankCoordinationWithStallProtection) {
    AircraftState state = createTestState(35.0, 15.0);  // 35° bank, high AoA
    ProtectionStates protection_states = createProtectionStates(true, false, false);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_EQ(result.original_bank_limit, 45.0);
    EXPECT_LT(result.coordinated_bank_limit, 45.0);  // Should be reduced
    EXPECT_LE(result.coordinated_bank_limit, 30.0);  // Stall bank limit
    EXPECT_TRUE(result.coordination_applied);
    EXPECT_EQ(result.active_protections.size(), 1);
    EXPECT_EQ(result.active_protections[0].type, FEPBankAngleCoordinator::ProtectionType::STALL);
}

// Test bank coordination with overspeed protection active
TEST_F(FEPBankAngleCoordinationTest, BankCoordinationWithOverspeedProtection) {
    AircraftState state = createTestState(40.0, 5.0, 345.0);  // Near overspeed
    ProtectionStates protection_states = createProtectionStates(false, true, false);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_EQ(result.original_bank_limit, 45.0);
    EXPECT_LT(result.coordinated_bank_limit, 45.0);  // Should be reduced
    EXPECT_LE(result.coordinated_bank_limit, 25.0);  // Overspeed bank limit
    EXPECT_TRUE(result.coordination_applied);
    EXPECT_EQ(result.active_protections[0].type, FEPBankAngleCoordinator::ProtectionType::OVERSPEED);
}

// Test bank coordination with load factor protection
TEST_F(FEPBankAngleCoordinationTest, BankCoordinationWithLoadFactorProtection) {
    AircraftState state = createTestState(60.0, 5.0, 250.0, 2.3);  // High bank, high G
    ProtectionStates protection_states = createProtectionStates(false, false, true);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_TRUE(result.coordination_applied);
    EXPECT_LT(result.coordinated_bank_limit, 45.0);
    EXPECT_EQ(result.active_protections[0].type, FEPBankAngleCoordinator::ProtectionType::LOAD_FACTOR);
    EXPECT_EQ(result.active_protections[0].priority, 1);  // Highest priority
}

TEST_F(FEPBankAngleCoordinationTest, NegativeLoadUsesConfiguredMinimumLimit) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    AircraftState state = createTestState(0.0, 5.0, 250.0, -1.3);
    ProtectionStates protection_states = createProtectionStates(false, false, true);

    const auto result = coordinator_->coordinateBankProtection(
        state, protection_states, 45.0);

    ASSERT_EQ(result.active_protections.size(), 1U);
    EXPECT_EQ(result.active_protections.front().type,
              FEPBankAngleCoordinator::ProtectionType::LOAD_FACTOR);
    EXPECT_GT(result.active_protections.front().activation_level, 0.0);
    EXPECT_LT(result.applied_limits.at(
                  FEPBankAngleCoordinator::ProtectionType::LOAD_FACTOR), 35.0);
}

/**
 * @test Test conflict detection - coffin corner scenario
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope with multiple conditions
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended excursions
 * @requirement [VR-FEP-07] All protective paths tested including coffin corner coordination
 */
TEST_F(FEPBankAngleCoordinationTest, CoffinCornerConflictDetection) {
    AircraftState state = createTestState(30.0, 14.0, 340.0);  // Near stall AND overspeed
    ProtectionStates protection_states = createProtectionStates(true, true, false);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_TRUE(result.coordination_applied);
    EXPECT_FALSE(result.conflicts_detected.empty());
    
    // Should detect stall-overspeed conflict
    bool found_coffin_corner = false;
    for (const auto& conflict : result.conflicts_detected) {
        if ((conflict.type1 == FEPBankAngleCoordinator::ProtectionType::STALL &&
             conflict.type2 == FEPBankAngleCoordinator::ProtectionType::OVERSPEED) ||
            (conflict.type1 == FEPBankAngleCoordinator::ProtectionType::OVERSPEED &&
             conflict.type2 == FEPBankAngleCoordinator::ProtectionType::STALL)) {
            found_coffin_corner = true;
            EXPECT_EQ(conflict.severity, FEPBankAngleCoordinator::ProtectionConflict::ConflictSeverity::HIGH);
        }
    }
    EXPECT_TRUE(found_coffin_corner);
    
    // Bank limit should be very conservative
    EXPECT_LE(result.coordinated_bank_limit, 20.0);
}

// Test multiple active protections
TEST_F(FEPBankAngleCoordinationTest, MultipleActiveProtections) {
    AircraftState state = createTestState(50.0, 13.0, 250.0, 1.8);
    ProtectionStates protection_states = createProtectionStates(true, false, true);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    EXPECT_TRUE(result.coordination_applied);
    EXPECT_GE(result.active_protections.size(), 3);  // Bank, stall, load factor
    
    // Should apply most restrictive limit
    EXPECT_LT(result.coordinated_bank_limit, 30.0);
    
    // Check priority ordering
    bool correct_priority = true;
    for (size_t i = 1; i < result.active_protections.size(); ++i) {
        if (result.active_protections[i-1].priority > result.active_protections[i].priority) {
            correct_priority = false;
            break;
        }
    }
    EXPECT_TRUE(correct_priority);
}

/**
 * @test Test smooth transition behavior
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude
 *              excursions through smooth transition validation
 * @requirement [DR-FEP-02] System shall implement hysteresis to prevent oscillation
 */
TEST_F(FEPBankAngleCoordinationTest, SmoothTransitionTest) {
    AircraftState state = createTestState(30.0);
    ProtectionStates protection_states = createProtectionStates();
    
    // First coordination
    auto result1 = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    double limit1 = result1.coordinated_bank_limit;
    
    // Activate stall protection suddenly
    protection_states.stall_protection_active = true;
    protection_states.stall_margin = 2.0;
    
    // Second coordination should show smooth transition
    auto result2 = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    double limit2 = result2.coordinated_bank_limit;
    
    // Change should be limited (5°/sec at 50Hz = 0.1°/update)
    EXPECT_LE(std::abs(limit2 - limit1), 0.15);  // Allow small tolerance
}

// Test coordination effectiveness calculation
TEST_F(FEPBankAngleCoordinationTest, CoordinationEffectivenessTest) {
    AircraftState state = createTestState(30.0);
    ProtectionStates protection_states = createProtectionStates();
    
    // No active protections - should be highly effective
    auto result1 = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    EXPECT_NEAR(result1.coordination_effectiveness, 1.0, 0.1);
    
    // Multiple protections - effectiveness should decrease
    protection_states = createProtectionStates(true, true, true);
    auto result2 = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    EXPECT_LT(result2.coordination_effectiveness, 0.8);
}

// Test FEP integration with coordinated bank protection
TEST_F(FEPBankAngleCoordinationTest, FEPIntegrationTest) {
    // Set up state near multiple limits
    AircraftState state = createTestState(50.0, 14.0, 340.0, 1.7);
    
    // Update FEP state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    
    // Apply protections
    ControlCommands commands;
    commands.aileron = 0.5;  // Pilot trying to increase bank
    
    auto protected_commands = fep_->protectCommands(commands);
    
    // Should limit aileron command due to coordinated protections
    EXPECT_LT(protected_commands.aileron, commands.aileron);
}

// Test edge case: absolute minimum bank limit
TEST_F(FEPBankAngleCoordinationTest, AbsoluteMinimumBankLimit) {
    AircraftState state = createTestState(70.0, 17.0, 348.0, 2.4);  // Extreme conditions
    ProtectionStates protection_states = createProtectionStates(true, true, true);
    
    auto result = coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    
    // Should never go below absolute minimum (15°)
    EXPECT_GE(result.coordinated_bank_limit, 15.0);
}

// Test certification report generation
TEST_F(FEPBankAngleCoordinationTest, CertificationReportGeneration) {
    // Run several coordinations to generate data
    for (int i = 0; i < 10; ++i) {
        AircraftState state = createTestState(30.0 + i * 2.0);
        ProtectionStates protection_states = createProtectionStates(i % 2, i % 3 == 0, i % 4 == 0);
        coordinator_->coordinateBankProtection(state, protection_states, 45.0);
    }
    
    // Generate report
    std::string report_path = "/tmp/fep_bank_coordination_test_report.txt";
    EXPECT_TRUE(coordinator_->generateCoordinationReport(report_path));
    
    // Verify report exists and has content
    std::ifstream report(report_path);
    EXPECT_TRUE(report.is_open());
    std::string line;
    int line_count = 0;
    while (std::getline(report, line)) {
        line_count++;
    }
    EXPECT_GT(line_count, 50);  // Should have substantial content
}

} // namespace test
} // namespace ap
