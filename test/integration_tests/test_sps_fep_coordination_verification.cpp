/**
 * @file test_sps_fep_coordination_verification.cpp
 * @brief Integration tests for SPS-FEP coordination verification
 *
 * Validates formal coordination between Stall Protection System and
 * Flight Envelope Protection according to DO-178C and ARP4754A requirements.
 */

#include <gtest/gtest.h>
#include "sps_fep_coordination_verifier.h"
#include "stall_protection.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "test_utils.h"
#include <thread>
#include <chrono>
#include <vector>

namespace ap {
namespace test {

class SPSFEPCoordinationVerificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = TestUtils::createTestAircraftConfiguration();

        // Create SPS instance
        sps_ = createSPS(config_);
        ASSERT_NE(sps_, nullptr);
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);

        // Create FEP instance
        fep_ = std::make_unique<StandardFEP>(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);

        // Create coordination verifier
        verifier_ = createSPSFEPCoordinationVerifier();
        ASSERT_NE(verifier_, nullptr);

        // Initialize verifier
        ASSERT_EQ(verifier_->initialize(sps_.get(), fep_.get()), StatusCode::OK);

        // Create test states
        setupTestStates();
    }

    void TearDown() override {
        if (verifier_) {
            auto result = verifier_->stopVerification();
            // Log any failures for debugging
            if (!result.passed) {
                std::cout << "Verification failed with " << result.violations.size()
                          << " violations" << std::endl;
            }
        }
    }

    void setupTestStates() {
        // Normal flight state
        normal_state_.airspeed = 250.0;
        normal_state_.altitude = 10000.0;
        normal_state_.angle_of_attack = 5.0;
        normal_state_.attitude.roll = 0.0;
        normal_state_.attitude.pitch = 2.5;

        // Approaching stall state
        stall_state_ = normal_state_;
        stall_state_.angle_of_attack = 14.0;
        stall_state_.airspeed = 140.0;

        // Overspeed state
        overspeed_state_ = normal_state_;
        overspeed_state_.airspeed = 345.0;  // Near VMO

        // High bank angle state
        high_bank_state_ = normal_state_;
        high_bank_state_.attitude.roll = 45.0;

        // Combined threat state
        combined_threat_state_ = normal_state_;
        combined_threat_state_.angle_of_attack = 13.0;
        combined_threat_state_.airspeed = 340.0;
        combined_threat_state_.attitude.roll = 35.0;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    std::unique_ptr<SPSFEPCoordinationVerifier> verifier_;

    AircraftState normal_state_;
    AircraftState stall_state_;
    AircraftState overspeed_state_;
    AircraftState high_bank_state_;
    AircraftState combined_threat_state_;
};

/**
 * @test Basic coordination verification
 */
TEST_F(SPSFEPCoordinationVerificationTest, BasicCoordination) {
    ASSERT_EQ(verifier_->startVerification("BasicCoordination"), StatusCode::OK);

    // Test normal flight - no conflicts expected
    ControlCommands normal_commands;
    normal_commands.elevator = 0.1;
    normal_commands.aileron = 0.0;
    normal_commands.rudder = 0.0;

    ASSERT_EQ(verifier_->verifyCoordinationCycle(normal_state_, normal_commands),
              StatusCode::OK);

    auto result = verifier_->stopVerification();
    EXPECT_TRUE(result.passed) << "Basic coordination should pass";
    EXPECT_EQ(result.conflicts_detected, 0) << "No conflicts in normal flight";
    EXPECT_EQ(result.timing_violations, 0) << "No timing violations expected";
}

/**
 * @test Test command conflict detection
 */
TEST_F(SPSFEPCoordinationVerificationTest, CommandConflictDetection) {
    ASSERT_EQ(verifier_->startVerification("CommandConflicts"), StatusCode::OK);

    // Create a situation where both systems would issue conflicting commands
    // A lower SPS stall reference at the FEP operating AoA ceiling plus overspeed
    AircraftState conflict_state = normal_state_;
    conflict_state.angle_of_attack = 9.0;
    conflict_state.airspeed = 350.0;         // Overspeed (FEP wants nose up)

    auto standard_sps = dynamic_cast<StandardSPS*>(sps_.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(conflict_state.angle_of_attack);
    standard_sps->setProtectionMargin(4.0);

    ControlCommands input_commands;
    input_commands.elevator = -0.5;  // Pilot pulling up

    auto& probes = conflict_state.sensor_status;
    probes.aoa_primary_sensor_id = "LEFT";
    probes.aoa_secondary_sensor_id = "RIGHT";
    probes.aoa_primary_reading_available = probes.aoa_secondary_reading_available = true;
    probes.aoa_primary_deg = probes.aoa_secondary_deg = conflict_state.angle_of_attack;
    for (int i = 0; i < 2; ++i) {
        conflict_state.timestamp = std::chrono::steady_clock::now();
        probes.aoa_primary_timestamp = probes.aoa_secondary_timestamp = conflict_state.timestamp;
        ASSERT_EQ(sps_->update(conflict_state), StatusCode::OK);
        if (i == 0) {
            EXPECT_FALSE(sps_->getStickPusherStatus().active);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
    ASSERT_TRUE(sps_->getStickPusherStatus().active);
    ASSERT_EQ(fep_->update(conflict_state), StatusCode::OK);

    // Get individual protection commands
    ControlCommands sps_only = sps_->protectCommands(input_commands);
    ControlCommands fep_only = fep_->protectCommands(input_commands);

    // Check for conflicts
    auto conflict = verifier_->checkCommandConflicts(sps_only, fep_only);
    EXPECT_TRUE(conflict.has_value()) << "Should detect command conflict";

    if (conflict.has_value()) {
        EXPECT_TRUE(conflict->conflicting_elevator)
            << "Should detect elevator conflict";
    }

    // Verify coordination cycle
    ASSERT_EQ(verifier_->verifyCoordinationCycle(conflict_state, input_commands),
              StatusCode::OK);

    auto result = verifier_->stopVerification();
    EXPECT_GT(result.conflicts_detected, 0) << "Should detect conflicts";
    EXPECT_EQ(result.conflicts_resolved, result.conflicts_detected)
        << "All conflicts should be resolved";
}

/**
 * @test Test priority resolution
 */
TEST_F(SPSFEPCoordinationVerificationTest, PriorityResolution) {
    ASSERT_EQ(verifier_->startVerification("PriorityResolution"), StatusCode::OK);

    // Test stall protection priority (should be highest)
    ProtectionStatus sps_status;
    sps_status.system = ProtectionSystem::STALL_PROTECTION;
    sps_status.priority = ProtectionPriority::EMERGENCY;
    sps_status.active = true;
    sps_status.activation_time = std::chrono::steady_clock::now();

    ProtectionStatus fep_status;
    fep_status.system = ProtectionSystem::OVERSPEED_PROTECTION;
    fep_status.priority = ProtectionPriority::HIGH;
    fep_status.active = true;
    fep_status.activation_time = std::chrono::steady_clock::now();

    EXPECT_TRUE(verifier_->verifyPriorityResolution(sps_status, fep_status))
        << "Stall protection should have priority over overspeed";

    // Test equal priority with activation time
    fep_status.priority = ProtectionPriority::EMERGENCY;
    fep_status.activation_time = sps_status.activation_time + std::chrono::milliseconds(100);

    EXPECT_TRUE(verifier_->verifyPriorityResolution(sps_status, fep_status))
        << "Earlier activation should have priority with equal priority levels";
}

/**
 * @test Test timing requirements
 */
TEST_F(SPSFEPCoordinationVerificationTest, TimingRequirements) {
    ASSERT_EQ(verifier_->startVerification("TimingRequirements"), StatusCode::OK);

    // Test rapid state changes to stress timing
    std::vector<AircraftState> rapid_states = {
        normal_state_,
        stall_state_,
        normal_state_,
        overspeed_state_,
        normal_state_,
        high_bank_state_
    };

    ControlCommands test_commands;
    test_commands.elevator = 0.3;

    for (const auto& state : rapid_states) {
        auto start = std::chrono::high_resolution_clock::now();

        ASSERT_EQ(verifier_->verifyCoordinationCycle(state, test_commands),
                  StatusCode::OK);

        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            end - start).count();

        // Total coordination should be fast
        EXPECT_LT(duration, 100) << "Coordination taking too long";
    }

    auto result = verifier_->stopVerification();
    EXPECT_EQ(result.timing_violations, 0) << "Should have no timing violations";
    EXPECT_LT(result.max_coordination_latency.count(), 50)
        << "Max latency should be under 50ms";
}

/**
 * @test Test callback mechanism
 */
TEST_F(SPSFEPCoordinationVerificationTest, CallbackMechanism) {
    ASSERT_EQ(verifier_->startVerification("CallbackMechanism"), StatusCode::OK);

    // Trigger protection activation
    ASSERT_EQ(verifier_->verifyCoordinationCycle(stall_state_, ControlCommands()),
              StatusCode::OK);

    // Give time for callbacks
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Verify callbacks were invoked
    EXPECT_TRUE(verifier_->verifyCallbackMechanism())
        << "Callback mechanism should work";

    auto result = verifier_->stopVerification();
    EXPECT_TRUE(result.passed) << "Callback test should pass";
}

/**
 * @test Test no conflicting commands requirement
 */
TEST_F(SPSFEPCoordinationVerificationTest, NoConflictingCommands) {
    ASSERT_EQ(verifier_->startVerification("NoConflictingCommands"), StatusCode::OK);

    // Test various scenarios
    std::vector<std::pair<AircraftState, std::string>> scenarios = {
        {normal_state_, "Normal flight"},
        {stall_state_, "Approaching stall"},
        {overspeed_state_, "Overspeed"},
        {high_bank_state_, "High bank angle"}
    };

    ControlCommands test_commands;
    test_commands.elevator = 0.4;
    test_commands.aileron = 0.2;

    for (const auto& [state, description] : scenarios) {
        ASSERT_EQ(verifier_->verifyCoordinationCycle(state, test_commands),
                  StatusCode::OK)
            << "Failed on scenario: " << description;
    }

    // Check that no critical conflicts occurred
    EXPECT_TRUE(verifier_->verifyNoConflictingCommands())
        << "Should have no unresolved conflicts";

    auto result = verifier_->stopVerification();
    if (result.conflicts_detected > 0) {
        EXPECT_EQ(result.conflicts_resolved, result.conflicts_detected)
            << "All conflicts should be resolved";
    }
}

/**
 * @test Test integration requirements compliance
 */
TEST_F(SPSFEPCoordinationVerificationTest, IntegrationRequirements) {
    ASSERT_EQ(verifier_->startVerification("IntegrationRequirements"), StatusCode::OK);

    // Run comprehensive scenario
    std::vector<AircraftState> test_sequence = {
        normal_state_,
        stall_state_,
        combined_threat_state_,
        overspeed_state_,
        normal_state_
    };

    for (const auto& state : test_sequence) {
        ControlCommands commands;
        commands.elevator = 0.5 * (state.angle_of_attack - 10.0) / 5.0;  // Variable input

        ASSERT_EQ(verifier_->verifyCoordinationCycle(state, commands),
                  StatusCode::OK);
    }

    // Verify all integration requirements
    EXPECT_TRUE(verifier_->verifyIntegrationRequirements())
        << "Should meet all DO-178C integration requirements";

    auto result = verifier_->stopVerification();
    EXPECT_TRUE(result.passed) << "Integration test should pass";
}

/**
 * @test Test combined threat coordination
 */
TEST_F(SPSFEPCoordinationVerificationTest, CombinedThreatCoordination) {
    ASSERT_EQ(verifier_->startVerification("CombinedThreats"), StatusCode::OK);

    // Update both systems with combined threat
    ASSERT_EQ(sps_->update(combined_threat_state_), StatusCode::OK);
    ASSERT_EQ(fep_->update(combined_threat_state_), StatusCode::OK);

    // Both should be active
    EXPECT_NE(sps_->getState(), StallProtectionState::NORMAL)
        << "SPS should be active with high AoA";
    EXPECT_TRUE(fep_->isProtectionActive())
        << "FEP should be active with multiple threats";

    ControlCommands dangerous_commands;
    dangerous_commands.elevator = -0.7;  // Strong nose up input
    dangerous_commands.aileron = 0.4;    // Additional bank

    ASSERT_EQ(verifier_->verifyCoordinationCycle(combined_threat_state_,
                                                dangerous_commands),
              StatusCode::OK);

    // Get final protected commands
    ControlCommands fep_protected = fep_->protectCommands(dangerous_commands);
    ControlCommands final_protected = sps_->protectCommands(fep_protected);

    // Verify protection was applied
    EXPECT_GT(final_protected.elevator, dangerous_commands.elevator)
        << "Elevator should be limited";
    EXPECT_LT(std::abs(final_protected.aileron), std::abs(dangerous_commands.aileron))
        << "Aileron should be limited";

    auto result = verifier_->stopVerification();
    EXPECT_TRUE(result.passed) << "Combined threat handling should pass";
}

/**
 * @test Test report generation
 */
TEST_F(SPSFEPCoordinationVerificationTest, ReportGeneration) {
    ASSERT_EQ(verifier_->startVerification("ReportGeneration"), StatusCode::OK);

    // Run some test cycles
    for (int i = 0; i < 5; ++i) {
        ASSERT_EQ(verifier_->verifyCoordinationCycle(normal_state_, ControlCommands()),
                  StatusCode::OK);
    }

    // Generate report
    std::string report_path = "/tmp/sps_fep_coordination_report.txt";
    ASSERT_EQ(verifier_->generateVerificationReport(report_path), StatusCode::OK);

    // Verify report exists
    std::ifstream report_file(report_path);
    EXPECT_TRUE(report_file.good()) << "Report file should be created";

    // Read first line to verify content
    std::string first_line;
    std::getline(report_file, first_line);
    EXPECT_EQ(first_line, "SPS-FEP Coordination Verification Report")
        << "Report should have correct header";

    report_file.close();
}

/**
 * @test Test coordination event tracking
 */
TEST_F(SPSFEPCoordinationVerificationTest, EventTracking) {
    ASSERT_EQ(verifier_->startVerification("EventTracking"), StatusCode::OK);

    // Generate various events
    ASSERT_EQ(verifier_->verifyCoordinationCycle(normal_state_, ControlCommands()),
              StatusCode::OK);

    ASSERT_EQ(verifier_->verifyCoordinationCycle(stall_state_, ControlCommands()),
              StatusCode::OK);

    ASSERT_EQ(verifier_->verifyCoordinationCycle(overspeed_state_, ControlCommands()),
              StatusCode::OK);

    // Get recorded events
    auto events = verifier_->getCoordinationEvents();
    EXPECT_GT(events.size(), 0) << "Should have recorded events";

    // Check for protection activation events
    bool found_activation = false;
    for (const auto& event : events) {
        if (event.type == CoordinationEventType::PROTECTION_ACTIVATED) {
            found_activation = true;
            break;
        }
    }
    EXPECT_TRUE(found_activation) << "Should have protection activation events";
}

/**
 * @test Test coordination suite runner
 */
TEST_F(SPSFEPCoordinationVerificationTest, CoordinationSuiteRunner) {
    // Test the comprehensive suite runner
    std::string output_dir = "/tmp";
    bool suite_passed = runCoordinationVerificationSuite(
        sps_.get(), fep_.get(), output_dir);

    EXPECT_TRUE(suite_passed) << "Coordination suite should pass";

    // Check that report was generated
    std::ifstream report(output_dir + "/coordination_verification_report.txt");
    EXPECT_TRUE(report.good()) << "Suite should generate report";
}

/**
 * @test Stress test with rapid state changes
 */
TEST_F(SPSFEPCoordinationVerificationTest, RapidStateChangeStress) {
    ASSERT_EQ(verifier_->startVerification("RapidStateStress"), StatusCode::OK);

    // Rapid oscillation between states
    const int iterations = 50;
    const auto cycle_time = std::chrono::milliseconds(20);

    auto start_time = std::chrono::high_resolution_clock::now();

    for (int i = 0; i < iterations; ++i) {
        AircraftState state = (i % 2 == 0) ? stall_state_ : normal_state_;

        ASSERT_EQ(verifier_->verifyCoordinationCycle(state, ControlCommands()),
                  StatusCode::OK);

        // Small delay to simulate real-time operation
        std::this_thread::sleep_for(cycle_time);
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    auto result = verifier_->stopVerification();

    // Performance checks
    EXPECT_TRUE(result.passed) << "Stress test should pass";
    EXPECT_EQ(result.timing_violations, 0) << "No timing violations under stress";

    double avg_cycle_time = double(total_time) / iterations;
    EXPECT_LT(avg_cycle_time, 50.0) << "Average cycle time should be reasonable";

    std::cout << "Stress test completed: " << iterations << " cycles in "
              << total_time << "ms (avg: " << avg_cycle_time << "ms/cycle)"
              << std::endl;
}

} // namespace test
} // namespace ap
