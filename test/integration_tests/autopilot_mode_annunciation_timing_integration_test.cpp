/**
 * @file autopilot_mode_annunciation_timing_integration_test.cpp
 * @brief Integration tests for mode annunciation timing validation
 *
 * Verifies DO-178C Section 2.2 compliance: "Mode annunciations on cockpit
 * displays and aural alerts must update consistently within 0.5 seconds
 * of mode engagement/disengagement."
 */

#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "mode_annunciation_timing_validator.h"
#include <thread>
#include <chrono>
#include <future>

namespace ap {
namespace test {

class AutopilotModeAnnunciationTimingIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;
        aircraft_config_.min_speed = 50.0;
        aircraft_config_.stall_speed = 45.0;
        aircraft_config_.max_vertical_speed = 6000.0;
        aircraft_config_.max_acceleration = 2.0;

        // Create autopilot flight director
        autopilot_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        StatusCode init_result = autopilot_->initialize();
        ASSERT_EQ(init_result, StatusCode::OK);

        // Get references to managers
        annunciation_manager_ = &autopilot_->getAnnunciationManager();
        timing_validator_ = annunciation_manager_->getTimingValidator();
        ASSERT_NE(timing_validator_, nullptr) << "Timing validator must be initialized";

        // Set up test aircraft state
        test_state_.altitude = 10000.0;
        test_state_.heading = 180.0;
        test_state_.airspeed = 200.0;
        test_state_.vertical_speed = 0.0;
        test_state_.pitch = 0.0;
        test_state_.roll = 0.0;
        test_state_.yaw = 0.0;

        // Reset metrics
        timing_violations_ = 0;
        max_timing_observed_ = 0.0;
    }

    void TearDown() override {
        // Generate final report if requested
        if (generate_final_report_) {
            std::cout << "\n=== FINAL TIMING CERTIFICATION REPORT ===\n";
            std::cout << annunciation_manager_->generateDO178CCertificationReport();
        }
    }

    // Helper to measure mode engagement timing
    std::chrono::milliseconds measureModeEngagementTiming(AutopilotMode mode) {
        auto start_time = std::chrono::steady_clock::now();

        // Request mode engagement
        StatusCode result = autopilot_->requestModeEngagement(mode);
        EXPECT_EQ(result, StatusCode::OK);

        // Process timing enforcement
        autopilot_->processTimingEnforcement();

        // Get annunciation status
        auto annunciations = autopilot_->getModeAnnunciations();

        // Wait for annunciation to be displayed (up to 1 second)
        auto timeout = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < timeout) {
            annunciation_manager_->processAnnunciationTiming();

            // Check if mode is annunciated
            bool found = false;
            for (const auto& ann : annunciations) {
                if (ann.mode == mode && ann.annunciation_display_time != std::chrono::steady_clock::time_point()) {
                    found = true;
                    break;
                }
            }

            if (found) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        auto end_time = std::chrono::steady_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    ModeAnnunciationManager* annunciation_manager_;
    ModeAnnunciationTimingValidator* timing_validator_;
    AircraftState test_state_;
    int timing_violations_;
    double max_timing_observed_;
    bool generate_final_report_ = false;
};

// Test: Basic mode engagement timing compliance
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, BasicModeEngagementTiming) {
    // Test each standard mode
    std::vector<AutopilotMode> modes_to_test = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT
    };

    for (AutopilotMode mode : modes_to_test) {
        // Measure engagement timing
        auto timing = measureModeEngagementTiming(mode);

        // Verify timing is within 500ms requirement
        EXPECT_LE(timing.count(), 500)
            << "Mode " << static_cast<int>(mode)
            << " annunciation took " << timing.count() << "ms (limit: 500ms)";

        // Disengage for next test
        autopilot_->disengageAll();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

// Test: Critical mode timing (GO_AROUND)
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, CriticalModeTiming) {
    // GO_AROUND is critical and should have fastest response
    auto timing = measureModeEngagementTiming(AutopilotMode::GO_AROUND);

    // Should be much faster than 500ms
    EXPECT_LE(timing.count(), 200)
        << "GO_AROUND mode annunciation took " << timing.count() << "ms";

    // Check validator metrics
    auto metrics = timing_validator_->getComprehensiveMetrics();
    EXPECT_GT(metrics.total_events, 0);

    // Find the GO_AROUND event
    bool found_critical = false;
    for (const auto& [priority, avg_time] : metrics.priority_avg_timing_ms) {
        if (priority == AnnunciationPriority::CRITICAL) {
            EXPECT_LE(avg_time, 200.0) << "Critical priority average time too high";
            found_critical = true;
        }
    }
    EXPECT_TRUE(found_critical) << "No critical priority timing found";
}

// Test: Mode transition timing
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, ModeTransitionTiming) {
    // Engage initial mode
    autopilot_->requestModeEngagement(AutopilotMode::ALTITUDE_HOLD);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Transition to another mode
    auto start = std::chrono::steady_clock::now();
    autopilot_->requestModeEngagement(AutopilotMode::HEADING_HOLD);

    // Process updates
    for (int i = 0; i < 50; ++i) {
        autopilot_->processTimingEnforcement();
        annunciation_manager_->processAnnunciationTiming();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    auto elapsed = std::chrono::steady_clock::now() - start;
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();

    EXPECT_LE(elapsed_ms, 500) << "Mode transition annunciation exceeded 500ms";

    // Both modes should be properly annunciated
    auto annunciations = autopilot_->getModeAnnunciations();
    EXPECT_GE(annunciations.size(), 1);
}

// Test: Concurrent mode annunciations
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, ConcurrentModeAnnunciations) {
    // Arm multiple modes
    autopilot_->armMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot_->armMode(AutopilotMode::HEADING_HOLD);
    autopilot_->armMode(AutopilotMode::APPROACH);

    // Engage a mode
    auto start = std::chrono::steady_clock::now();
    autopilot_->requestModeEngagement(AutopilotMode::APPROACH);

    // Process updates
    for (int i = 0; i < 50; ++i) {
        autopilot_->processTimingEnforcement();
        annunciation_manager_->processAnnunciationTiming();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Check timing for all annunciations
    auto metrics = timing_validator_->getComprehensiveMetrics();
    EXPECT_TRUE(metrics.meets_do178c_requirements)
        << "System does not meet DO-178C timing requirements";

    // Verify compliance percentage
    EXPECT_GE(metrics.comprehensive_0_5s_compliance_percentage, 99.9)
        << "Compliance rate below certification threshold";
}

// Test: Stress test with rapid mode changes
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, RapidModeChangeStress) {
    const int num_changes = 20;
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT
    };

    for (int i = 0; i < num_changes; ++i) {
        AutopilotMode mode = modes[i % modes.size()];

        // Engage mode
        autopilot_->requestModeEngagement(mode);

        // Process for a short time
        for (int j = 0; j < 10; ++j) {
            autopilot_->processTimingEnforcement();
            annunciation_manager_->processAnnunciationTiming();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        // Disengage
        autopilot_->disengageAll();
    }

    // Check overall compliance
    auto metrics = timing_validator_->getComprehensiveMetrics();
    EXPECT_GT(metrics.total_events, num_changes);

    // Even under stress, should maintain high compliance
    EXPECT_GE(metrics.comprehensive_0_5s_compliance_percentage, 95.0)
        << "Compliance degraded under rapid mode changes";

    std::cout << "Stress test - Total events: " << metrics.total_events
              << ", Compliance: " << metrics.comprehensive_0_5s_compliance_percentage << "%\n";
}

// Test: Pilot override timing
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, PilotOverrideTiming) {
    // Engage autopilot
    autopilot_->requestModeEngagement(AutopilotMode::ALTITUDE_HOLD);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Simulate pilot override
    auto start = std::chrono::steady_clock::now();
    ControlCommands pilot_input;
    pilot_input.elevator = 0.5;  // Pilot pulling back
    autopilot_->processAdvancedPilotOverride(pilot_input, test_state_);

    // Process annunciations
    for (int i = 0; i < 50; ++i) {
        annunciation_manager_->processAnnunciationTiming();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Check timing of override annunciation
    auto elapsed = std::chrono::steady_clock::now() - start;
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();

    EXPECT_LE(elapsed_ms, 500)
        << "Pilot override annunciation took " << elapsed_ms << "ms";
}

// Test: Different annunciation types timing
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, AnnunciationTypesTiming) {
    // Test will verify timing for different annunciation types
    generate_final_report_ = true;

    // Engage modes that trigger different annunciation types
    std::vector<std::pair<AutopilotMode, std::string>> test_cases = {
        {AutopilotMode::ALTITUDE_HOLD, "Visual Display"},
        {AutopilotMode::APPROACH, "Visual + Caution"},
        {AutopilotMode::GO_AROUND, "Aural Alert"}
    };

    for (const auto& [mode, description] : test_cases) {
        std::cout << "\nTesting " << description << " annunciation...\n";

        auto timing = measureModeEngagementTiming(mode);
        std::cout << "Mode " << static_cast<int>(mode)
                  << " annunciation time: " << timing.count() << "ms\n";

        autopilot_->disengageAll();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Check type-specific metrics
    auto metrics = timing_validator_->getComprehensiveMetrics();
    for (const auto& [type, compliance] : metrics.type_compliance_rates) {
        std::cout << "Type " << static_cast<int>(type)
                  << " compliance: " << compliance << "%\n";
        EXPECT_GE(compliance, 95.0)
            << "Type " << static_cast<int>(type) << " compliance too low";
    }
}

// Test: Certification compliance verification
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, CertificationCompliance) {
    // Run comprehensive test sequence
    std::cout << "\n=== CERTIFICATION COMPLIANCE TEST ===\n";

    // Test all modes multiple times
    std::vector<AutopilotMode> all_modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };

    // Run each mode 5 times
    for (int round = 0; round < 5; ++round) {
        for (AutopilotMode mode : all_modes) {
            autopilot_->requestModeEngagement(mode);

            // Process timing
            for (int i = 0; i < 30; ++i) {
                autopilot_->processTimingEnforcement();
                annunciation_manager_->processAnnunciationTiming();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }

            autopilot_->disengageAll();
        }
    }

    // Generate certification report
    std::string report = annunciation_manager_->generateDO178CCertificationReport();
    std::cout << report;

    // Verify certification requirements
    EXPECT_TRUE(annunciation_manager_->meetsDoTimingRequirements())
        << "System does not meet DO-178C timing requirements";

    // Get detailed metrics
    auto metrics = timing_validator_->getComprehensiveMetrics();

    // Certification criteria
    EXPECT_LE(metrics.max_timing_ms, 500.0)
        << "Maximum timing exceeds 500ms limit";
    EXPECT_GE(metrics.comprehensive_0_5s_compliance_percentage, 99.9)
        << "Compliance percentage below certification threshold";
    EXPECT_LE(metrics.percentile_99_ms, 500.0)
        << "99th percentile exceeds 500ms limit";

    std::cout << "\n=== CERTIFICATION SUMMARY ===\n";
    std::cout << "Total Events: " << metrics.total_events << "\n";
    std::cout << "Compliant Events: " << metrics.compliant_events << "\n";
    std::cout << "Violations: " << metrics.violation_events << "\n";
    std::cout << "Compliance Rate: " << metrics.comprehensive_0_5s_compliance_percentage << "%\n";
    std::cout << "Max Timing: " << metrics.max_timing_ms << "ms\n";
    std::cout << "Certification Status: "
              << (metrics.meets_do178c_requirements ? "PASS" : "FAIL") << "\n";
}

// Test: Long duration stability
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, LongDurationStability) {
    // Test timing stability over extended operation
    const int duration_seconds = 10;
    const int operations_per_second = 2;

    std::cout << "\n=== LONG DURATION STABILITY TEST ===\n";
    std::cout << "Running for " << duration_seconds << " seconds...\n";

    auto test_start = std::chrono::steady_clock::now();
    auto test_end = test_start + std::chrono::seconds(duration_seconds);

    int operation_count = 0;
    while (std::chrono::steady_clock::now() < test_end) {
        // Cycle through modes
        AutopilotMode mode = static_cast<AutopilotMode>(operation_count % 4);

        autopilot_->requestModeEngagement(mode);

        // Process for 400ms
        for (int i = 0; i < 20; ++i) {
            autopilot_->processTimingEnforcement();
            annunciation_manager_->processAnnunciationTiming();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        autopilot_->disengageAll();
        operation_count++;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Analyze stability
    auto metrics = timing_validator_->getComprehensiveMetrics();
    std::string trend_analysis = timing_validator_->performTrendAnalysis();

    std::cout << "Operations completed: " << operation_count << "\n";
    std::cout << trend_analysis;

    // Verify no degradation
    EXPECT_TRUE(metrics.meets_do178c_requirements)
        << "Timing degraded during long duration test";
}

// Test: Export timing data for analysis
TEST_F(AutopilotModeAnnunciationTimingIntegrationTest, ExportTimingDataForAnalysis) {
    // Generate test data
    for (int i = 0; i < 10; ++i) {
        AutopilotMode mode = static_cast<AutopilotMode>(i % 5);
        measureModeEngagementTiming(mode);
        autopilot_->disengageAll();
    }

    // Export timing data
    std::string filename = "/tmp/autopilot_timing_integration_test.csv";
    StatusCode result = timing_validator_->exportTimingData(filename);
    EXPECT_EQ(result, StatusCode::OK);

    std::cout << "\nTiming data exported to: " << filename << "\n";

    // Also export violations if any
    auto violations = timing_validator_->getRecentViolations(0);
    if (!violations.empty()) {
        std::cout << "\n=== TIMING VIOLATIONS ===\n";
        for (const auto& violation : violations) {
            std::cout << "Mode: " << static_cast<int>(violation.mode)
                      << ", Elapsed: " << violation.elapsed_ms << "ms"
                      << ", Reason: " << violation.violation_reason << "\n";
        }
    }
}

} // namespace test
} // namespace ap