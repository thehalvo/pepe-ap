#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <vector>
#include <algorithm>
#include "aural_alert_system.h"
#include "aural_alert_timing_validator.h"
#include "aural_alert_integration.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director_test_support.h"

namespace ap {
namespace test {

class AuralAlertTimingValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aural alert system
        aural_alert_system_ = createAuralAlertSystem();
        ASSERT_EQ(StatusCode::OK, aural_alert_system_->initialize(nullptr));

        // Create timing validator
        timing_validator_ = createAuralAlertTimingValidator();
        ASSERT_EQ(StatusCode::OK, timing_validator_->initialize(aural_alert_system_));
        timing_validator_->setDetailedLogging(true);
    }

    void TearDown() override {
        timing_validator_.reset();
        aural_alert_system_.reset();
    }

    std::shared_ptr<AuralAlertSystem> aural_alert_system_;
    std::unique_ptr<AuralAlertTimingValidator> timing_validator_;
};

/**
 * @brief Test DO-178C 100ms requirement for critical alerts
 *
 * Verifies that critical priority alerts (e.g., go-around) meet the 100ms
 * latency requirement per DO-178C Section 2.2.
 */
TEST_F(AuralAlertTimingValidationTest, CriticalAlertTimingCompliance) {
    // Start timing for critical alert
    std::string alert_id = "critical_test_001";
    ASSERT_EQ(StatusCode::OK,
              timing_validator_->startAlertTiming(alert_id,
                                                 AutopilotMode::GO_AROUND,
                                                 AuralAlertPriority::CRITICAL));

    // Trigger the alert
    ASSERT_EQ(StatusCode::OK,
              aural_alert_system_->triggerCustomAlert(alert_id,
                                                     AuralAlertPriority::CRITICAL,
                                                     "CRITICAL TEST"));

    // Process alerts (simulates real-time processing)
    std::this_thread::sleep_for(std::chrono::milliseconds(50)); // Simulate processing time
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.05));

    // Get timing result
    auto result = timing_validator_->completeAlertTiming(alert_id);

    // Verify timing compliance
    EXPECT_TRUE(result.compliant);
    EXPECT_TRUE(result.do178c_compliant);
    EXPECT_LE(result.measured_latency.count(), 100); // Must be ≤ 100ms
    EXPECT_EQ(AuralAlertPriority::CRITICAL, result.priority);
    EXPECT_TRUE(result.violation_reason.empty());
}

/**
 * @brief Test DO-178C 500ms comprehensive requirement
 *
 * Verifies that all alert priorities meet the comprehensive 500ms requirement
 * for mode annunciations per DO-178C Section 2.2.
 */
TEST_F(AuralAlertTimingValidationTest, Comprehensive500msRequirement) {
    struct TestCase {
        std::string alert_id;
        AuralAlertPriority priority;
        AutopilotMode mode;
        std::chrono::milliseconds expected_max_latency;
    };

    std::vector<TestCase> test_cases = {
        {"critical_500", AuralAlertPriority::CRITICAL, AutopilotMode::GO_AROUND, std::chrono::milliseconds(100)},
        {"warning_500", AuralAlertPriority::WARNING, AutopilotMode::NONE, std::chrono::milliseconds(200)},
        {"caution_500", AuralAlertPriority::CAUTION, AutopilotMode::APPROACH, std::chrono::milliseconds(300)},
        {"advisory_500", AuralAlertPriority::ADVISORY, AutopilotMode::LNAV, std::chrono::milliseconds(400)},
        {"status_500", AuralAlertPriority::STATUS, AutopilotMode::ALTITUDE_HOLD, std::chrono::milliseconds(500)}
    };

    for (const auto& test_case : test_cases) {
        // Start timing
        ASSERT_EQ(StatusCode::OK,
                  timing_validator_->startAlertTiming(test_case.alert_id,
                                                     test_case.mode,
                                                     test_case.priority));

        // Trigger alert
        ASSERT_EQ(StatusCode::OK,
                  aural_alert_system_->triggerCustomAlert(test_case.alert_id,
                                                         test_case.priority,
                                                         "Test alert"));

        // Simulate processing with appropriate delay
        std::this_thread::sleep_for(std::chrono::milliseconds(
            test_case.expected_max_latency.count() / 2)); // Half of max allowed
        ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.05));

        // Complete timing
        auto result = timing_validator_->completeAlertTiming(test_case.alert_id);

        // All alerts must meet 500ms comprehensive requirement
        EXPECT_TRUE(AuralAlertTimingValidator::validateComprehensive500msRequirement(
            result.measured_latency));
        EXPECT_TRUE(result.do178c_compliant);
        EXPECT_LE(result.measured_latency.count(), 500);
        EXPECT_LE(result.measured_latency.count(), test_case.expected_max_latency.count());
    }

    // Verify overall metrics
    auto metrics = timing_validator_->getTimingMetrics();
    EXPECT_EQ(0u, metrics.comprehensive_500ms_violations);
    EXPECT_EQ(100.0, metrics.do178c_compliance_percentage);
}

/**
 * @brief Test timing violation detection and reporting
 *
 * Verifies that timing violations are properly detected, logged, and reported
 * for certification evidence.
 */
TEST_F(AuralAlertTimingValidationTest, TimingViolationDetection) {
    // Simulate a timing violation by introducing delay
    std::string alert_id = "violation_test_001";

    // Start timing for critical alert
    ASSERT_EQ(StatusCode::OK,
              timing_validator_->startAlertTiming(alert_id,
                                                 AutopilotMode::GO_AROUND,
                                                 AuralAlertPriority::CRITICAL));

    // Introduce excessive delay (>100ms for critical)
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Trigger alert after delay
    ASSERT_EQ(StatusCode::OK,
              aural_alert_system_->triggerCustomAlert(alert_id,
                                                     AuralAlertPriority::CRITICAL,
                                                     "DELAYED ALERT"));

    // Process
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.01));

    // Complete timing
    auto result = timing_validator_->completeAlertTiming(alert_id);

    // Verify violation was detected
    EXPECT_FALSE(result.compliant);
    EXPECT_FALSE(result.do178c_compliant);
    EXPECT_GT(result.measured_latency.count(), 100);
    EXPECT_FALSE(result.violation_reason.empty());

    // Check violation reporting
    auto violations = timing_validator_->getTimingViolations();
    EXPECT_GE(violations.size(), 1u);

    bool found_violation = false;
    for (const auto& violation : violations) {
        if (violation.alert_id == alert_id) {
            found_violation = true;
            EXPECT_EQ(AuralAlertPriority::CRITICAL, violation.priority);
            EXPECT_GT(violation.measured_latency.count(), 100);
            break;
        }
    }
    EXPECT_TRUE(found_violation);

    // Verify metrics reflect violation
    auto metrics = timing_validator_->getTimingMetrics();
    EXPECT_GT(metrics.critical_violations, 0u);
    EXPECT_LT(metrics.do178c_compliance_percentage, 100.0);
}

/**
 * @brief Test aural alert mode integration
 *
 * Verifies that all autopilot modes have proper aural alert integration
 * with appropriate priorities and timing.
 */
TEST_F(AuralAlertTimingValidationTest, AutopilotModeAlertIntegration) {
    // Initialize mode alerts
    ASSERT_EQ(StatusCode::OK, AuralAlertIntegration::initializeModeAlerts(*aural_alert_system_));

    // Test each autopilot mode
    std::vector<AutopilotMode> modes_to_test = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        AutopilotMode::LNAV,
        AutopilotMode::VNAV,
        AutopilotMode::LNAV_VNAV,
        AutopilotMode::VS,
        AutopilotMode::FPA,
        AutopilotMode::FLCH,
        AutopilotMode::IAS_MACH_HOLD
    };

    for (AutopilotMode mode : modes_to_test) {
        // Check if mode has alert configuration
        auto config = aural_alert_system_->getModeAlertConfig(mode);
        EXPECT_TRUE(config.has_value()) << "Mode " << static_cast<int>(mode)
                                       << " missing alert configuration";

        if (config.has_value()) {
            // Trigger mode alert
            ASSERT_EQ(StatusCode::OK, aural_alert_system_->triggerModeAlert(mode));

            // Process
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.05));

            // Verify timing requirements based on priority
            auto expected_max_latency = AuralAlertTimingValidator::getMaxAllowedLatency(
                config->priority);
            EXPECT_LE(config->max_latency.count(), expected_max_latency.count());

            // Verify DO-178C 500ms comprehensive requirement
            EXPECT_LE(config->max_latency.count(), 500);
        }
    }
}

/**
 * @brief Test mode transition alerts
 *
 * Verifies that mode transitions generate appropriate aural alerts with
 * correct timing for critical transitions.
 */
TEST_F(AuralAlertTimingValidationTest, ModeTransitionAlerts) {
    // Test critical transition: APPROACH → GO_AROUND (missed approach)
    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleModeTransition(*aural_alert_system_,
                                                          AutopilotMode::APPROACH,
                                                          AutopilotMode::GO_AROUND));

    // Process alerts
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.08));

    // Verify active alerts
    auto active_alerts = aural_alert_system_->getActiveAlerts();
    bool found_missed_approach = false;
    for (const auto& pair : active_alerts) {
        if (pair.second.alert_id == "missed_approach_transition") {
            found_missed_approach = true;
            EXPECT_EQ(AuralAlertPriority::CRITICAL, pair.second.config.priority);
            EXPECT_TRUE(pair.second.latency_compliant);
            break;
        }
    }
    EXPECT_TRUE(found_missed_approach);

    // Test normal transition: LNAV → APPROACH
    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleModeTransition(*aural_alert_system_,
                                                          AutopilotMode::LNAV,
                                                          AutopilotMode::APPROACH));

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.1));

    // Verify approach capture alert
    active_alerts = aural_alert_system_->getActiveAlerts();
    bool found_approach = false;
    for (const auto& pair : active_alerts) {
        if (pair.second.alert_id == "approach_capture") {
            found_approach = true;
            EXPECT_EQ(AuralAlertPriority::CAUTION, pair.second.config.priority);
            break;
        }
    }
    EXPECT_TRUE(found_approach);
}

/**
 * @brief Test envelope protection alerts
 *
 * Verifies that flight envelope protection alerts meet timing requirements
 * for safety-critical conditions.
 */
TEST_F(AuralAlertTimingValidationTest, EnvelopeProtectionAlerts) {
    // Test overspeed alert (WARNING priority)
    std::string overspeed_id = "fep_overspeed_test";
    timing_validator_->startAlertTiming(overspeed_id,
                                       AutopilotMode::NONE,
                                       AuralAlertPriority::WARNING);

    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleEnvelopeAlert(*aural_alert_system_,
                                                         "overspeed",
                                                         250.0, 240.0));

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.1));

    // Verify timing for safety-critical alert
    auto metrics = timing_validator_->getTimingMetrics();
    EXPECT_LE(metrics.max_latency_ms, 200.0); // WARNING must be ≤200ms

    // Test bank angle alert (CAUTION priority)
    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleEnvelopeAlert(*aural_alert_system_,
                                                         "bank_angle",
                                                         35.0, 33.0));

    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.15));

    // Check metrics update
    metrics = timing_validator_->getTimingMetrics();
    EXPECT_GT(metrics.total_alerts_validated, 0u);
}

/**
 * @brief Test stall protection alerts
 *
 * Verifies that stall protection alerts have the fastest response times
 * due to their critical safety nature.
 */
TEST_F(AuralAlertTimingValidationTest, StallProtectionAlerts) {
    // Test stick pusher alert (most critical)
    std::string pusher_id = "stall_pusher_test";
    timing_validator_->startAlertTiming(pusher_id,
                                       AutopilotMode::NONE,
                                       AuralAlertPriority::CRITICAL);

    auto start_time = std::chrono::steady_clock::now();

    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleStallAlert(*aural_alert_system_,
                                                      2.0,  // Very low AoA margin
                                                      false, // Shaker not active
                                                      true)); // Pusher active

    // Minimal processing delay for critical alert
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.03));

    auto end_time = std::chrono::steady_clock::now();
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    // Critical stall alert must be extremely fast
    EXPECT_LE(total_time.count(), 100); // DO-178C critical requirement

    // Test stick shaker alert (WARNING priority)
    ASSERT_EQ(StatusCode::OK,
              AuralAlertIntegration::handleStallAlert(*aural_alert_system_,
                                                      3.0,  // Low AoA margin
                                                      true, // Shaker active
                                                      false)); // Pusher not active

    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.08));

    // Verify no timing violations
    auto violations = timing_validator_->getTimingViolations();
    EXPECT_EQ(0u, violations.size());
}

/**
 * @brief Test concurrent alert handling
 *
 * Verifies that multiple concurrent alerts maintain timing compliance
 * and priority ordering.
 */
TEST_F(AuralAlertTimingValidationTest, ConcurrentAlertHandling) {
    // Trigger multiple alerts rapidly
    std::vector<std::pair<std::string, AuralAlertPriority>> alerts = {
        {"concurrent_critical", AuralAlertPriority::CRITICAL},
        {"concurrent_warning", AuralAlertPriority::WARNING},
        {"concurrent_caution", AuralAlertPriority::CAUTION},
        {"concurrent_advisory", AuralAlertPriority::ADVISORY},
        {"concurrent_status", AuralAlertPriority::STATUS}
    };

    // Start timing for all alerts
    for (const auto& alert : alerts) {
        timing_validator_->startAlertTiming(alert.first,
                                           AutopilotMode::NONE,
                                           alert.second);
    }

    // Trigger all alerts in rapid succession
    for (const auto& alert : alerts) {
        ASSERT_EQ(StatusCode::OK,
                  aural_alert_system_->triggerCustomAlert(alert.first,
                                                         alert.second,
                                                         "Concurrent test"));
        std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Small delay
    }

    // Process all alerts
    for (int i = 0; i < 10; i++) {
        ASSERT_EQ(StatusCode::OK, aural_alert_system_->update(0.02));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Verify all alerts meet timing requirements
    auto metrics = timing_validator_->getTimingMetrics();
    EXPECT_EQ(100.0, metrics.do178c_compliance_percentage);
    EXPECT_EQ(0u, metrics.critical_violations);
    EXPECT_EQ(0u, metrics.warning_violations);

    // Verify priority ordering in playback
    auto status = aural_alert_system_->getPlaybackStatus();
    if (status.currently_playing && !status.current_alert_id.empty()) {
        // Critical alerts should be processed first
        auto active = aural_alert_system_->getActiveAlerts();
        if (!active.empty()) {
            auto first_alert = active.begin()->second;
            EXPECT_EQ(AuralAlertPriority::CRITICAL, first_alert.config.priority);
        }
    }
}

/**
 * @brief Test DO-178C compliance report generation
 *
 * Verifies that compliance reports contain all required information
 * for certification evidence.
 */
TEST_F(AuralAlertTimingValidationTest, DO178CComplianceReporting) {
    // Generate some test data
    for (int i = 0; i < 10; i++) {
        std::string alert_id = "report_test_" + std::to_string(i);
        AuralAlertPriority priority = static_cast<AuralAlertPriority>(i % 5);

        timing_validator_->startAlertTiming(alert_id, AutopilotMode::NONE, priority);

        aural_alert_system_->triggerCustomAlert(alert_id, priority, "Report test");

        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        aural_alert_system_->update(0.03);

        timing_validator_->completeAlertTiming(alert_id);
    }

    // Generate compliance report
    std::string report = timing_validator_->generateDO178CComplianceReport();

    // Verify report contains required sections
    EXPECT_TRUE(report.find("DO-178C AURAL ALERT TIMING COMPLIANCE REPORT") != std::string::npos);
    EXPECT_TRUE(report.find("Executive Summary") != std::string::npos);
    EXPECT_TRUE(report.find("Total Alerts Validated") != std::string::npos);
    EXPECT_TRUE(report.find("DO-178C Compliance") != std::string::npos);
    EXPECT_TRUE(report.find("Timing Performance") != std::string::npos);
    EXPECT_TRUE(report.find("Compliance by Priority") != std::string::npos);
    EXPECT_TRUE(report.find("DO-178C Requirements Validation") != std::string::npos);
    EXPECT_TRUE(report.find("Section 2.2") != std::string::npos);
    EXPECT_TRUE(report.find("Certification Status") != std::string::npos);

    // Export timing data
    std::string export_file = "/tmp/aural_alert_timing_test.csv";
    ASSERT_EQ(StatusCode::OK, timing_validator_->exportTimingData(export_file));

    // Verify overall compliance
    EXPECT_TRUE(timing_validator_->isDO178CCompliant());

    // Generate aural system compliance report
    std::string aural_report = AuralAlertIntegration::generateComplianceReport(*aural_alert_system_);
    EXPECT_FALSE(aural_report.empty());
}

/**
 * @brief Integration test with full autopilot system
 *
 * Verifies aural alert timing in the context of the complete autopilot
 * flight director system.
 */
class AutopilotAuralAlertIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure aircraft
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;

        // Create autopilot
        autopilot_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(StatusCode::OK, autopilot_->initialize());
    }

    void TearDown() override {
        autopilot_.reset();
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
};

TEST_F(AutopilotAuralAlertIntegrationTest, ModeEngagementAuralAlerts) {
    // Create test aircraft state
    AircraftState state;
    state.altitude = 10000.0;
    state.airspeed = 200.0;
    state.attitude.pitch = 5.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 90.0;
    state.angle_of_attack = 2.0;

    ControlCommands pilot_input;
    ASSERT_EQ(
        StatusCode::OK,
        submitCurrentAircraftState(*autopilot_, state, pilot_input));

    // Test mode engagement with aural alerts
    auto start_time = std::chrono::steady_clock::now();

    // Engage altitude hold
    ASSERT_EQ(StatusCode::OK, autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD));
    ASSERT_EQ(StatusCode::OK, autopilot_->processInputs(state, pilot_input));

    // Process aural alerts
    for (int i = 0; i < 5; i++) {
        ASSERT_EQ(StatusCode::OK, autopilot_->processAuralAlerts(0.02));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    auto end_time = std::chrono::steady_clock::now();
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    // Verify timing compliance for complete operation
    EXPECT_LE(total_time.count(), 1000); // DO-178C: mode + annunciation ≤ 1s

    // Get aural alert metrics
    auto metrics = autopilot_->getAuralAlertMetrics();
    EXPECT_GT(metrics["mode_change_alerts"], 0.0);
    EXPECT_EQ(0.0, metrics["alert_timing_violations"]);

    // Test critical mode (GO-AROUND)
    state.flight_phase = FlightPhase::APPROACH;
    state.altitude = 3000.0;
    state.radar_altitude = 3000.0;
    state.radio_altitude = 3000.0;
    state.airspeed = 180.0;
    ASSERT_EQ(
        StatusCode::OK,
        submitCurrentAircraftState(*autopilot_, state, pilot_input));
    ASSERT_EQ(StatusCode::OK, autopilot_->engageMode(AutopilotMode::GO_AROUND));
    ASSERT_EQ(StatusCode::OK, autopilot_->processInputs(state, pilot_input));

    // Critical alerts must be very fast
    for (int i = 0; i < 3; i++) {
        ASSERT_EQ(StatusCode::OK, autopilot_->processAuralAlerts(0.01));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Validate aural alert timing
    ASSERT_EQ(StatusCode::OK, autopilot_->validateAuralAlertTiming());
}

} // namespace test
} // namespace ap
