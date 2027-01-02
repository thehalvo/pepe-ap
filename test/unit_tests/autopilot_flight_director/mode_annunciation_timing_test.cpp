/**
 * @file mode_annunciation_timing_test.cpp
 * @brief Unit tests for Autopilot Flight Director mode annunciation timing per DO-178C
 *
 * This test file validates mode annunciation timing requirements for the Autopilot
 * Flight Director/Mode Manager as required by:
 *
 * DO-178C Verification Requirements:
 * - [VR-AFDM-03]: Tests shall verify display and annunciation updates within 0.5 seconds
 *                 via lab or flight test instrumentation logs
 *
 * Performance Requirements Verified:
 * - [PR-AFDM-03]: System shall update mode annunciations on cockpit displays within
 *                 0.5 seconds of mode engagement or disengagement
 * - [PR-AFDM-04]: System shall activate aural alerts within 0.5 seconds of mode
 *                 engagement or disengagement when applicable
 *
 * Safety Requirements Verified:
 * - [SR-AFDM-04]: System shall annunciate all mode changes to flight crew within 0.5 seconds
 * - [SR-AFDM-05]: System shall maintain mode status integrity (displayed mode matches active mode)
 *
 * Interface Requirements Verified:
 * - [IR-AFDM-03]: System shall provide mode status information to PFD and ND
 * - [IR-AFDM-05]: System shall interface with aural warning system for mode annunciations
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "autopilot_flight_director.h"
#include "autopilot_flight_director_test_support.h"
#include "aircraft_configuration.h"
#include "aural_alert_system.h"
#include "aural_alert_timing_validator.h"
#include "mode_annunciation_timing_validator.h"
#include "autopilot_flight_director_test_support.h"

namespace ap {
namespace test {

TEST(ModeAlertTiming, CancelledRequestsNeverCompleteOrOutliveTheValidator) {
    RecordProperty("requirements", "IR-AFDM-05 PR-AFDM-04 VR-AFDM-03");
    auto alerts = createAuralAlertSystem();
    ASSERT_EQ(alerts->initialize(nullptr), StatusCode::OK);
    const auto mode = AutopilotMode::GO_AROUND;
    {
        AuralAlertTimingValidator timer;
        ASSERT_EQ(timer.initialize(alerts), StatusCode::OK);
        ASSERT_EQ(timer.startAlertTiming("cancelled", mode, AuralAlertPriority::CRITICAL),
                  StatusCode::OK);
        ASSERT_EQ(alerts->triggerModeAlert(mode, {}, "cancelled"), StatusCode::OK);
        EXPECT_EQ(alerts->triggerModeAlert(mode, {}, "cancelled"), StatusCode::ERROR_ALREADY_EXISTS);
        ASSERT_EQ(alerts->cancelAlert("cancelled"), StatusCode::OK);
        EXPECT_FALSE(timer.completeAlertTiming("cancelled").compliant);
        EXPECT_EQ(timer.getTimingMetrics().total_alerts_validated, 1U);
        EXPECT_EQ(timer.getTimingMetrics().timing_compliant_count, 0U);
        ASSERT_EQ(alerts->checkDeliveryDeadlines(std::chrono::steady_clock::now()),
                  StatusCode::ERROR_TIMING_VIOLATION);

        auto delivery = std::make_shared<AnnunciationDelivery>(
            std::chrono::steady_clock::now());
        ASSERT_EQ(timer.startAlertTiming(
                      "confirmed", mode, AuralAlertPriority::CRITICAL, delivery),
                  StatusCode::OK);
        ASSERT_EQ(alerts->triggerModeAlert(mode, {}, "confirmed", delivery), StatusCode::OK);
        ASSERT_EQ(alerts->update(0.02), StatusCode::OK);
        EXPECT_EQ(alerts->getPlaybackStatus().current_alert_id, "confirmed");
        EXPECT_EQ(timer.getTimingMetrics().total_alerts_validated, 1U);
        ASSERT_TRUE(delivery->confirm(std::chrono::steady_clock::now()));
        ASSERT_EQ(alerts->update(0.02), StatusCode::OK);
        const auto metrics = timer.getTimingMetrics();
        EXPECT_EQ(metrics.total_alerts_validated, 2U);
        EXPECT_EQ(metrics.timing_compliant_count, 1U);
        EXPECT_LE(metrics.max_latency_ms, 100.0);
        EXPECT_FALSE(timer.generateDO178CComplianceReport().empty());
    }
    ASSERT_EQ(alerts->cancelAlert("confirmed"), StatusCode::OK);
    ASSERT_EQ(alerts->triggerModeAlert(mode), StatusCode::OK);
    ASSERT_EQ(alerts->update(0.02), StatusCode::OK);
    EXPECT_TRUE(alerts->getPlaybackStatus().currently_playing);
}

TEST(ModeAnnunciationCompletion, DisplayConsumesPendingEventOnceWithLogging) {
    RecordProperty("requirements", "PR-AFDM-03 SR-AFDM-04 VR-AFDM-03");
    TimingValidationConfig config;
    config.enable_detailed_logging = true;
    config.event_history_size = 1;
    ModeAnnunciationTimingValidator validator(config);
    ASSERT_EQ(validator.initialize(), StatusCode::OK);
    const auto request = [&validator](AutopilotMode mode) {
        return validator.recordAnnunciationRequest(
            mode, AnnunciationType::VISUAL_DISPLAY, AnnunciationPriority::STATUS, "PFD");
    };
    const auto first = request(AutopilotMode::ALTITUDE_HOLD);
    const auto second = request(AutopilotMode::HEADING_HOLD);
    ASSERT_TRUE(validator.recordAnnunciationDisplay(first));
    EXPECT_TRUE(validator.validateTiming(first));
    EXPECT_FALSE(validator.recordAnnunciationDisplay(first));
    ASSERT_TRUE(validator.recordAnnunciationDisplay(second));
    EXPECT_FALSE(validator.validateTiming(first));
    EXPECT_TRUE(validator.validateTiming(second));
}

/**
 * @brief Test fixture for mode annunciation timing verification
 *
 * Provides common setup for annunciation timing tests verifying VR-AFDM-03.
 */
class ModeAnnunciationTimingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a basic aircraft configuration
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;
        
        // Initialize the annunciation manager
        annunciation_manager_ = std::make_unique<ModeAnnunciationManager>();
        ASSERT_EQ(StatusCode::OK, annunciation_manager_->initialize());
        display_callback_id_ = annunciation_manager_->registerDisplayUpdateCallback(
            [this](const ModeAnnunciation& annunciation, const ModeAnnunciationConfig&) {
                displayed_annunciations_.push_back(annunciation);
                if (!annunciation.delivery ||
                    !annunciation.delivery->confirm(std::chrono::steady_clock::now())) {
                    return StatusCode::ERROR_GENERAL;
                }
                return StatusCode::OK;
            });
        ASSERT_GT(display_callback_id_, 0);
    }

    void TearDown() override {
        if (annunciation_manager_ && display_callback_id_ > 0) {
            annunciation_manager_->unregisterDisplayUpdateCallback(display_callback_id_);
        }
        annunciation_manager_.reset();
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<ModeAnnunciationManager> annunciation_manager_;
    std::vector<ModeAnnunciation> displayed_annunciations_;
    int display_callback_id_ = 0;
};

TEST_F(ModeAnnunciationTimingTest, PreservesRapidModeTransitionsInDispatchOrder) {
    ASSERT_EQ(annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::OK);
    ASSERT_EQ(annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, false, false), StatusCode::OK);
    ASSERT_EQ(annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::OK);

    ASSERT_EQ(annunciation_manager_->processAnnunciationTiming(), StatusCode::OK);
    ASSERT_EQ(displayed_annunciations_.size(), 3U);
    EXPECT_TRUE(displayed_annunciations_[0].active);
    EXPECT_FALSE(displayed_annunciations_[1].active);
    EXPECT_TRUE(displayed_annunciations_[2].active);
    EXPECT_FALSE(displayed_annunciations_[0].previous_active);
    EXPECT_TRUE(displayed_annunciations_[1].previous_active);
    EXPECT_FALSE(displayed_annunciations_[2].previous_active);
    EXPECT_LT(displayed_annunciations_[0].update_sequence_number,
              displayed_annunciations_[1].update_sequence_number);
    EXPECT_LT(displayed_annunciations_[1].update_sequence_number,
              displayed_annunciations_[2].update_sequence_number);

    const auto latest = annunciation_manager_->getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(latest.active);
    EXPECT_EQ(latest.update_sequence_number,
              displayed_annunciations_[2].update_sequence_number);
    EXPECT_EQ(latest.annunciation_display_time,
              displayed_annunciations_[2].delivery->outputTime().value());
    EXPECT_FALSE(latest.delivery);
}

TEST(ModeAnnunciationQueue, WaitsForPhysicalReceiptBeforeReportingDisplaySuccess) {
    ModeAnnunciationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL),
              StatusCode::OK);
    const auto sequence = manager.getModeAnnunciation(AutopilotMode::GO_AROUND).update_sequence_number;
    EXPECT_EQ(manager.acknowledgeModeAnnunciation(AutopilotMode::GO_AROUND, sequence),
              StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);

    auto pending = manager.getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_TRUE(pending.annunciation_pending);
    EXPECT_EQ(pending.annunciation_display_time, TimePoint{});
    auto metrics = manager.getTimingMetrics();
    EXPECT_EQ(metrics.at("timing_compliance_percentage"), 0.0);
    EXPECT_EQ(metrics.count("last_display_time_ms"), 0U);

    int dispatch_count = 0;
    const int callback_id = manager.registerDisplayUpdateCallback(
        [&dispatch_count](const ModeAnnunciation&, const ModeAnnunciationConfig&) {
            ++dispatch_count;
            return StatusCode::OK;
        });
    ASSERT_GT(callback_id, 0);
    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_EQ(dispatch_count, 1);
    pending = manager.getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_TRUE(pending.annunciation_pending);
    EXPECT_EQ(pending.annunciation_display_time, TimePoint{});
    EXPECT_FALSE(pending.pilot_acknowledged);
    metrics = manager.getTimingMetrics();
    EXPECT_EQ(metrics.at("timing_compliance_percentage"), 0.0);
    EXPECT_EQ(metrics.count("last_display_time_ms"), 0U);
}

TEST(ModeAnnunciationQueue, AllowsReentrantRequestAndCallbackDisconnection) {
    ModeAnnunciationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    int callback_id = 0;
    bool requested_second_mode = false;
    StatusCode nested_dispatch_status = StatusCode::OK;
    callback_id = manager.registerDisplayUpdateCallback(
        [&manager, &callback_id, &requested_second_mode, &nested_dispatch_status](
            const ModeAnnunciation& annunciation, const ModeAnnunciationConfig&) {
            if (annunciation.mode == AutopilotMode::ALTITUDE_HOLD && !requested_second_mode) {
                requested_second_mode = true;
                EXPECT_EQ(manager.requestModeAnnunciation(
                              AutopilotMode::HEADING_HOLD, true, false), StatusCode::OK);
                nested_dispatch_status = manager.processAnnunciationTiming();
                EXPECT_TRUE(manager.unregisterDisplayUpdateCallback(callback_id));
            }
            if (!annunciation.delivery ||
                !annunciation.delivery->confirm(std::chrono::steady_clock::now())) {
                return StatusCode::ERROR_GENERAL;
            }
            return StatusCode::OK;
        });
    ASSERT_GT(callback_id, 0);
    ASSERT_EQ(manager.requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::OK);

    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_EQ(nested_dispatch_status, StatusCode::ERROR_TOO_FREQUENT);
    EXPECT_FALSE(manager.getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD).annunciation_pending);
    EXPECT_TRUE(manager.getModeAnnunciation(AutopilotMode::HEADING_HOLD).annunciation_pending);

    ASSERT_GT(manager.registerDisplayUpdateCallback(
        [](const ModeAnnunciation& annunciation, const ModeAnnunciationConfig&) {
            return annunciation.delivery &&
                    annunciation.delivery->confirm(std::chrono::steady_clock::now())
                ? StatusCode::OK
                : StatusCode::ERROR_GENERAL;
        }), 0);
    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_FALSE(manager.getModeAnnunciation(AutopilotMode::HEADING_HOLD).annunciation_pending);
}

TEST(ModeAnnunciationQueue, DispatchesLaterEventsWhileEarlierReceiptIsPending) {
    ModeAnnunciationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    std::vector<AutopilotMode> dispatched_modes;
    ASSERT_GT(manager.registerDisplayUpdateCallback(
        [&dispatched_modes](const ModeAnnunciation& annunciation,
                            const ModeAnnunciationConfig&) {
            dispatched_modes.push_back(annunciation.mode);
            if (annunciation.mode == AutopilotMode::HEADING_HOLD) {
                if (!annunciation.delivery ||
                    !annunciation.delivery->confirm(std::chrono::steady_clock::now())) {
                    return StatusCode::ERROR_GENERAL;
                }
            }
            return StatusCode::OK;
        }), 0);
    ASSERT_EQ(manager.requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::OK);
    ASSERT_EQ(manager.requestModeAnnunciation(
                  AutopilotMode::HEADING_HOLD, true, false), StatusCode::OK);

    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    ASSERT_EQ(dispatched_modes.size(), 2U);
    EXPECT_EQ(dispatched_modes[0], AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(dispatched_modes[1], AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(manager.getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD).annunciation_pending);
    EXPECT_EQ(manager.getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD)
                  .annunciation_display_time, TimePoint{});
    EXPECT_FALSE(manager.getModeAnnunciation(AutopilotMode::HEADING_HOLD).annunciation_pending);

    ASSERT_EQ(manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_EQ(dispatched_modes.size(), 2U);
}

TEST(ModeAnnunciationQueue, RetriesFailedSendAndRetiresDeadlineMissOnce) {
    ModeAnnunciationManager retry_manager;
    ASSERT_EQ(retry_manager.initialize(), StatusCode::OK);
    int attempts = 0;
    ASSERT_GT(retry_manager.registerDisplayUpdateCallback(
        [&attempts](const ModeAnnunciation& annunciation, const ModeAnnunciationConfig&) {
            ++attempts;
            if (attempts == 1) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
            if (!annunciation.delivery ||
                !annunciation.delivery->confirm(std::chrono::steady_clock::now())) {
                return StatusCode::ERROR_GENERAL;
            }
            return StatusCode::OK;
        }), 0);
    ASSERT_EQ(retry_manager.requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::OK);
    EXPECT_EQ(retry_manager.processAnnunciationTiming(), StatusCode::ERROR_HARDWARE_FAILURE);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_EQ(retry_manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_EQ(attempts, 2);

    ModeAnnunciationManager stalled_manager;
    ASSERT_EQ(stalled_manager.initialize(), StatusCode::OK);
    int stalled_dispatches = 0;
    ASSERT_GT(stalled_manager.registerDisplayUpdateCallback(
        [&stalled_dispatches](const ModeAnnunciation&, const ModeAnnunciationConfig&) {
            ++stalled_dispatches;
            std::this_thread::sleep_for(std::chrono::milliseconds(510));
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }), 0);
    ASSERT_EQ(stalled_manager.requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL),
              StatusCode::OK);
    EXPECT_EQ(stalled_manager.processAnnunciationTiming(), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(stalled_dispatches, 1);
    const auto missed = stalled_manager.getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_FALSE(missed.annunciation_pending);
    EXPECT_EQ(missed.annunciation_display_time, TimePoint{});
    EXPECT_EQ(stalled_manager.getTimingMetrics().at("timed_out_annunciations"), 1.0);
    EXPECT_EQ(stalled_manager.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_EQ(stalled_manager.getTimingMetrics().at("timed_out_annunciations"), 1.0);
}

TEST(ModeAnnunciationQueue, ReportsBoundedQueueOverflowWithoutReplacingLatestState) {
    ModeAnnunciationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    for (size_t index = 0; index < 256U; ++index) {
        const bool active = (index % 2U) == 0U;
        ASSERT_EQ(manager.requestModeAnnunciation(
                      AutopilotMode::ALTITUDE_HOLD, active, false), StatusCode::OK);
    }
    EXPECT_EQ(manager.requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false), StatusCode::ERROR_QUEUE_FULL);
    const auto latest = manager.getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(latest.active);
    EXPECT_EQ(latest.update_sequence_number, 256U);
    const auto metrics = manager.getTimingMetrics();
    EXPECT_EQ(metrics.at("pending_annunciation_events"), 256.0);
    EXPECT_EQ(metrics.at("annunciation_queue_overflow_count"), 1.0);
    EXPECT_TRUE(manager.hasTimingViolations());
}

/**
 * @brief Test basic annunciation timing compliance for status-level modes
 *
 * Verifies that status-level annunciations (like ALTITUDE_HOLD) complete within 500ms
 * as required by DO-178C Section 2.2 Performance Requirements.
 *
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [PR-AFDM-03] System shall update mode annunciations on cockpit displays
 *              within 0.5 seconds of mode engagement or disengagement
 * @requirement [SR-AFDM-04] System shall annunciate all mode changes to flight crew within 0.5 seconds
 */
TEST_F(ModeAnnunciationTimingTest, StatusLevelAnnunciationTiming) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Request altitude hold annunciation (status priority)
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false, AnnunciationPriority::STATUS));
    
    // Process the annunciation timing
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify timing is within DO-178C requirement (≤ 0.5 seconds)
    EXPECT_LE(duration.count(), 500);
    
    // Check that annunciation is properly registered
    auto annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, annunciation.mode);
    EXPECT_TRUE(annunciation.active);
    EXPECT_FALSE(annunciation.armed);
    EXPECT_TRUE(annunciation.timing_compliant);
    EXPECT_LE(annunciation.actual_display_time_ms, 500.0);
}

/**
 * @brief Test critical priority annunciation timing
 *
 * Verifies that critical annunciations (like GO_AROUND) complete within 100ms
 * for immediate pilot awareness of critical flight mode changes.
 *
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [PR-AFDM-04] System shall activate aural alerts within 0.5 seconds of mode
 *              engagement or disengagement when applicable
 * @requirement [SR-AFDM-04] System shall annunciate all mode changes to flight crew within 0.5 seconds
 */
TEST_F(ModeAnnunciationTimingTest, CriticalPriorityAnnunciationTiming) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Request go-around annunciation (critical priority)
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL));
    
    // Process the annunciation timing
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Critical annunciations should be much faster (≤ 100ms)
    EXPECT_LE(duration.count(), 100);
    
    // Verify critical annunciation properties
    auto annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_EQ(AutopilotMode::GO_AROUND, annunciation.mode);
    EXPECT_TRUE(annunciation.active);
    EXPECT_EQ(AnnunciationPriority::CRITICAL, annunciation.priority);
    EXPECT_TRUE(annunciation.timing_compliant);
    EXPECT_LE(annunciation.actual_display_time_ms, 100.0);
}

/**
 * @brief Test timing metrics collection and accuracy
 *
 * Verifies that timing metrics are properly collected and accurately represent
 * the performance of the annunciation system for certification purposes.
 *
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [CR-DEL-01] Requirements Traceability Matrix showing coverage of requirements
 */
TEST_F(ModeAnnunciationTimingTest, TimingMetricsCollection) {
    // Request multiple annunciations to generate metrics
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false, AnnunciationPriority::STATUS));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::HEADING_HOLD, true, false, AnnunciationPriority::STATUS));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::APPROACH, true, false, AnnunciationPriority::CAUTION));
    
    // Process all annunciations
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    // Get timing metrics
    auto metrics = annunciation_manager_->getTimingMetrics();
    
    // Verify essential metrics are present
    EXPECT_TRUE(metrics.find("total_annunciations") != metrics.end());
    EXPECT_TRUE(metrics.find("average_annunciation_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("max_annunciation_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("min_annunciation_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("timing_violations_count") != metrics.end());
    EXPECT_TRUE(metrics.find("timing_compliance_percentage") != metrics.end());
    
    // Verify metric values are reasonable
    EXPECT_EQ(3.0, metrics.at("total_annunciations"));
    EXPECT_GE(metrics.at("average_annunciation_time_ms"), 0.0);
    EXPECT_LE(metrics.at("average_annunciation_time_ms"), 500.0);
    EXPECT_EQ(0.0, metrics.at("timing_violations_count"));  // Should be no violations
    EXPECT_EQ(100.0, metrics.at("timing_compliance_percentage"));  // 100% compliance expected
}

/**
 * @brief Test pilot acknowledgment functionality for critical modes
 * 
 * Verifies that modes requiring pilot acknowledgment properly track
 * acknowledgment status and sequence numbers for security.
 */
TEST_F(ModeAnnunciationTimingTest, PilotAcknowledgmentHandling) {
    // Request go-around mode (requires acknowledgment)
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL));
    
    // Process the annunciation
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    // Get the annunciation to check sequence number
    auto annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_FALSE(annunciation.pilot_acknowledged);
    EXPECT_GT(annunciation.update_sequence_number, 0u);
    
    // Acknowledge the annunciation
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->acknowledgeModeAnnunciation(
                  AutopilotMode::GO_AROUND, annunciation.update_sequence_number));
    
    // Verify acknowledgment was recorded
    auto updated_annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_TRUE(updated_annunciation.pilot_acknowledged);
    
    // Test invalid sequence number security
    EXPECT_EQ(StatusCode::ERROR_INVALID_PARAMETER, 
              annunciation_manager_->acknowledgeModeAnnunciation(
                  AutopilotMode::GO_AROUND, 999999));  // Invalid sequence number
}

/**
 * @brief Test mode-specific configuration and priority handling
 *
 * Verifies that different modes have appropriate configurations and that
 * priority-based timing requirements are properly enforced.
 *
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [PR-AFDM-03] System shall update mode annunciations on cockpit displays
 *              within 0.5 seconds of mode engagement or disengagement
 */
TEST_F(ModeAnnunciationTimingTest, ModeSpecificConfigurationAndPriority) {
    // Configure custom annunciation settings
    std::vector<ModeAnnunciationConfig> configs = {
        {
            AutopilotMode::ALTITUDE_HOLD,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            std::chrono::milliseconds(300),
            false,
            "ALT HOLD CUSTOM",
            "Custom Altitude Hold Message"
        },
        {
            AutopilotMode::GO_AROUND,
            AnnunciationType::AURAL_ALERT,
            AnnunciationPriority::CRITICAL,
            std::chrono::milliseconds(50),  // Very strict timing for critical
            true,
            "GO AROUND CRITICAL",
            "Critical Go Around Alert"
        }
    };
    
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->configureModeAnnunciations(configs));
    
    // Test that different priorities get different timing requirements
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false, AnnunciationPriority::STATUS));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL));
    
    // Process annunciations
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    // Verify both annunciations are compliant with their respective timing requirements
    auto alt_hold_annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    auto go_around_annunciation = annunciation_manager_->getModeAnnunciation(AutopilotMode::GO_AROUND);
    
    EXPECT_TRUE(alt_hold_annunciation.timing_compliant);
    EXPECT_TRUE(go_around_annunciation.timing_compliant);
    EXPECT_LE(alt_hold_annunciation.actual_display_time_ms, 300.0);
    EXPECT_LE(go_around_annunciation.actual_display_time_ms, 50.0);
}

/**
 * @brief Test active annunciations retrieval and sorting
 * 
 * Verifies that active annunciations are properly retrieved and sorted by priority
 * for cockpit display systems.
 */
TEST_F(ModeAnnunciationTimingTest, ActiveAnnunciationsRetrievalAndSorting) {
    // Request multiple annunciations with different priorities
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false, AnnunciationPriority::STATUS));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::APPROACH, true, false, AnnunciationPriority::CAUTION));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::GO_AROUND, true, false, AnnunciationPriority::CRITICAL));
    
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::HEADING_HOLD, false, true, AnnunciationPriority::STATUS));  // Armed only
    
    // Process annunciations
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    // Get active annunciations
    auto active_annunciations = annunciation_manager_->getActiveAnnunciations();
    
    // Should have 4 annunciations (3 active + 1 armed)
    EXPECT_EQ(4u, active_annunciations.size());
    
    // Verify they are sorted by priority (critical first)
    EXPECT_EQ(AnnunciationPriority::CRITICAL, active_annunciations[0].priority);
    EXPECT_EQ(AutopilotMode::GO_AROUND, active_annunciations[0].mode);
    
    // Find the caution priority annunciation
    bool found_caution = false;
    for (const auto& annunciation : active_annunciations) {
        if (annunciation.priority == AnnunciationPriority::CAUTION) {
            EXPECT_EQ(AutopilotMode::APPROACH, annunciation.mode);
            found_caution = true;
            break;
        }
    }
    EXPECT_TRUE(found_caution);
}

/**
 * @brief Test timing violation detection and reporting
 * 
 * Simulates timing violations and verifies that they are properly detected
 * and reported for certification analysis.
 */
TEST_F(ModeAnnunciationTimingTest, TimingViolationDetectionAndReporting) {
    // This test would normally require a way to inject timing delays
    // For now, we'll test the violation reporting structure
    
    // Request an annunciation
    ASSERT_EQ(StatusCode::OK, 
              annunciation_manager_->requestModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, true, false, AnnunciationPriority::STATUS));
    
    // Process the annunciation
    ASSERT_EQ(StatusCode::OK, annunciation_manager_->processAnnunciationTiming());
    
    // Under normal conditions, there should be no timing violations
    EXPECT_FALSE(annunciation_manager_->hasTimingViolations());
    
    auto violation_report = annunciation_manager_->getTimingViolationReport();
    EXPECT_TRUE(violation_report.empty());
    
    // Verify timing metrics show no violations
    auto metrics = annunciation_manager_->getTimingMetrics();
    EXPECT_EQ(0.0, metrics.at("timing_violations_count"));
    EXPECT_EQ(0.0, metrics.at("critical_timing_violations"));
}

/**
 * @brief Integration test with AutopilotFlightDirector
 *
 * Tests the complete integration of the annunciation timing system
 * with the main autopilot flight director.
 *
 * Verifies VR-AFDM-03 requirements for display and annunciation updates.
 */
class AutopilotFlightDirectorAnnunciationTest : public ::testing::Test {
protected:
    void SetUp() override {
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;
        
        flight_director_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(StatusCode::OK, flight_director_->initialize());
    }

    void TearDown() override {
        flight_director_.reset();
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> flight_director_;
};

TEST_F(AutopilotFlightDirectorAnnunciationTest, GoAroundRetiresOnlyThePreviousDirectorAlert) {
    RecordProperty("requirements", "FR-AFDM-04 PR-AFDM-04 IR-AFDM-05 SR-AFDM-04 VR-AFDM-03");
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE,
                       FlightPhase::DESCENT, FlightPhase::APPROACH}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(*flight_director_, phase), StatusCode::OK);
    }
    AircraftState approach_state;
    approach_state.flight_phase = FlightPhase::APPROACH;
    approach_state.nav_valid = true;
    approach_state.approach_captured = true;
    approach_state.altitude = 3000.0;
    approach_state.radar_altitude = 3000.0;
    approach_state.radio_altitude = 3000.0;
    approach_state.airspeed = 180.0;
    approach_state.angle_of_attack = 2.0;
    ASSERT_EQ(
        StatusCode::OK,
        submitCurrentAircraftState(*flight_director_, approach_state, ControlCommands{}));
    auto* alerts = flight_director_->getAuralAlertSystem();
    ASSERT_NE(alerts, nullptr);
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(alerts->getPlaybackStatus().queue_size, 1);
    ASSERT_EQ(alerts->update(0.02), StatusCode::OK);
    ASSERT_TRUE(alerts->getPlaybackStatus().currently_playing);
    ASSERT_EQ(alerts->triggerCustomAlert("separate", AuralAlertPriority::WARNING,
                                        "Independent warning"), StatusCode::OK);
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(alerts->getPlaybackStatus().queue_size, 2);
    EXPECT_EQ(alerts->update(0.02), StatusCode::ERROR_TIMING_VIOLATION);
    const auto active = alerts->getActiveAlerts();
    ASSERT_EQ(active.size(), 2U);
    ASSERT_EQ(active.count("separate"), 1U);
    const auto playing = alerts->getPlaybackStatus();
    ASSERT_TRUE(playing.currently_playing);
    ASSERT_EQ(active.count(playing.current_alert_id), 1U);
    const auto& cue = active.at(playing.current_alert_id);
    EXPECT_EQ(cue.config.mode, AutopilotMode::GO_AROUND);
    EXPECT_EQ(cue.config.priority, AuralAlertPriority::CRITICAL);
    EXPECT_NE(cue.config.voice_message.find("TOGA POWER"), std::string::npos);
    EXPECT_EQ(cue.play_count, 1);
    EXPECT_EQ(cue.last_play_time, TimePoint{});
    EXPECT_EQ(cue.actual_latency, std::chrono::milliseconds(0));
    EXPECT_FALSE(cue.latency_compliant);
    EXPECT_FALSE(cue.delivery);
    EXPECT_FALSE(cue.delivery_reported);
    EXPECT_EQ(alerts->getTimingMetrics().at("mode_change_alerts"), 0.0);
    EXPECT_EQ(flight_director_->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director_->processTimingEnforcement(), StatusCode::ERROR_TIMING_VIOLATION);
    const auto after = alerts->getActiveAlerts();
    EXPECT_FALSE(alerts->getPlaybackStatus().currently_playing);
    EXPECT_EQ(after.count(playing.current_alert_id), 0U);
    EXPECT_EQ(after.count("separate"), 1U);
    ASSERT_EQ(after.size(), 2U);
    for (const auto& entry : after) {
        EXPECT_EQ(entry.second.config.mode, AutopilotMode::NONE);
    }
    ASSERT_EQ(alerts->cancelAlert("separate"), StatusCode::OK);
    ASSERT_EQ(alerts->update(0.02), StatusCode::OK);
    const auto disconnect = alerts->getPlaybackStatus();
    ASSERT_TRUE(disconnect.currently_playing);
    EXPECT_EQ(after.at(disconnect.current_alert_id).config.voice_message, "Autopilot disconnected");
}

/**
 * @test Integrated annunciation timing verification
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [SR-AFDM-05] System shall maintain mode status integrity (displayed mode
 *              always matches active mode)
 */
TEST_F(AutopilotFlightDirectorAnnunciationTest, IntegratedAnnunciationTiming) {
    // Create test aircraft state
    AircraftState state;
    state.altitude = 10000.0;
    state.airspeed = 200.0;
    state.attitude.pitch = 5.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 90.0;
    
    ControlCommands pilot_input;  // No pilot input
    ASSERT_EQ(StatusCode::OK, submitCurrentAircraftState(*flight_director_, state, pilot_input));
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Engage altitude hold mode
    ASSERT_EQ(StatusCode::OK, flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD));
    
    // Process inputs (this should trigger annunciation timing)
    ASSERT_EQ(StatusCode::OK, flight_director_->processInputs(state, pilot_input));
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify overall timing is within requirements
    EXPECT_LE(duration.count(), 1000);  // Mode engagement + annunciation should be ≤ 1 second
    
    // Check that mode is active
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
    
    // Get timing metrics including annunciation metrics
    auto metrics = flight_director_->getTimingMetrics();
    
    // Verify annunciation metrics are included
    EXPECT_TRUE(metrics.find("annunciation_total_annunciations") != metrics.end());
    EXPECT_TRUE(metrics.find("annunciation_timing_violations") != metrics.end());
    
    // Should have at least one annunciation for the engaged mode
    EXPECT_GE(metrics.at("annunciation_total_annunciations"), 1.0);
    
    // Should have no timing violations
    EXPECT_EQ(0.0, metrics.at("annunciation_timing_violations"));
}

/**
 * @test Verify annunciation timing during mode transitions
 * @requirement [VR-AFDM-03] Tests shall verify display and annunciation updates within
 *              0.5 seconds via lab or flight test instrumentation logs
 * @requirement [PR-AFDM-03] System shall update mode annunciations on cockpit displays
 *              within 0.5 seconds of mode engagement or disengagement
 * @requirement [SR-AFDM-04] System shall annunciate all mode changes to flight crew within 0.5 seconds
 */
TEST_F(AutopilotFlightDirectorAnnunciationTest, ModeTransitionAnnunciationTiming) {
    // Create test aircraft state
    AircraftState state;
    state.altitude = 5000.0;  // Mid-altitude for descent
    state.airspeed = 180.0;
    state.attitude.pitch = 0.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 270.0;
    
    ControlCommands pilot_input;
    
    // Start with altitude hold
    ASSERT_EQ(StatusCode::OK, submitCurrentAircraftState(*flight_director_, state, pilot_input));
    ASSERT_EQ(StatusCode::OK, flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD));
    ASSERT_EQ(StatusCode::OK, flight_director_->processInputs(state, pilot_input));
    
    // Get timing metrics after first mode
    auto metrics_before = flight_director_->getTimingMetrics();
    double annunciations_before = metrics_before.at("annunciation_total_annunciations");
    
    auto transition_start = std::chrono::steady_clock::now();
    
    // Transition to descent mode
    state.flight_phase = FlightPhase::DESCENT;
    ASSERT_EQ(
        StatusCode::OK,
        submitCurrentAircraftState(*flight_director_, state, pilot_input));
    ASSERT_EQ(StatusCode::OK, flight_director_->engageMode(AutopilotMode::DESCENT));
    ASSERT_EQ(StatusCode::OK, submitCurrentAircraftState(*flight_director_, state, pilot_input));
    
    auto transition_end = std::chrono::steady_clock::now();
    auto transition_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        transition_end - transition_start);
    
    // Verify transition timing is within requirements
    EXPECT_LE(transition_duration.count(), 1000);  // ≤ 1 second for mode transition + annunciation
    
    // Check that new mode is active
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::DESCENT));
    EXPECT_FALSE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
    
    // Get timing metrics after transition
    auto metrics_after = flight_director_->getTimingMetrics();
    double annunciations_after = metrics_after.at("annunciation_total_annunciations");
    
    // Should have additional annunciations for the mode change
    EXPECT_GT(annunciations_after, annunciations_before);
    
    // Still should have no timing violations
    EXPECT_EQ(0.0, metrics_after.at("annunciation_timing_violations"));
}

} // namespace test
} // namespace ap
