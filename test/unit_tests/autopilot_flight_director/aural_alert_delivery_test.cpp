#include <gtest/gtest.h>
#include <chrono>
#include <memory>

#include "annunciation_delivery.h"
#include "aural_alert_system.h"
#include "aural_alert_timing_validator.h"

namespace ap {
namespace test {

TEST(AuralAlertDelivery, LocalCompletionCannotCertifyModeAudio) {
    auto alerts = createAuralAlertSystem();
    ASSERT_EQ(alerts->initialize(nullptr), StatusCode::OK);
    AuralAlertTimingValidator timer;
    ASSERT_EQ(timer.initialize(alerts), StatusCode::OK);
    ASSERT_EQ(timer.startAlertTiming("local", AutopilotMode::HEADING_HOLD,
                                     AuralAlertPriority::STATUS), StatusCode::OK);
    const auto result = timer.completeAlertTiming("local");
    EXPECT_FALSE(result.compliant);
    EXPECT_EQ(result.playback_time, TimePoint{});
    EXPECT_FALSE(timer.isDO178CCompliant());
}

TEST(AuralAlertDelivery, RapidModeChimesAdvanceOnlyAfterIndependentConfirmation) {
    auto alerts = createAuralAlertSystem();
    ASSERT_EQ(alerts->initialize(nullptr), StatusCode::OK);
    const auto now = std::chrono::steady_clock::now();
    auto first = std::make_shared<AnnunciationDelivery>(now);
    auto second = std::make_shared<AnnunciationDelivery>(now);
    ASSERT_EQ(alerts->triggerModeAlert(AutopilotMode::CLIMB, {}, "first", first),
              StatusCode::OK);
    ASSERT_EQ(alerts->triggerModeAlert(AutopilotMode::CLIMB, {}, "second", second),
              StatusCode::OK);
    ASSERT_EQ(alerts->update(0.01), StatusCode::OK);
    ASSERT_EQ(alerts->update(0.01), StatusCode::OK);
    EXPECT_EQ(alerts->getPlaybackStatus().current_alert_id, "first");
    ASSERT_TRUE(first->confirm(std::chrono::steady_clock::now()));
    ASSERT_EQ(alerts->update(0.01), StatusCode::OK);
    EXPECT_EQ(alerts->getPlaybackStatus().current_alert_id, "second");
    EXPECT_FALSE(second->outputTime());
    ASSERT_TRUE(second->confirm(std::chrono::steady_clock::now()));
    EXPECT_EQ(alerts->checkDeliveryDeadlines(now + std::chrono::milliseconds(501)),
              StatusCode::OK);
}

TEST(AuralAlertDelivery, ExpiredQueueRequestReportsTimingFailure) {
    auto alerts = createAuralAlertSystem();
    ASSERT_EQ(alerts->initialize(nullptr), StatusCode::OK);
    AuralAlertTimingValidator timer;
    ASSERT_EQ(timer.initialize(alerts), StatusCode::OK);

    const auto transition_time = std::chrono::steady_clock::now() -
                                 std::chrono::milliseconds(501);
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    ASSERT_EQ(timer.startAlertTiming("expired_queue", AutopilotMode::GO_AROUND,
                                     AuralAlertPriority::CRITICAL, delivery),
              StatusCode::OK);
    ASSERT_EQ(alerts->triggerModeAlert(AutopilotMode::GO_AROUND, {},
                                       "expired_queue", delivery),
              StatusCode::OK);

    EXPECT_EQ(alerts->update(0.01), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_TRUE(alerts->getPlaybackStatus().current_alert_id.empty());
    EXPECT_EQ(alerts->checkDeliveryDeadlines(std::chrono::steady_clock::now()),
              StatusCode::ERROR_TIMING_VIOLATION);

    const auto violations = timer.getTimingViolations();
    ASSERT_EQ(violations.size(), 1U);
    EXPECT_EQ(violations.front().alert_id, "expired_queue");
    EXPECT_FALSE(violations.front().compliant);
    EXPECT_FALSE(violations.front().do178c_compliant);
}

TEST(AuralAlertDelivery, MissingSimulatorFeedbackDoesNotStopCurrentPlayback) {
    auto alerts = createAuralAlertSystem();
    ASSERT_EQ(alerts->initialize(nullptr), StatusCode::OK);
    AuralAlertTimingValidator timer;
    ASSERT_EQ(timer.initialize(alerts), StatusCode::OK);

    const auto transition_time = std::chrono::steady_clock::now();
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    ASSERT_EQ(timer.startAlertTiming("simulated_output", AutopilotMode::ALTITUDE_HOLD,
                                     AuralAlertPriority::STATUS, delivery),
              StatusCode::OK);
    ASSERT_EQ(alerts->triggerModeAlert(AutopilotMode::ALTITUDE_HOLD, {},
                                       "simulated_output", delivery),
              StatusCode::OK);
    ASSERT_EQ(alerts->update(0.01), StatusCode::OK);
    EXPECT_FALSE(delivery->outputTime().has_value());
    EXPECT_EQ(alerts->getPlaybackStatus().current_alert_id, "simulated_output");

    EXPECT_EQ(alerts->checkDeliveryDeadlines(
                  transition_time + std::chrono::milliseconds(501)),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(alerts->getPlaybackStatus().current_alert_id, "simulated_output");
    const auto violations = timer.getTimingViolations();
    ASSERT_EQ(violations.size(), 1U);
    EXPECT_EQ(violations.front().alert_id, "simulated_output");
    EXPECT_EQ(violations.front().playback_time, TimePoint{});
    EXPECT_FALSE(delivery->confirm(transition_time));
    EXPECT_FALSE(delivery->outputTime());
    EXPECT_GE(violations.front().measured_latency, std::chrono::milliseconds(501));
}

} // namespace test
} // namespace ap
