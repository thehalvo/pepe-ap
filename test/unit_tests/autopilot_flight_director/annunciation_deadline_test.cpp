#include <gtest/gtest.h>

#include "mode_annunciation_timing_validator.h"

#include <chrono>
#include <cstdint>

namespace ap {
namespace test {

namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

uint64_t recordRequest(
    ModeAnnunciationTimingValidator& validator,
    Clock::time_point transition_time,
    AnnunciationPriority priority = AnnunciationPriority::STATUS) {
    return validator.recordAnnunciationRequest(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        priority,
        "PFD",
        transition_time);
}

}  // namespace

TEST(AnnunciationDeadline, AcceptsExactlyFiveHundredMilliseconds) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto transition_time = Clock::now() - 500ms;
    const auto event_id = recordRequest(validator, transition_time);
    ASSERT_NE(event_id, 0U);

    EXPECT_TRUE(validator.recordAnnunciationDisplay(event_id, transition_time + 500ms));
    EXPECT_TRUE(validator.validateTiming(event_id));

    AnnunciationTimingEvent event;
    ASSERT_TRUE(validator.getTimingEvent(event_id, event));
    EXPECT_EQ(event.elapsed_ms, 500.0);
    EXPECT_TRUE(event.comprehensive_0_5s_compliant);
}

TEST(AnnunciationDeadline, RejectsOneClockTickPastDeadlineRegardlessOfConfiguration) {
    TimingValidationConfig config;
    config.enforce_strict_0_5s_limit = false;
    config.timing_tolerance_ms = 2500.0;
    ModeAnnunciationTimingValidator validator(config);
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto tick = Clock::duration{1};
    const auto now = Clock::now();
    const auto transition_time = now - 500ms - tick;
    const auto event_id = recordRequest(validator, transition_time);
    ASSERT_NE(event_id, 0U);

    EXPECT_FALSE(validator.recordAnnunciationDisplay(
        event_id, transition_time + 500ms + tick));
    EXPECT_FALSE(validator.validateTiming(event_id));

    AnnunciationTimingEvent event;
    ASSERT_TRUE(validator.getTimingEvent(event_id, event));
    EXPECT_EQ(event.display_time, transition_time + 500ms + tick);
    EXPECT_FALSE(event.comprehensive_0_5s_compliant);
}

TEST(AnnunciationDeadline, PendingFeedbackCannotCountAsSuccess) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto transition_time = Clock::now() - 100ms;
    const auto event_id = recordRequest(validator, transition_time);
    ASSERT_NE(event_id, 0U);

    EXPECT_FALSE(validator.validateTiming(event_id));
    EXPECT_FALSE(validator.meetsDoRequirements());
    const auto metrics = validator.getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 1.0);
    EXPECT_EQ(metrics.compliant_events, 0.0);
    EXPECT_EQ(metrics.comprehensive_0_5s_compliance_percentage, 0.0);
    EXPECT_FALSE(metrics.meets_do178c_requirements);
}

TEST(AnnunciationDeadline, TimeoutAtBoundaryDoesNotFailButLateTimeoutIsRecordedOnce) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto exact_transition = Clock::now() - 500ms;
    const auto exact_event_id = recordRequest(validator, exact_transition);
    ASSERT_NE(exact_event_id, 0U);
    EXPECT_FALSE(validator.recordAnnunciationTimeout(exact_event_id, exact_transition + 500ms));
    EXPECT_TRUE(validator.recordAnnunciationDisplay(exact_event_id, exact_transition + 500ms));

    const auto tick = Clock::duration{1};
    const auto late_transition = Clock::now() - 501ms - tick;
    const auto late_event_id = recordRequest(validator, late_transition);
    ASSERT_NE(late_event_id, 0U);

    int violation_callback_count = 0;
    bool callback_reentered_validator = false;
    validator.registerViolationCallback(
        [&validator, &violation_callback_count, &callback_reentered_validator](
            const AnnunciationTimingEvent& event) {
            ++violation_callback_count;
            AnnunciationTimingEvent observed;
            callback_reentered_validator = validator.getTimingEvent(event.event_id, observed);
        });

    const auto observed_at = late_transition + 500ms + tick;
    EXPECT_TRUE(validator.recordAnnunciationTimeout(late_event_id, observed_at));
    EXPECT_FALSE(validator.recordAnnunciationTimeout(late_event_id, observed_at));
    EXPECT_FALSE(validator.recordAnnunciationDisplay(late_event_id, observed_at));
    EXPECT_EQ(violation_callback_count, 1);
    EXPECT_TRUE(callback_reentered_validator);

    AnnunciationTimingEvent event;
    ASSERT_TRUE(validator.getTimingEvent(late_event_id, event));
    EXPECT_EQ(event.display_time, TimePoint{});
    EXPECT_FALSE(event.comprehensive_0_5s_compliant);
    EXPECT_FALSE(validator.meetsDoRequirements());
}

TEST(AnnunciationDeadline, RejectsStaleFutureAndMisorderedTimes) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto future_transition = Clock::now() + 1s;
    EXPECT_EQ(recordRequest(validator, future_transition), 0U);
    EXPECT_EQ(recordRequest(validator, TimePoint{}), 0U);

    const auto transition_time = Clock::now() - 10ms;
    const auto event_id = recordRequest(validator, transition_time);
    ASSERT_NE(event_id, 0U);
    EXPECT_FALSE(validator.recordAnnunciationDisplay(
        event_id, transition_time - Clock::duration{1}));
    EXPECT_FALSE(validator.recordAnnunciationDisplay(
        event_id, Clock::now() + 1s));
    EXPECT_FALSE(validator.recordAnnunciationTimeout(event_id, transition_time));
    EXPECT_FALSE(validator.validateTiming(event_id));

    EXPECT_TRUE(validator.recordAnnunciationDisplay(event_id, transition_time + 1ms));
    EXPECT_FALSE(validator.recordAnnunciationDisplay(event_id, transition_time + 1ms));
}

TEST(AnnunciationDeadline, TruncatedHistoryAndHighPercentageCannotHideAFailure) {
    TimingValidationConfig config;
    config.event_history_size = 1;
    ModeAnnunciationTimingValidator validator(config);
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto tick = Clock::duration{1};
    const auto late_transition = Clock::now() - 501ms - tick;
    const auto failed_event_id = recordRequest(validator, late_transition);
    ASSERT_NE(failed_event_id, 0U);
    ASSERT_TRUE(validator.recordAnnunciationTimeout(
        failed_event_id, late_transition + 500ms + tick));

    for (int index = 0; index < 999; ++index) {
        const auto transition_time = Clock::now() - 2ms;
        const auto event_id = recordRequest(validator, transition_time);
        ASSERT_NE(event_id, 0U);
        ASSERT_TRUE(validator.recordAnnunciationDisplay(event_id, transition_time + 1ms));
    }

    const auto metrics = validator.getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 1000.0);
    EXPECT_EQ(metrics.compliant_events, 999.0);
    EXPECT_EQ(metrics.violation_events, 1.0);
    EXPECT_DOUBLE_EQ(metrics.comprehensive_0_5s_compliance_percentage, 99.9);
    EXPECT_FALSE(metrics.meets_do178c_requirements);
    EXPECT_FALSE(validator.meetsDoRequirements());
}

TEST(AnnunciationDeadline, PriorityLimitDoesNotReplaceTheFiveHundredMillisecondLimit) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto transition_time = Clock::now() - 150ms;
    const auto event_id = recordRequest(
        validator, transition_time, AnnunciationPriority::CRITICAL);
    ASSERT_NE(event_id, 0U);

    EXPECT_TRUE(validator.recordAnnunciationDisplay(event_id, transition_time + 150ms));

    AnnunciationTimingEvent event;
    ASSERT_TRUE(validator.getTimingEvent(event_id, event));
    EXPECT_FALSE(event.compliant);
    EXPECT_TRUE(event.comprehensive_0_5s_compliant);
    EXPECT_TRUE(validator.meetsDoRequirements());
}

TEST(AnnunciationDeadline, ClearHistoryResetsMetricsWithoutReusingEventIds) {
    ModeAnnunciationTimingValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);

    const auto first_event_id = recordRequest(validator, Clock::now() - 1ms);
    ASSERT_NE(first_event_id, 0U);
    ASSERT_TRUE(validator.recordAnnunciationDisplay(first_event_id));
    ASSERT_EQ(validator.clearHistory(), StatusCode::OK);

    const auto metrics = validator.getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 0.0);
    EXPECT_EQ(metrics.compliant_events, 0.0);
    EXPECT_EQ(metrics.violation_events, 0.0);
    EXPECT_DOUBLE_EQ(metrics.comprehensive_0_5s_compliance_percentage, 0.0);
    EXPECT_FALSE(metrics.meets_do178c_requirements);

    const auto next_event_id = recordRequest(validator, Clock::now() - 1ms);
    EXPECT_GT(next_event_id, first_event_id);
}

}  // namespace test
}  // namespace ap
