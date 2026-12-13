#include "fcc_control_warning.h"
#include "fcc_safe_state.h"
#include "subsystem_errors.h"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

namespace ap {
namespace {

using namespace std::chrono_literals;

FCCActuatorDelivery acceptedVote(TimePoint accepted) {
    FCCActuatorDelivery vote;
    vote.source = FCCActuatorSource::CHANNEL_VOTE;
    vote.input_sequence = 1;
    vote.channel_mask = 3;
    vote.sample_time = accepted - 2ms;
    vote.command_time = accepted - 1ms;
    vote.accepted_at = accepted;
    vote.valid_until = accepted + 40ms;
    return vote;
}

TEST(FCCControlWarningTest, OneCurrentAlertRetainsCriticalHistoryAndIndependentFaults) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 SR-FCC-04 SR-FCC-09 VR-FCC-04");
    StandardWarningSystem warnings;
    ASSERT_EQ(warnings.initialize(), StatusCode::OK);
    ASSERT_EQ(warnings.registerWarning(FCCControlWarning::configuration()), StatusCode::OK);
    FCCSafeStateManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    manager.setRecoveryCallback([] { return true; });
    std::vector<WarningState> notifications;
    const auto observer = warnings.registerWarningCallback([&](const ActiveWarning& warning) {
        if (warning.config.id == FCCControlWarning::id) notifications.push_back(warning.state);
    });
    const auto start = std::chrono::steady_clock::now();
    FCCControlWarning alert(start);
    const auto vote = acceptedVote(start);
    EXPECT_FALSE(alert.update(true, false, vote, start));
    ASSERT_TRUE(manager.enterSafeState(SafeStateEntryCondition::TIMING_VIOLATION, {}));
    const auto history = ErrorManager::getInstance().getRecentErrors(1);
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().code, FCCErrors::SAFE_STATE_ENTRY_TRIGGERED);
    EXPECT_EQ(history.front().severity, ErrorSeverity::CRITICAL);
    EXPECT_EQ(history.front().source, Subsystem::FLIGHT_CONTROL);
    EXPECT_NE(history.front().message.find("TIMING_VIOLATION"), std::string::npos);
    ASSERT_TRUE(alert.update(true, manager.isInSafeState(), vote, start + 1ms));
    ASSERT_EQ(warnings.activateWarning(FCCControlWarning::id), StatusCode::OK);
    ASSERT_EQ(warnings.getActiveWarnings().size(), 1U);
    const auto timing = warnings.getTimingMetrics().front();
    EXPECT_GE(timing.aural_play_time, history.front().timestamp);
    EXPECT_LE(timing.aural_play_time - history.front().timestamp, 200ms);
    EXPECT_GE(timing.visual_display_time, history.front().timestamp);
    EXPECT_LE(timing.visual_display_time - history.front().timestamp, 500ms);

    const auto unrelated = reportFCCError(FCCErrors::FCC_CRITICAL_FAULT, ErrorSeverity::CRITICAL,
                                          "Independent critical FCC fault");
    const auto independent_id = "ERROR_" + std::to_string(static_cast<int>(unrelated.code));
    EXPECT_EQ(warnings.getActiveWarnings().size(), 2U);
    ASSERT_TRUE(manager.attemptRecovery());
    EXPECT_TRUE(alert.update(true, manager.isInSafeState(), vote, start + 2ms));
    EXPECT_TRUE(alert.update(true, false, {}, start + 3ms));
    auto replacement = acceptedVote(start + 5ms);
    replacement.channel_mask = 2;
    replacement.input_sequence = 2;
    EXPECT_FALSE(alert.update(true, false, replacement, start + 6ms));
    ASSERT_EQ(warnings.deactivateWarning(FCCControlWarning::id), StatusCode::OK);
    ASSERT_EQ(warnings.update(0.02), StatusCode::OK);
    EXPECT_EQ(warnings.getActiveWarnings().size(), 1U);
    EXPECT_TRUE(warnings.isWarningActive(independent_id));
    EXPECT_FALSE(warnings.isWarningActive(FCCControlWarning::id));
    EXPECT_EQ(notifications, (std::vector<WarningState>{WarningState::ACTIVE, WarningState::INACTIVE}));
    EXPECT_TRUE(warnings.unregisterWarningCallback(observer));
}

TEST(FCCControlWarningTest, UnmanagedSafeEntryStillWarns) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 SR-FCC-09");
    StandardWarningSystem warnings;
    ASSERT_EQ(warnings.initialize(), StatusCode::OK);
    FCCSafeStateManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_TRUE(manager.enterSafeState(SafeStateEntryCondition::CONTROL_PATH_FAILURE, {}));
    const auto alerts = warnings.getActiveWarnings();
    ASSERT_EQ(alerts.size(), 1U);
    EXPECT_EQ(alerts.front().config.type, WarningType::COMBINED);
    EXPECT_EQ(alerts.front().config.priority, WarningPriority::HIGH);
}

TEST(FCCControlWarningTest, MissingOrExpiredDeliveryCannotClearAnAlert) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-05 SR-FCC-08 SR-FCC-09 VR-FCC-04");
    const auto start = std::chrono::steady_clock::now();
    constexpr auto watchdog = std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
    FCCControlWarning alert(start);
    EXPECT_FALSE(alert.update(true, false, {}, start + watchdog - 1ms));
    EXPECT_TRUE(alert.update(true, false, {}, start + watchdog));
    auto vote = acceptedVote(start + watchdog + 5ms);
    EXPECT_TRUE(alert.update(false, false, vote, vote.accepted_at));
    EXPECT_TRUE(alert.update(true, true, vote, vote.accepted_at));
    vote.source = FCCActuatorSource::SAFE_STATE;
    EXPECT_TRUE(alert.update(true, false, vote, vote.accepted_at));
    vote.source = FCCActuatorSource::CHANNEL_VOTE;
    vote.channel_mask = 0;
    EXPECT_TRUE(alert.update(true, false, vote, vote.accepted_at));
    vote.channel_mask = 1;
    EXPECT_TRUE(alert.update(true, false, vote, vote.valid_until));
    auto current = acceptedVote(vote.valid_until + 1ms);
    EXPECT_FALSE(alert.update(true, false, current, current.accepted_at));
    EXPECT_TRUE(alert.update(false, false, current, current.accepted_at + 1ms));
    EXPECT_TRUE(alert.update(true, false, current, current.accepted_at + 2ms));
}

TEST(FCCControlWarningTest, QuietIntervalIsExcludedButLateRepeatsRemainFailures) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 SR-FCC-04 VR-FCC-04");
    StandardWarningSystem warnings;
    ASSERT_EQ(warnings.initialize(), StatusCode::OK);
    auto config = FCCControlWarning::configuration();
    config.id = "INDEPENDENT_FAULT";
    config.repeatable = true;
    config.repeat_interval = 220ms;
    ASSERT_EQ(warnings.registerWarning(config), StatusCode::OK);
    ASSERT_EQ(warnings.activateWarning(config.id), StatusCode::OK);
    const auto initial = warnings.getActiveWarnings().front();
    const auto due = initial.last_repeat_time + config.repeat_interval;
    std::this_thread::sleep_until(due);
    ASSERT_EQ(warnings.update(0.02), StatusCode::OK);
    const auto repeat = warnings.getActiveWarnings().front();
    EXPECT_EQ(repeat.repeat_count, 1);
    EXPECT_EQ(repeat.activation_time, initial.activation_time);
    EXPECT_EQ(repeat.timing.aural_requested_time, due);
    EXPECT_GE(repeat.timing.aural_play_time, due);
    EXPECT_LE(repeat.timing.aural_play_time - due, 200ms);
    EXPECT_EQ(repeat.timing.aural_latency, std::chrono::duration_cast<std::chrono::milliseconds>(
        repeat.timing.aural_play_time - due));
    EXPECT_TRUE(warnings.isTimingCompliant());

    const auto next = repeat.last_repeat_time + config.repeat_interval;
    std::this_thread::sleep_until(next + 205ms);
    ASSERT_EQ(warnings.update(0.02), StatusCode::OK);
    const auto late = warnings.getActiveWarnings().front();
    EXPECT_EQ(late.repeat_count, 2);
    EXPECT_EQ(late.timing.aural_requested_time, next);
    EXPECT_GT(late.timing.aural_latency, 200ms);
    EXPECT_FALSE(warnings.isTimingCompliant());
}

} // namespace
} // namespace ap
