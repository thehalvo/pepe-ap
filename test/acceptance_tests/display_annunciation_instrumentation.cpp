#include <gtest/gtest.h>

#include "autopilot_flight_director.h"

#include <chrono>
#include <string>
#include <vector>

namespace ap::test {

class DisplayAnnunciationInstrumentationTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_EQ(manager_.initialize(), StatusCode::OK);
        ASSERT_GT(manager_.registerDisplayUpdateCallback(
            [](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
                return event.delivery && event.delivery->confirm(std::chrono::steady_clock::now())
                    ? StatusCode::OK : StatusCode::ERROR_INVALID_STATE;
            }), 0);
    }

    ModeAnnunciation activate(AutopilotMode mode,
                              AnnunciationPriority priority = AnnunciationPriority::STATUS) {
        EXPECT_EQ(manager_.requestModeAnnunciation(mode, true, false, priority), StatusCode::OK);
        EXPECT_EQ(manager_.processAnnunciationTiming(), StatusCode::OK);
        return manager_.getModeAnnunciation(mode);
    }

    ModeAnnunciationManager manager_;
};

TEST_F(DisplayAnnunciationInstrumentationTest, ModeChangeAnnunciationTiming) {
    const ModeAnnunciation annunciation = activate(AutopilotMode::ALTITUDE_HOLD);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        annunciation.annunciation_display_time - annunciation.annunciation_request_time).count();
    EXPECT_TRUE(annunciation.active);
    EXPECT_TRUE(annunciation.timing_compliant);
    EXPECT_GE(elapsed_ms, 0.0);
    EXPECT_LE(elapsed_ms, 500.0);
}

TEST_F(DisplayAnnunciationInstrumentationTest, WarningCautionInstrumentation) {
    const ModeAnnunciation warning = activate(
        AutopilotMode::GO_AROUND, AnnunciationPriority::WARNING);
    EXPECT_TRUE(warning.active);
    EXPECT_EQ(warning.priority, AnnunciationPriority::WARNING);
}

TEST_F(DisplayAnnunciationInstrumentationTest, MultiDisplayCoordination) {
    const std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH
    };
    for (const AutopilotMode mode : modes) {
        activate(mode);
    }
    EXPECT_EQ(manager_.getActiveAnnunciations().size(), modes.size());
}

TEST_F(DisplayAnnunciationInstrumentationTest, AlertPriorityQueuing) {
    activate(AutopilotMode::ALTITUDE_HOLD, AnnunciationPriority::STATUS);
    activate(AutopilotMode::GO_AROUND, AnnunciationPriority::WARNING);
    const auto active = manager_.getActiveAnnunciations();
    ASSERT_EQ(active.size(), 2U);
    bool found_warning = false;
    for (const auto& annunciation : active) {
        found_warning = found_warning || annunciation.priority == AnnunciationPriority::WARNING;
    }
    EXPECT_TRUE(found_warning);
}

TEST_F(DisplayAnnunciationInstrumentationTest, LongDurationContinuousLogging) {
    for (int iteration = 0; iteration < 1000; ++iteration) {
        const bool active = (iteration % 2) == 0;
        ASSERT_EQ(manager_.requestModeAnnunciation(
                      AutopilotMode::HEADING_HOLD, active, !active),
                  StatusCode::OK);
        ASSERT_EQ(manager_.processAnnunciationTiming(), StatusCode::OK);
    }
    EXPECT_TRUE(manager_.meetsDoTimingRequirements());
}

TEST_F(DisplayAnnunciationInstrumentationTest, FailureModeDisplays) {
    activate(AutopilotMode::APPROACH);
    ASSERT_EQ(manager_.requestModeAnnunciation(
                  AutopilotMode::APPROACH, false, false),
              StatusCode::OK);
    ASSERT_EQ(manager_.processAnnunciationTiming(), StatusCode::OK);
    EXPECT_FALSE(manager_.getModeAnnunciation(AutopilotMode::APPROACH).active);
}

TEST_F(DisplayAnnunciationInstrumentationTest, DisplayVisibilityInstrumentation) {
    const ModeAnnunciation annunciation = activate(AutopilotMode::GO_AROUND);
    EXPECT_GT(annunciation.update_sequence_number, 0U);
    EXPECT_FALSE(annunciation.annunciation_pending);
}

TEST_F(DisplayAnnunciationInstrumentationTest, CertificationDataExport) {
    activate(AutopilotMode::ALTITUDE_HOLD);
    const auto metrics = manager_.getTimingMetrics();
    EXPECT_FALSE(metrics.empty());
    const std::string report = manager_.generateDO178CCertificationReport();
    EXPECT_FALSE(report.empty());
    EXPECT_FALSE(manager_.hasTimingViolations());
}

} // namespace ap::test
