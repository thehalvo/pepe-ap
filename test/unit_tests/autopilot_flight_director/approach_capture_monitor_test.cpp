#include "approach_capture_monitor.h"

#include <gtest/gtest.h>

#include <chrono>
#include <optional>

namespace ap {
namespace {

using namespace std::chrono_literals;

AircraftState makeState() {
    AircraftState state;
    state.airspeed = 140.0;
    state.sensor_status.any_airspeed_valid = true;
    state.on_ground = false;
    return state;
}

ApproachGuidanceSample makeGuidance(TimePoint timestamp, uint16_t revision = 1) {
    ApproachGuidanceSample sample;
    sample.plan_version.revision = revision;
    sample.plan_version.active_waypoint_index = 4;
    sample.plan_version.generation = 2;
    sample.timestamp = timestamp;
    sample.cross_track_error_nm = 0.1;
    sample.track_angle_error_deg = 2.0;
    sample.vertical_deviation_ft = 40.0;
    sample.flight_path_angle_deg = -3.0;
    sample.capture_mode = false;
    sample.vnav_path_mode = true;
    sample.vnav_altitude_mode = false;
    return sample;
}

TEST(ApproachCaptureMonitorTest, AllowsStableRepeatedCurrentFrame) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    const auto frame = makeGuidance(TimePoint{} + 10s);

    EXPECT_TRUE(monitor.update(state, frame));
    EXPECT_FALSE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, frame));
    EXPECT_FALSE(monitor.lost());
}

TEST(ApproachCaptureMonitorTest, ExposesOnlyTheCurrentlyCapturedFrame) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    auto frame = makeGuidance(TimePoint{} + 10s);
    EXPECT_EQ(monitor.capturedSample(), nullptr);
    ASSERT_TRUE(monitor.update(state, frame));
    ASSERT_NE(monitor.capturedSample(), nullptr);
    EXPECT_EQ(monitor.capturedSample()->timestamp, frame.timestamp);
    frame.timestamp += 20ms;
    frame.cross_track_error_nm = -0.15;
    frame.vertical_deviation_ft = -70.0;
    ASSERT_TRUE(monitor.update(state, frame));
    ASSERT_NE(monitor.capturedSample(), nullptr);
    EXPECT_EQ(monitor.capturedSample()->cross_track_error_nm, frame.cross_track_error_nm);
    EXPECT_EQ(monitor.capturedSample()->vertical_deviation_ft, frame.vertical_deviation_ft);
    EXPECT_FALSE(monitor.update(state, std::nullopt));
    EXPECT_EQ(monitor.capturedSample(), nullptr);
}

TEST(ApproachCaptureMonitorTest, RejectsMissingTimestampAndConflictingMeasurementsAtOneTime) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    EXPECT_FALSE(monitor.update(state, makeGuidance(TimePoint{})));
    EXPECT_FALSE(monitor.lost());

    auto frame = makeGuidance(TimePoint{} + 10s);
    ASSERT_TRUE(monitor.update(state, frame));
    frame.track_angle_error_deg = 1.0;
    EXPECT_FALSE(monitor.update(state, frame));
    EXPECT_TRUE(monitor.lost());
    frame.timestamp += 20ms;
    EXPECT_TRUE(monitor.update(state, frame));
}

TEST(ApproachCaptureMonitorTest, MissingGuidanceRaisesOneLossEdgeAndNeedsNewFrame) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    const auto first = makeGuidance(TimePoint{} + 10s);

    ASSERT_TRUE(monitor.update(state, first));
    EXPECT_FALSE(monitor.update(state, std::nullopt));
    EXPECT_TRUE(monitor.lost());
    EXPECT_FALSE(monitor.update(state, std::nullopt));
    EXPECT_FALSE(monitor.lost());
    EXPECT_FALSE(monitor.update(state, first));
    EXPECT_FALSE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, makeGuidance(TimePoint{} + 11s)));
    EXPECT_FALSE(monitor.lost());
}

TEST(ApproachCaptureMonitorTest, InvalidGuidanceRaisesLossAndCannotBeCorrectedAtSameTime) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    const auto first = makeGuidance(TimePoint{} + 20s);
    ASSERT_TRUE(monitor.update(state, first));

    auto invalid = makeGuidance(TimePoint{} + 21s);
    invalid.vertical_deviation_ft = 101.0;
    EXPECT_FALSE(monitor.update(state, invalid));
    EXPECT_TRUE(monitor.lost());

    EXPECT_FALSE(monitor.update(state, makeGuidance(invalid.timestamp)));
    EXPECT_FALSE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, makeGuidance(TimePoint{} + 22s)));
}

TEST(ApproachCaptureMonitorTest, RegressingGuidanceRaisesLossAndNeedsNewerTimestamp) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    const auto current = makeGuidance(TimePoint{} + 30s);
    ASSERT_TRUE(monitor.update(state, current));

    EXPECT_FALSE(monitor.update(state, makeGuidance(TimePoint{} + 29s)));
    EXPECT_TRUE(monitor.lost());
    EXPECT_FALSE(monitor.update(state, current));
    EXPECT_FALSE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, makeGuidance(TimePoint{} + 31s)));
}

TEST(ApproachCaptureMonitorTest, PlanChangeRaisesLossAndNewPlanCanCaptureOnLaterFrame) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    ASSERT_TRUE(monitor.update(state, makeGuidance(TimePoint{} + 40s, 1)));

    EXPECT_FALSE(monitor.update(state, makeGuidance(TimePoint{} + 41s, 2)));
    EXPECT_TRUE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, makeGuidance(TimePoint{} + 42s, 2)));
    EXPECT_FALSE(monitor.lost());
}

TEST(ApproachCaptureMonitorTest, ResetClearsCaptureAndGuidanceHistory) {
    ApproachCaptureMonitor monitor;
    const auto state = makeState();
    const auto frame = makeGuidance(TimePoint{} + 50s);
    ASSERT_TRUE(monitor.update(state, frame));

    monitor.reset();

    EXPECT_FALSE(monitor.lost());
    EXPECT_TRUE(monitor.update(state, frame));
}

}
}
