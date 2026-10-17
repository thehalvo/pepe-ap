#include "sensor_validation_manager.h"

#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <thread>

namespace ap {
namespace {

class SensorFaultTimingTest : public ::testing::Test {
protected:
    void SetUp() override {
        auto bounds = std::make_shared<SensorReasonablenessBounds>();
        ASSERT_EQ(manager_.initialize(bounds), StatusCode::OK);

        SensorValidationManager::ValidationConfig config{};
        config.sensor_type = "airspeed";
        config.enable_range_check = true;
        config.enable_rate_check = false;
        config.enable_spike_detection = false;
        config.enable_noise_detection = false;
        config.enable_frozen_detection = false;
        config.enable_cross_check = false;
        config.spike_threshold_sigma = 3.0;
        config.noise_threshold_rms = 1.0;
        config.frozen_time_threshold_ms = 1000.0;
        config.consecutive_failures_allowed = 3;
        config.cross_check_tolerance = 0.0;
        ASSERT_EQ(manager_.configureValidation(config), StatusCode::OK);
    }

    SensorData invalidAirspeed() const {
        SensorData data;
        data.airspeed_valid = true;
        data.airspeed_knots = 600.0;
        data.state.airspeed = 600.0;
        return data;
    }

    void injectInvalidSamples(
        std::optional<std::chrono::steady_clock::time_point> occurrence = std::nullopt) {
        for (int sample = 0; sample < 3; ++sample) {
            const auto timestamp = std::chrono::steady_clock::now();
            auto data = invalidAirspeed();
            data.timestamp = timestamp;
            manager_.validateSensorData("pitot_primary", "airspeed", data, timestamp, occurrence);
        }
    }

    SensorValidationManager manager_;
};

TEST_F(SensorFaultTimingTest, MeasuresFromFirstInvalidSampleThroughDetection) {
    const auto occurrence = std::chrono::steady_clock::now() - std::chrono::milliseconds(30);
    injectInvalidSamples(occurrence);

    const auto state = manager_.getValidationState("pitot_primary");
    ASSERT_FALSE(state.is_currently_valid);
    EXPECT_GT(state.time_to_flag_ms, 20.0);
    EXPECT_LT(state.time_to_flag_ms, SensorValidationManager::MAX_FAULT_DETECTION_TIME_MS);
    EXPECT_FALSE(state.occurrence_time_is_estimated);

    const auto history = manager_.getFaultTimingHistory();
    ASSERT_EQ(history.size(), 1u);
    EXPECT_EQ(history.front().fault_occurrence_time, occurrence);
    EXPECT_EQ(history.front().detection_time, state.failure_flagged_time);
    EXPECT_DOUBLE_EQ(history.front().fault_to_detection_ms, state.time_to_flag_ms);
    EXPECT_TRUE(history.front().detection_within_200ms);
}

TEST_F(SensorFaultTimingTest, RecordsCrewAlertLatencyAndRejectsInvalidTransitions) {
    const auto occurrence = std::chrono::steady_clock::now() - std::chrono::milliseconds(30);
    injectInvalidSamples(occurrence);

    const auto state = manager_.getValidationState("pitot_primary");
    ASSERT_NE(state.fault_event_id, 0u);

    EXPECT_EQ(manager_.recordCrewAlert(
                  state.fault_event_id,
                  state.failure_flagged_time - std::chrono::milliseconds(1)),
              StatusCode::ERROR_INVALID_PARAMETER);

    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const auto alert_time = std::chrono::steady_clock::now();
    EXPECT_EQ(manager_.recordCrewAlert(state.fault_event_id, alert_time), StatusCode::OK);
    EXPECT_EQ(manager_.recordCrewAlert(state.fault_event_id, alert_time), StatusCode::ERROR_ALREADY_EXISTS);

    const auto history = manager_.getFaultTimingHistory();
    ASSERT_EQ(history.size(), 1u);
    EXPECT_TRUE(history.front().crew_alert_recorded);
    EXPECT_TRUE(history.front().crew_alert_within_500ms);
    EXPECT_GE(history.front().detection_to_crew_alert_ms, 20.0);
    EXPECT_LT(history.front().detection_to_crew_alert_ms, 100.0);

    const auto statistics = manager_.getFaultTimingStatistics();
    EXPECT_EQ(statistics.detected_faults, 1u);
    EXPECT_EQ(statistics.detections_within_200ms, 1u);
    EXPECT_EQ(statistics.crew_alerts_recorded, 1u);
    EXPECT_EQ(statistics.crew_alerts_within_500ms, 1u);
    EXPECT_EQ(statistics.faults_without_crew_alert, 0u);
    EXPECT_DOUBLE_EQ(statistics.crew_alert_compliance_percentage, 100.0);
}

TEST_F(SensorFaultTimingTest, MarksSampleBasedOccurrenceAsEstimatedAndMissingAlert) {
    injectInvalidSamples();

    const auto history = manager_.getFaultTimingHistory();
    ASSERT_EQ(history.size(), 1u);
    EXPECT_TRUE(history.front().occurrence_time_is_estimated);
    EXPECT_FALSE(history.front().crew_alert_recorded);

    const auto statistics = manager_.getFaultTimingStatistics();
    EXPECT_EQ(statistics.estimated_occurrence_times, 1u);
    EXPECT_EQ(statistics.faults_without_crew_alert, 1u);
    EXPECT_EQ(statistics.crew_alerts_recorded, 0u);
    EXPECT_DOUBLE_EQ(statistics.crew_alert_compliance_percentage, 0.0);
}

TEST_F(SensorFaultTimingTest, DispatchesAlertWhenFaultIsFlagged) {
    size_t dispatch_count = 0;
    manager_.setCrewAlertDispatcher(
        [&dispatch_count](const SensorValidationManager::FaultTimingRecord& event)
            -> std::optional<std::chrono::steady_clock::time_point> {
            ++dispatch_count;
            EXPECT_NE(event.event_id, 0u);
            return std::chrono::steady_clock::now();
        });

    injectInvalidSamples(std::chrono::steady_clock::now() - std::chrono::milliseconds(20));

    EXPECT_EQ(dispatch_count, 1u);
    const auto history = manager_.getFaultTimingHistory();
    ASSERT_EQ(history.size(), 1u);
    EXPECT_TRUE(history.front().crew_alert_recorded);
    EXPECT_TRUE(history.front().crew_alert_within_500ms);
}

} // namespace
} // namespace ap
