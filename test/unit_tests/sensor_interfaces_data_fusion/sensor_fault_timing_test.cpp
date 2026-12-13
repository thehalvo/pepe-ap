#include "sensor_validation_manager.h"
#include "arinc_429_interface.h"

#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

namespace ap {
namespace {

TEST(SensorValidationConfiguration, PartialSettingsHaveDefinedValuesBeforeRegistration) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01");
    SensorValidationManager::ValidationConfig config;
    config.sensor_type = "airspeed";
    config.enable_range_check = true;
    EXPECT_FALSE(config.enable_rate_check);
    EXPECT_FALSE(config.enable_spike_detection);
    EXPECT_FALSE(config.enable_noise_detection);
    EXPECT_FALSE(config.enable_frozen_detection);
    EXPECT_FALSE(config.enable_cross_check);
    EXPECT_TRUE(config.cross_check_sensors.empty());
    EXPECT_DOUBLE_EQ(config.cross_check_tolerance, 0.0);
    EXPECT_DOUBLE_EQ(config.spike_threshold_sigma, 0.0);
    EXPECT_DOUBLE_EQ(config.noise_threshold_rms, 0.0);
    EXPECT_DOUBLE_EQ(config.frozen_time_threshold_ms, 0.0);
    EXPECT_EQ(config.consecutive_failures_allowed, 0);

    SensorValidationManager manager;
    ASSERT_EQ(manager.initialize(std::make_shared<SensorReasonablenessBounds>()), StatusCode::OK);
    config.consecutive_failures_allowed = 2;
    ASSERT_EQ(manager.configureValidation(config), StatusCode::OK);
    config.sensor_type = "altitude";
    config.consecutive_failures_allowed = 1;
    ASSERT_EQ(manager.configureValidation(config), StatusCode::OK);
    SensorData sample{};
    sample.airspeed_valid = true;
    sample.airspeed_knots = sample.state.airspeed = 600.0;
    const auto now = std::chrono::steady_clock::now();
    for (int i = 0; i < 2; ++i) {
        sample.timestamp = now - std::chrono::milliseconds(20 * (1 - i));
        const auto result = manager.validateSensorData("primary", "airspeed", sample, sample.timestamp);
        EXPECT_FALSE(result.is_valid);
        EXPECT_EQ(result.failure_type, SensorValidationManager::ValidationFailureType::RANGE_EXCEEDED);
        EXPECT_EQ(manager.getValidationState("primary").is_currently_valid, i == 0);
    }
}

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

    void configureAirspeedNoise(bool detect_spikes) {
        SensorValidationManager::ValidationConfig config{};
        config.sensor_type = "airspeed";
        config.enable_range_check = true;
        config.enable_noise_detection = true;
        config.enable_spike_detection = detect_spikes;
        config.spike_threshold_sigma = 3.0;
        config.noise_threshold_rms = 2.0;
        config.consecutive_failures_allowed = 3;
        ASSERT_EQ(manager_.configureValidation(config), StatusCode::OK);
    }

    SensorValidationManager::ValidationResult checkAirspeed(
        const std::string& id, double speed, TimePoint timestamp,
        SensorValidationManager::AirspeedEncoding encoding =
            SensorValidationManager::AirspeedEncoding::DIRECT) {
        SensorData data;
        data.timestamp = timestamp;
        data.airspeed_valid = true;
        data.state.airspeed = data.airspeed_knots = speed;
        return manager_.validateSensorData(id, "airspeed", data, timestamp, std::nullopt, encoding);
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

TEST_F(SensorFaultTimingTest, SteadyAirspeedAndAccelerationDoNotRegisterAsNoise) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(5);
    for (int i = 0; i < 40; ++i) {
        const auto elapsed = std::chrono::milliseconds(i * 100 + (i % 2) * 25);
        const double accelerating = 215.0 + 5.0 * std::chrono::duration<double>(elapsed).count();
        ASSERT_TRUE(checkAirspeed("constant", 250.0, start + elapsed).is_valid);
        ASSERT_TRUE(checkAirspeed("accelerating", accelerating, start + elapsed).is_valid);
    }
    EXPECT_TRUE(manager_.getFaultTimingHistory().empty());
}

TEST_F(SensorFaultTimingTest, ExcessiveAirspeedNoiseIsDetectedIndependentlyOfSpikes) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(false);
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(600);
    for (int i = 0; i < 24; ++i) {
        const auto time = start + std::chrono::milliseconds(i * 25);
        const double base = 250.0 + i * 0.1;
        const double sign = i % 2 ? 1.0 : -1.0;
        ASSERT_TRUE(checkAirspeed("quiet", base + sign * 1.5, time).is_valid);
        const auto noisy = checkAirspeed("noisy", base + sign * 3.0, time);
        if (i < 9) {
            EXPECT_TRUE(noisy.is_valid);
        } else {
            EXPECT_FALSE(noisy.is_valid);
            EXPECT_EQ(noisy.failure_type,
                      SensorValidationManager::ValidationFailureType::NOISE_EXCESSIVE);
        }
    }
    EXPECT_FALSE(manager_.getValidationState("noisy").is_currently_valid);
    EXPECT_TRUE(manager_.getValidationState("quiet").is_currently_valid);
}

TEST_F(SensorFaultTimingTest, DistinguishesAQuantizedSpeedTrendFromAnIsolatedSpike) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    // Consecutive votes from two air data channels at 50 Hz.
    const std::array<double, 20> speeds{{
        244.9375, 244.9375, 244.9375, 244.9375, 244.875,
        244.875, 244.875, 244.875, 244.875, 244.875,
        244.9375, 244.9375, 244.9375, 244.9375, 244.9375,
        244.9375, 244.9375, 244.9375, 244.9375, 245.0625
    }};
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    for (std::size_t i = 0; i < speeds.size(); ++i) {
        const auto timestamp = start + std::chrono::milliseconds(20 * i);
        const auto trend = checkAirspeed("voted", speeds[i], timestamp);
        EXPECT_TRUE(trend.is_valid) << trend.failure_details;
        const bool final_sample = i + 1 == speeds.size();
        const auto spike = checkAirspeed("spike", speeds[i] + (final_sample ? 2.0 : 0.0), timestamp);
        if (final_sample) {
            EXPECT_FALSE(spike.is_valid);
            EXPECT_EQ(spike.failure_type, SensorValidationManager::ValidationFailureType::SPIKE_DETECTED);
        } else {
            EXPECT_TRUE(spike.is_valid) << spike.failure_details;
        }
    }
}

TEST_F(SensorFaultTimingTest, BusResolutionAppliesOnlyToBusSamplesAndPreservesStepDetection) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    using Encoding = SensorValidationManager::AirspeedEncoding;
    constexpr double bit = 1.0 / avionics::arinc429_utils::AIRSPEED_COUNTS_PER_KNOT;
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    for (int i = 0; i < 20; ++i) {
        const auto time = start + std::chrono::milliseconds(20 * i);
        ASSERT_TRUE(checkAirspeed("one", 240.0, time, Encoding::ARINC429).is_valid);
        ASSERT_TRUE(checkAirspeed("two", 240.0, time, Encoding::ARINC429).is_valid);
        ASSERT_TRUE(checkAirspeed("direct", 240.0, time).is_valid);
    }
    const auto next = start + std::chrono::milliseconds(400);
    const auto one = checkAirspeed("one", 240.0 + bit, next, Encoding::ARINC429);
    EXPECT_TRUE(one.is_valid) << one.failure_details;
    const auto two = checkAirspeed("two", 240.0 + 2.0 * bit, next, Encoding::ARINC429);
    EXPECT_FALSE(two.is_valid);
    EXPECT_EQ(two.failure_type, SensorValidationManager::ValidationFailureType::SPIKE_DETECTED);
    const auto direct = checkAirspeed("direct", 240.0 + bit, next);
    EXPECT_FALSE(direct.is_valid);
    EXPECT_EQ(direct.failure_type, SensorValidationManager::ValidationFailureType::SPIKE_DETECTED);
}

TEST_F(SensorFaultTimingTest, VotedCruiseAirspeedRemainsValidAcrossQuantizedTurns) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    constexpr auto bus = SensorValidationManager::AirspeedEncoding::ARINC429;
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(37);
    constexpr double pi = 3.14159265358979323846;
    const auto word = [](double value) {
        return avionics::arinc429_utils::decodeAirspeed(
            avionics::arinc429_utils::encodeAirspeed(value));
    };
    // Three full speed cycles for the five application profiles at 50 Hz.
    for (double cruise : {243.0, 256.0, 231.5, 235.0, 193.5}) {
        const std::string id = std::to_string(cruise);
        for (int frame = 0; frame < 1800; ++frame) {
            const double t = frame * 0.02;
            const double speed = cruise + 2.5 * std::sin(2.0 * pi * t / 12.0);
            const double phase = 2.0 * pi * 1.37 * t;
            const double voted = 0.5 * (word(speed + 0.16 * std::sin(phase)) +
                                        word(speed + 0.16 * std::sin(phase + pi / 2.0)));
            const auto time = start + std::chrono::milliseconds(20 * frame);
            const auto full = checkAirspeed(id, voted, time, bus);
            ASSERT_TRUE(full.is_valid) << id << " at " << t << " s " << full.failure_details;
            // A missed poll leaves a real 40 ms interval between acquisitions.
            if (frame % 5 != 4) {
                const auto polled = checkAirspeed(id + "_polled", voted, time, bus);
                ASSERT_TRUE(polled.is_valid) << id << " at " << t << " s " << polled.failure_details;
            }
        }
    }
    EXPECT_TRUE(manager_.getFaultTimingHistory().empty());
}

TEST_F(SensorFaultTimingTest, APartialVoteCannotHideAStepOrMultiplyAFault) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    constexpr auto bus = SensorValidationManager::AirspeedEncoding::ARINC429;
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    for (int i = 0; i < 20; ++i) {
        ASSERT_TRUE(checkAirspeed("voted", 240.0, start + std::chrono::milliseconds(20 * i), bus).is_valid);
    }
    const auto next = start + std::chrono::milliseconds(400);
    ASSERT_TRUE(checkAirspeed("voted", 240.125, next, bus).is_valid);
    for (int i = 0; i < 4; ++i) {
        const auto complete = checkAirspeed("voted", 240.25, next, bus);
        EXPECT_FALSE(complete.is_valid);
        EXPECT_EQ(complete.failure_type, SensorValidationManager::ValidationFailureType::SPIKE_DETECTED);
    }
    const auto replay = checkAirspeed("voted", 240.0, start, bus);
    EXPECT_FALSE(replay.is_valid);
    EXPECT_EQ(replay.failure_type, SensorValidationManager::ValidationFailureType::TIMING_VIOLATION);
    const auto status = manager_.getValidationState("voted");
    EXPECT_EQ(status.total_validations, 21);
    EXPECT_EQ(status.consecutive_failures, 1);
    ASSERT_EQ(status.recent_validations.size(), 21U);
    EXPECT_FALSE(status.recent_validations.back().is_valid);
    EXPECT_EQ(status.recent_validations.back().validation_time, next);
    EXPECT_TRUE(manager_.getFaultTimingHistory().empty());
}

TEST_F(SensorFaultTimingTest, AOneCountReversalWithIrregularAcquisitionTimesIsNotASpike) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    configureAirspeedNoise(true);
    constexpr auto bus = SensorValidationManager::AirspeedEncoding::ARINC429;
    // Captured voted readings around a wide body turn in airspeed.
    constexpr std::array<int, 20> ages_us{{
        499562, 480033, 439952, 419960, 379693, 339959, 320078, 299800, 260098, 239488,
        219874, 180087, 159968, 140068, 120111, 99784, 79952, 59793, 39463, 0
    }};
    constexpr std::array<double, 20> speeds{{
        256.5, 256.5, 256.5625, 256.5625, 256.6875, 256.75, 256.8125, 256.875, 256.9375, 257.0,
        257.0, 257.0625, 257.125, 257.125, 257.1875, 257.25, 257.25, 257.25, 257.3125, 257.25
    }};
    const auto end = std::chrono::steady_clock::now();
    for (size_t i = 0; i < speeds.size(); ++i) {
        const auto time = end - std::chrono::microseconds(ages_us[i]);
        const auto result = checkAirspeed("voted", speeds[i], time, bus);
        ASSERT_TRUE(result.is_valid) << i << " " << result.failure_details;
    }
}

TEST_F(SensorFaultTimingTest, FrozenAirspeedUsesTheDurationOfRepeatedAcquisitions) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    SensorValidationManager::ValidationConfig config{};
    config.sensor_type = "airspeed";
    config.enable_frozen_detection = true;
    config.frozen_time_threshold_ms = 1000.0;
    config.consecutive_failures_allowed = 3;
    ASSERT_EQ(manager_.configureValidation(config), StatusCode::OK);
    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    for (int i = 0; i < 50; ++i) {
        const auto time = start + std::chrono::milliseconds(20 * i);
        ASSERT_TRUE(checkAirspeed("frozen", 240.0, time).is_valid);
        ASSERT_TRUE(checkAirspeed("frozen", 240.0, time).is_valid);
        ASSERT_TRUE(checkAirspeed("drifting", 240.0 + i * 0.0005, time).is_valid);
    }
    const auto limit = start + std::chrono::seconds(1);
    const auto frozen = checkAirspeed("frozen", 240.0, limit);
    EXPECT_FALSE(frozen.is_valid);
    EXPECT_EQ(frozen.failure_type, SensorValidationManager::ValidationFailureType::FROZEN_VALUE);
    EXPECT_TRUE(checkAirspeed("drifting", 240.025, limit).is_valid);
    EXPECT_TRUE(checkAirspeed("frozen", 240.125, limit + std::chrono::milliseconds(20)).is_valid);
}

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
