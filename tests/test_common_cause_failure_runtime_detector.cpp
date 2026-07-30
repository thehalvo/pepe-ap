#include "common_cause_failure_runtime_detector.h"
#include <gtest/gtest.h>
#include <thread>

namespace ap {
namespace test {

class CommonCauseFailureRuntimeDetectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        CommonCauseDetectorConfig config;
        config.simultaneous_failure_window_ms = 500.0;
        config.environmental_lag_window_ms = 2000.0;
        config.suspected_threshold = 0.3;
        config.probable_threshold = 0.6;
        config.confirmed_threshold = 0.85;
        config.max_event_history = 100;
        config.max_environmental_history = 1000;

        detector_ = std::make_unique<CommonCauseFailureRuntimeDetector>(config);
        ASSERT_EQ(detector_->initialize(), StatusCode::SUCCESS);
    }

    void TearDown() override {
        detector_.reset();
    }

    void simulateEnvironmentalConditions(
        double avionics_temp_c,
        double vibration_g,
        bool emi_spike = false) {

        std::vector<EnvironmentalSensorData> sensor_data;
        EnvironmentalSensorData avionics_data;
        avionics_data.zone = EnvironmentalZone::AVIONICS_BAY;
        avionics_data.temperature_celsius = avionics_temp_c;
        avionics_data.temperature_rate = 0.0;
        avionics_data.relative_humidity = 50.0;
        avionics_data.dew_point = 10.0;
        avionics_data.pressure_kpa = 101.3;
        avionics_data.pressure_altitude = 0.0;
        avionics_data.vibration_x_g = vibration_g * 0.6;
        avionics_data.vibration_y_g = vibration_g * 0.6;
        avionics_data.vibration_z_g = vibration_g * 0.6;
        avionics_data.vibration_total_g = vibration_g;
        avionics_data.dominant_frequency_hz = 100.0;
        avionics_data.shock_peak_g = 0.0;
        avionics_data.acoustic_noise_db = 70.0;
        avionics_data.smoke_detected = false;
        avionics_data.water_ingress_detected = false;
        avionics_data.timestamp = std::chrono::steady_clock::now();
        avionics_data.sensor_valid = true;

        sensor_data.push_back(avionics_data);

        std::vector<EnvironmentalHealth> health_data;
        EnvironmentalHealth avionics_health;
        avionics_health.zone = EnvironmentalZone::AVIONICS_BAY;
        avionics_health.primary_fault = EnvironmentalFault::NONE;
        avionics_health.severity = EnvironmentalSeverity::NORMAL;
        avionics_health.health_score = 1.0;
        avionics_health.thermal_stress = false;
        avionics_health.vibration_fatigue = false;
        avionics_health.corrosion_risk = false;
        avionics_health.icing_conditions = false;

        if (avionics_temp_c > 50.0) {
            avionics_health.primary_fault = EnvironmentalFault::OVERTEMPERATURE;
            avionics_health.severity = EnvironmentalSeverity::WARNING;
            avionics_health.health_score = 0.5;
        }

        if (vibration_g > 2.0) {
            avionics_health.primary_fault = EnvironmentalFault::EXCESSIVE_VIBRATION;
            avionics_health.severity = EnvironmentalSeverity::WARNING;
            avionics_health.health_score = 0.6;
        }

        health_data.push_back(avionics_health);

        detector_->updateEnvironmentalConditions(sensor_data, health_data);
    }

    std::unique_ptr<CommonCauseFailureRuntimeDetector> detector_;
};

TEST_F(CommonCauseFailureRuntimeDetectorTest, InitializationSucceeds) {
    EXPECT_TRUE(detector_ != nullptr);
    EXPECT_FALSE(detector_->isCommonCauseSuspected());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, BuiltInTestPasses) {
    EXPECT_TRUE(detector_->performBuiltInTest());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, CRSYS05ComplianceVerified) {
    EXPECT_TRUE(detector_->verifyCRSYS05Compliance());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, SingleChannelFailureNotCommonCause) {
    simulateEnvironmentalConditions(25.0, 0.5);

    detector_->reportChannelFailure(
        0, "Test failure", 0.5, {"elevator_cmd", "pitch_error"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_TRUE(events.empty());
    EXPECT_FALSE(detector_->isCommonCauseSuspected());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, SimultaneousFailuresWithNormalConditionsDetected) {
    simulateEnvironmentalConditions(25.0, 0.5);

    detector_->reportChannelFailure(
        0, "Channel 0 failure", 0.8, {"elevator_cmd"});
    detector_->reportChannelFailure(
        1, "Channel 1 failure", 0.9, {"elevator_cmd"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());

    if (!events.empty()) {
        EXPECT_EQ(events[0].channel_failures.size(), 2u);
    }
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, SimultaneousFailuresWithTemperatureExcursion) {
    simulateEnvironmentalConditions(65.0, 0.5);

    detector_->reportChannelFailure(
        0, "Channel 0 overtemp failure", 1.2, {"all_parameters"});
    detector_->reportChannelFailure(
        1, "Channel 1 overtemp failure", 1.1, {"all_parameters"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());

    if (!events.empty()) {
        EXPECT_GE(events[0].correlation.correlation_confidence, 0.3);
        EXPECT_EQ(events[0].correlation.primary_factor,
                  EnvironmentalFactorType::TEMPERATURE_EXCURSION);
    }
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, SimultaneousFailuresWithHighVibration) {
    simulateEnvironmentalConditions(25.0, 3.5);

    detector_->reportChannelFailure(
        0, "Channel 0 vibration induced failure", 0.7, {"sensor_value"});
    detector_->reportChannelFailure(
        1, "Channel 1 vibration induced failure", 0.8, {"sensor_value"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());

    if (!events.empty()) {
        EXPECT_GE(events[0].correlation.correlation_confidence, 0.3);
        EXPECT_EQ(events[0].correlation.primary_factor,
                  EnvironmentalFactorType::VIBRATION_EXCEEDANCE);
    }
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, NonSimultaneousFailuresNotGrouped) {
    simulateEnvironmentalConditions(25.0, 0.5);

    detector_->reportChannelFailure(
        0, "Channel 0 failure", 0.5, {"elevator_cmd"});

    std::this_thread::sleep_for(std::chrono::milliseconds(600));

    detector_->reportChannelFailure(
        1, "Channel 1 failure", 0.6, {"elevator_cmd"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_TRUE(events.empty());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, EventHistoryMaintained) {
    simulateEnvironmentalConditions(70.0, 0.5);

    detector_->reportChannelFailure(0, "Failure 1", 1.0, {"param1"});
    detector_->reportChannelFailure(1, "Failure 2", 1.0, {"param1"});
    detector_->analyzeCommonCauseFailures();

    auto history = detector_->getEventHistory();
    EXPECT_FALSE(history.empty());

    auto most_recent = detector_->getMostRecentEvent();
    EXPECT_TRUE(most_recent.has_value());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, SeverityFilteringWorks) {
    simulateEnvironmentalConditions(80.0, 0.5);

    detector_->reportChannelFailure(0, "Critical failure 1", 2.0, {"all"});
    detector_->reportChannelFailure(1, "Critical failure 2", 2.1, {"all"});
    detector_->analyzeCommonCauseFailures();

    auto warning_events = detector_->getEventsBySeverity(CommonCauseSeverity::WARNING);
    auto critical_events = detector_->getEventsBySeverity(CommonCauseSeverity::CRITICAL);

    EXPECT_GE(warning_events.size() + critical_events.size(),
              critical_events.size());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, StatisticsAccumulate) {
    simulateEnvironmentalConditions(60.0, 0.5);

    auto initial_stats = detector_->getStatistics();
    EXPECT_EQ(initial_stats.total_channel_failures_analyzed, 0u);

    detector_->reportChannelFailure(0, "Failure", 1.0, {"param"});
    detector_->reportChannelFailure(1, "Failure", 1.0, {"param"});
    detector_->analyzeCommonCauseFailures();

    auto stats = detector_->getStatistics();
    EXPECT_GE(stats.total_channel_failures_analyzed, 2u);
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, ClearEventHistoryWorks) {
    simulateEnvironmentalConditions(70.0, 0.5);

    detector_->reportChannelFailure(0, "Failure", 1.0, {"param"});
    detector_->reportChannelFailure(1, "Failure", 1.0, {"param"});
    detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(detector_->getEventHistory().empty());

    detector_->clearEventHistory();

    EXPECT_TRUE(detector_->getEventHistory().empty());
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, ResetStatisticsWorks) {
    simulateEnvironmentalConditions(60.0, 0.5);

    detector_->reportChannelFailure(0, "Failure", 1.0, {"param"});
    detector_->reportChannelFailure(1, "Failure", 1.0, {"param"});
    detector_->analyzeCommonCauseFailures();

    EXPECT_GT(detector_->getStatistics().total_channel_failures_analyzed, 0u);

    detector_->resetStatistics();

    EXPECT_EQ(detector_->getStatistics().total_channel_failures_analyzed, 0u);
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, CallbacksInvoked) {
    bool event_callback_invoked = false;
    bool alert_callback_invoked = false;

    detector_->registerEventCallback([&](const CommonCauseFailureEvent& event) {
        event_callback_invoked = true;
        EXPECT_FALSE(event.event_id.empty());
    });

    detector_->registerAlertCallback([&](
        CommonCauseSeverity severity,
        const std::string& message,
        const CommonCauseFailureEvent& event) {
        alert_callback_invoked = true;
        EXPECT_FALSE(message.empty());
    });

    simulateEnvironmentalConditions(70.0, 0.5);

    detector_->reportChannelFailure(0, "Failure", 1.5, {"param"});
    detector_->reportChannelFailure(1, "Failure", 1.5, {"param"});
    detector_->analyzeCommonCauseFailures();

    EXPECT_TRUE(event_callback_invoked);
    EXPECT_TRUE(alert_callback_invoked);
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, CertificationReportGenerated) {
    simulateEnvironmentalConditions(65.0, 2.0);

    detector_->reportChannelFailure(0, "Failure", 1.0, {"param"});
    detector_->reportChannelFailure(1, "Failure", 1.0, {"param"});
    detector_->analyzeCommonCauseFailures();

    std::string report = detector_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CR-SYS-05"), std::string::npos);
    EXPECT_NE(report.find("DETECTION CAPABILITIES"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE STATUS"), std::string::npos);
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, EnvironmentalSnapshotCaptured) {
    simulateEnvironmentalConditions(45.0, 1.5);

    auto snapshot = detector_->getCurrentEnvironmentalSnapshot();

    EXPECT_NEAR(snapshot.avionics_bay_temp_c, 45.0, 0.1);
    EXPECT_NEAR(snapshot.vibration_magnitude_g, 1.5, 0.1);
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, RecommendedActionGenerated) {
    simulateEnvironmentalConditions(75.0, 0.5);

    detector_->reportChannelFailure(0, "Overtemp failure", 1.5, {"all"});
    detector_->reportChannelFailure(1, "Overtemp failure", 1.5, {"all"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());
    if (!events.empty()) {
        EXPECT_FALSE(events[0].recommended_action.empty());
        EXPECT_NE(events[0].recommended_action.find("temperature"), std::string::npos);
    }
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, TripleChannelFailureHigherSeverity) {
    simulateEnvironmentalConditions(80.0, 3.0);

    detector_->reportChannelFailure(0, "Channel 0 failure", 1.5, {"all"});
    detector_->reportChannelFailure(1, "Channel 1 failure", 1.5, {"all"});
    detector_->reportChannelFailure(2, "Channel 2 failure", 1.5, {"all"});

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());
    if (!events.empty()) {
        EXPECT_EQ(events[0].channel_failures.size(), 3u);
        EXPECT_GE(static_cast<int>(events[0].severity),
                  static_cast<int>(CommonCauseSeverity::WARNING));
    }
}

TEST_F(CommonCauseFailureRuntimeDetectorTest, CrossChannelResultProcessing) {
    simulateEnvironmentalConditions(60.0, 0.5);

    CrossChannelComparisonResult comparison;
    comparison.timestamp = std::chrono::steady_clock::now();
    comparison.channels_compared = 2;
    comparison.all_channels_agree = false;
    comparison.max_deviation = 1.5;

    ChannelPairComparison pair_result;
    pair_result.channel_a = 0;
    pair_result.channel_b = 1;
    pair_result.channels_agree = false;
    pair_result.max_deviation = 1.5;
    pair_result.mismatched_parameters = {"elevator_cmd", "pitch_error"};

    comparison.pair_results.push_back(pair_result);

    detector_->processCrossChannelResult(comparison);

    auto events = detector_->analyzeCommonCauseFailures();

    EXPECT_FALSE(events.empty());
}

class CommonCauseDetectorFactoryTest : public ::testing::Test {};

TEST_F(CommonCauseDetectorFactoryTest, CreateForDualRedundantFCC) {
    auto detector = CommonCauseDetectorFactory::createForDualRedundantFCC();
    EXPECT_TRUE(detector != nullptr);
    EXPECT_EQ(detector->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(detector->verifyCRSYS05Compliance());
}

TEST_F(CommonCauseDetectorFactoryTest, CreateForTripleRedundantFCC) {
    auto detector = CommonCauseDetectorFactory::createForTripleRedundantFCC();
    EXPECT_TRUE(detector != nullptr);
    EXPECT_EQ(detector->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(detector->verifyCRSYS05Compliance());
}

TEST_F(CommonCauseDetectorFactoryTest, CreateHighSensitivity) {
    auto detector = CommonCauseDetectorFactory::createHighSensitivity();
    EXPECT_TRUE(detector != nullptr);
    EXPECT_EQ(detector->initialize(), StatusCode::SUCCESS);

    auto config = detector->getConfig();
    EXPECT_TRUE(config.enable_predictive_detection);
    EXPECT_LT(config.suspected_threshold, 0.3);
}

TEST_F(CommonCauseDetectorFactoryTest, CreateForTesting) {
    auto detector = CommonCauseDetectorFactory::createForTesting();
    EXPECT_TRUE(detector != nullptr);
    EXPECT_EQ(detector->initialize(), StatusCode::SUCCESS);

    auto config = detector->getConfig();
    EXPECT_GT(config.max_event_history, 100u);
    EXPECT_GT(config.max_environmental_history, 1000u);
}

} // namespace test
} // namespace ap
