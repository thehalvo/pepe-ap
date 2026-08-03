#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../../include/sensors/frozen_pitot_fallback_integration.h"
#include "../../../include/sensor_fallback_manager.h"
#include "../../../include/sensor_frozen_pitot_alert_handler.h"
#include <memory>
#include <thread>
#include <chrono>

namespace autopilot {
namespace sensors {
namespace test {

class FrozenPitotFallbackIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        fallback_manager_ = std::make_shared<ap::SensorFallbackManager>();
        fallback_manager_->initialize();

        alert_handler_ = std::make_shared<FrozenPitotAlertHandler>();

        integration_ = std::make_unique<FrozenPitotFallbackIntegration>();
    }

    void TearDown() override {
        integration_.reset();
        alert_handler_.reset();
        fallback_manager_.reset();
    }

    FrozenPitotDetector::DetectionResult createDetectionResult(
        FrozenPitotDetector::DetectionStatus status,
        float confidence = 0.85f,
        uint8_t probe_id = 0) {

        FrozenPitotDetector::DetectionResult result;
        result.status = status;
        result.indicators.confidence_score = confidence;
        result.affected_probe_id = probe_id;
        result.detection_time = std::chrono::steady_clock::now();
        result.time_to_detect_ms = 50.0f;
        return result;
    }

    AirDataMeasurements createAirData(float ias_kts = 250.0f, float altitude_ft = 35000.0f) {
        AirDataMeasurements air_data;
        air_data.indicated_airspeed_kts = ias_kts;
        air_data.calibrated_airspeed_kts = ias_kts + 2.0f;
        air_data.true_airspeed_kts = ias_kts * 1.4f;
        air_data.pressure_altitude_ft = altitude_ft;
        air_data.data_valid = true;
        return air_data;
    }

    ap::AircraftState createAircraftState() {
        ap::AircraftState state;
        state.altitude = 35000.0f;
        state.airspeed = 250.0f;
        state.attitude.pitch = 2.0f;
        state.attitude.roll = 0.0f;
        return state;
    }

    void configureFallbackForAirspeed() {
        ap::SensorFallbackManager::FallbackConfig config;
        config.sensor_type = "airspeed";
        config.primary_sensor_ids = {"pitot_primary"};
        config.fallback_sensor_ids = {"pitot_secondary", "pitot_tertiary"};
        config.enable_analytical_model = true;
        config.enable_last_known_good = true;
        config.max_frozen_duration_ms = 5000.0;
        config.analytical_model_confidence = 0.7;
        config.default_safe_value = 200.0;
        config.default_safe_value_description = "Conservative cruise speed";

        fallback_manager_->configureFallback(config);
    }

    std::shared_ptr<ap::SensorFallbackManager> fallback_manager_;
    std::shared_ptr<FrozenPitotAlertHandler> alert_handler_;
    std::unique_ptr<FrozenPitotFallbackIntegration> integration_;
};

TEST_F(FrozenPitotFallbackIntegrationTest, InitializationSuccess) {
    auto status = integration_->initialize(fallback_manager_, alert_handler_);
    EXPECT_EQ(status, ap::StatusCode::OK);

    auto compliance_status = integration_->getComplianceStatus();
    EXPECT_TRUE(compliance_status.integration_active);
    EXPECT_TRUE(compliance_status.fallback_manager_connected);
    EXPECT_TRUE(compliance_status.alert_handler_connected);
}

TEST_F(FrozenPitotFallbackIntegrationTest, InitializationFailsWithoutFallbackManager) {
    auto status = integration_->initialize(nullptr, alert_handler_);
    EXPECT_EQ(status, ap::StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(FrozenPitotFallbackIntegrationTest, InitializationFailsWithoutAlertHandler) {
    auto status = integration_->initialize(fallback_manager_, nullptr);
    EXPECT_EQ(status, ap::StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(FrozenPitotFallbackIntegrationTest, NormalStatusDoesNotActivateFallback) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::NORMAL);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    bool activated = integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    EXPECT_FALSE(activated);
    EXPECT_FALSE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, SuspectedStatusDoesNotActivateFallbackWithDefaultThreshold) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::SUSPECTED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    for (int i = 0; i < 5; i++) {
        bool activated = integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
        EXPECT_FALSE(activated);
    }
    EXPECT_FALSE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, ConfirmedStatusActivatesFallback) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.7f;
    thresholds.consecutive_detections_required = 2;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED, 0.85f);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    bool activated = integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    EXPECT_TRUE(activated);
    EXPECT_TRUE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, CriticalStatusActivatesFallbackImmediately) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.7f;
    thresholds.consecutive_detections_required = 2;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CRITICAL, 0.95f);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    bool activated = integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    EXPECT_TRUE(activated);
    EXPECT_TRUE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, LowConfidenceDoesNotActivateFallback) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.8f;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED, 0.5f);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    bool activated = integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    EXPECT_FALSE(activated);
    EXPECT_FALSE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, ConsecutiveDetectionsRequired) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.7f;
    thresholds.consecutive_detections_required = 3;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    EXPECT_FALSE(integration_->processFrozenPitotDetection(detection, air_data, aircraft_state));
    EXPECT_FALSE(integration_->processFrozenPitotDetection(detection, air_data, aircraft_state));
    EXPECT_TRUE(integration_->processFrozenPitotDetection(detection, air_data, aircraft_state));
    EXPECT_TRUE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, FallbackActivationCallbackInvoked) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.7f;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    bool callback_invoked = false;
    FrozenPitotFallbackIntegration::FallbackActivationRecord received_record;

    integration_->registerFallbackActivationCallback(
        [&callback_invoked, &received_record](const FrozenPitotFallbackIntegration::FallbackActivationRecord& record) {
            callback_invoked = true;
            received_record = record;
        });

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED, 0.9f);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_record.trigger_status, FrozenPitotDetector::DetectionStatus::CONFIRMED);
    EXPECT_NEAR(received_record.detection_confidence, 0.9f, 0.01f);
}

TEST_F(FrozenPitotFallbackIntegrationTest, ActivationHistoryRecorded) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    auto history = integration_->getActivationHistory(10);
    EXPECT_EQ(history.size(), 1);
    EXPECT_EQ(history[0].trigger_status, FrozenPitotDetector::DetectionStatus::CONFIRMED);
}

TEST_F(FrozenPitotFallbackIntegrationTest, ComplianceReportGeneration) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    std::string report = integration_->generateComplianceReport();

    EXPECT_TRUE(report.find("FR-SIF-06/FR-SIF-07") != std::string::npos);
    EXPECT_TRUE(report.find("Total Activations: 1") != std::string::npos);
    EXPECT_TRUE(report.find("Compliance Rate") != std::string::npos);
}

TEST_F(FrozenPitotFallbackIntegrationTest, ForceRecoveryFromFallback) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.consecutive_detections_required = 1;
    thresholds.minimum_fallback_duration = std::chrono::milliseconds(0);
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    EXPECT_TRUE(integration_->isFallbackActive());

    bool recovered = integration_->forceRecoveryFromFallback("Pilot commanded recovery");
    EXPECT_TRUE(recovered);
    EXPECT_FALSE(integration_->isFallbackActive());
}

TEST_F(FrozenPitotFallbackIntegrationTest, ResetClearsState) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);
    EXPECT_TRUE(integration_->isFallbackActive());

    integration_->reset();

    EXPECT_FALSE(integration_->isFallbackActive());
    auto history = integration_->getActivationHistory(10);
    EXPECT_EQ(history.size(), 0);
}

TEST_F(FrozenPitotFallbackIntegrationTest, FallbackSourcePrioritySelection) {
    integration_->initialize(fallback_manager_, alert_handler_);
    configureFallbackForAirspeed();

    std::vector<FrozenPitotFallbackIntegration::FallbackSourcePriority> priorities;
    priorities.push_back({
        "pitot_secondary",
        FormalDataSourceSwitching::SourcePriority::SECONDARY,
        0.95,
        true,
        "Secondary pitot probe"
    });
    priorities.push_back({
        "analytical_model",
        FormalDataSourceSwitching::SourcePriority::ANALYTICAL,
        0.70,
        true,
        "Analytical estimation"
    });

    integration_->configureFallbackPriorities(priorities);

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.consecutive_detections_required = 1;
    integration_->configureFallbackThresholds(thresholds);

    auto detection = createDetectionResult(FrozenPitotDetector::DetectionStatus::CONFIRMED);
    auto air_data = createAirData();
    auto aircraft_state = createAircraftState();

    integration_->processFrozenPitotDetection(detection, air_data, aircraft_state);

    std::string active_source = integration_->getActiveFallbackSource();
    EXPECT_EQ(active_source, "pitot_secondary");
}

TEST_F(FrozenPitotFallbackIntegrationTest, DALAFactoryCreation) {
    auto dal_a_integration = FrozenPitotFallbackIntegrationFactory::createDALA();
    ASSERT_NE(dal_a_integration, nullptr);

    auto status = dal_a_integration->initialize(fallback_manager_, alert_handler_);
    EXPECT_EQ(status, ap::StatusCode::OK);
}

TEST_F(FrozenPitotFallbackIntegrationTest, DALBFactoryCreation) {
    auto dal_b_integration = FrozenPitotFallbackIntegrationFactory::createDALB();
    ASSERT_NE(dal_b_integration, nullptr);

    auto status = dal_b_integration->initialize(fallback_manager_, alert_handler_);
    EXPECT_EQ(status, ap::StatusCode::OK);
}

TEST_F(FrozenPitotFallbackIntegrationTest, DefaultFallbackPriorities) {
    auto priorities = FrozenPitotFallbackIntegrationFactory::getDefaultFallbackPriorities();

    EXPECT_GE(priorities.size(), 4);
    EXPECT_EQ(priorities[0].source_id, "pitot_secondary");
    EXPECT_GT(priorities[0].quality_factor, priorities[priorities.size() - 1].quality_factor);
}

class SensorFallbackManagerFrozenPitotTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = std::make_unique<ap::SensorFallbackManager>();
        manager_->initialize();

        ap::SensorFallbackManager::FallbackConfig config;
        config.sensor_type = "airspeed";
        config.primary_sensor_ids = {"pitot_primary"};
        config.fallback_sensor_ids = {"pitot_secondary"};
        config.enable_analytical_model = true;
        config.enable_last_known_good = true;
        config.max_frozen_duration_ms = 5000.0;
        config.default_safe_value = 200.0;

        manager_->configureFallback(config);
    }

    std::unique_ptr<ap::SensorFallbackManager> manager_;
};

TEST_F(SensorFallbackManagerFrozenPitotTest, NotifyFrozenPitotDetected) {
    manager_->notifyFrozenPitotDetected("pitot_primary", 0.9);

    EXPECT_TRUE(manager_->isFrozenPitotFallbackActive("pitot_primary"));

    auto health = manager_->getSensorHealth("pitot_primary");
    EXPECT_EQ(health.current_failure_mode, ap::SensorFallbackManager::FailureMode::FROZEN_VALUE);
}

TEST_F(SensorFallbackManagerFrozenPitotTest, NotifyFrozenPitotRecovered) {
    manager_->notifyFrozenPitotDetected("pitot_primary", 0.9);
    EXPECT_TRUE(manager_->isFrozenPitotFallbackActive("pitot_primary"));

    manager_->notifyFrozenPitotRecovered("pitot_primary");
    EXPECT_FALSE(manager_->isFrozenPitotFallbackActive("pitot_primary"));
}

TEST_F(SensorFallbackManagerFrozenPitotTest, FrozenPitotStatisticsTracked) {
    manager_->notifyFrozenPitotDetected("pitot_primary", 0.85);

    auto stats = manager_->getStatistics();
    EXPECT_GE(stats.failures_by_mode[ap::SensorFallbackManager::FailureMode::FROZEN_VALUE], 1);
}

} // namespace test
} // namespace sensors
} // namespace autopilot
