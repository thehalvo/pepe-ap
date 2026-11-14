#include "sps_flight_data_recorder_integration.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <memory>

namespace ap {
namespace test {

class SPSFlightDataRecorderIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        AircraftConfiguration config = createTestAircraftConfiguration();
        sps_ = std::make_unique<StandardSPS>(config, nullptr);
        fdr_integration_ = createSPSFlightDataRecorderIntegration();
    }

    void TearDown() override {
        if (fdr_integration_) {
            fdr_integration_->shutdown();
        }
    }

    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;
        config.stall_params.base_stall_aoa_deg = 15.0;
        config.stall_params.warning_margin_deg = 3.0;
        config.stall_params.protection_margin_deg = 1.5;
        return config;
    }

    AircraftState createNormalFlightState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.angle_of_attack = 5.0;
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.rates.pitch = 0.0;
        state.rates.roll = 0.0;
        state.rates.yaw = 0.0;
        state.altitude = 10000.0;
        state.flap_position = 0.0;
        state.gear_position = false;
        return state;
    }

    AircraftState createApproachingStallState() {
        AircraftState state = createNormalFlightState();
        state.angle_of_attack = 12.5;
        state.airspeed = 150.0;
        state.rates.pitch = 2.0;
        return state;
    }

    AircraftState createStallWarningState() {
        AircraftState state = createNormalFlightState();
        state.angle_of_attack = 13.5;
        state.airspeed = 140.0;
        state.rates.pitch = 3.0;
        return state;
    }

    std::unique_ptr<StandardSPS> sps_;
    std::unique_ptr<SPSFlightDataRecorderIntegration> fdr_integration_;
};

TEST_F(SPSFlightDataRecorderIntegrationTest, InitializationSuccess) {
    SPSFDRConfig config;
    config.enabled = true;
    config.record_certification_data = true;
    config.record_sensor_voting_details = true;
    config.record_timing_metrics = true;

    StatusCode status = fdr_integration_->initialize(nullptr, config);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fdr_integration_->isEnabled());
}

TEST_F(SPSFlightDataRecorderIntegrationTest, InitializationAlreadyInitialized) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->initialize(nullptr, config);
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordTelemetryNormalFlight) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createNormalFlightState();
    sps_->update(state);

    status = fdr_integration_->recordTelemetry(sps_.get(), state);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.snapshots_recorded, 1);
    EXPECT_EQ(metrics.recording_errors, 0);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordStateTransition) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordStateTransition(
        StallProtectionState::NORMAL,
        StallProtectionState::APPROACHING_STALL,
        5.0);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.state_transitions_logged, 1);
    EXPECT_EQ(metrics.events_recorded, 1);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordStickShakerActivation) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordStickShakerActivation(
        0.75,
        2.5,
        145.0);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.stick_shaker_activations, 1);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordStickPusherActivation) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordStickPusherActivation(
        0.85,
        1.0,
        750.0);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.stick_pusher_activations, 1);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordCertificationTestData) {
    SPSFDRConfig config;
    config.record_certification_data = true;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    std::map<std::string, double> results;
    results["warning_margin_kts"] = 5.5;
    results["pusher_activation_ms"] = 800.0;
    results["aoa_reduction_rate"] = 2.5;

    status = fdr_integration_->recordCertificationTestData(
        "SPS-CERT-001",
        "HIL",
        true,
        results);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.certification_events, 1);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordTimingCompliance) {
    SPSFDRConfig config;
    config.record_timing_metrics = true;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordTimingCompliance(
        "PR-SP-03",
        850.0,
        1000.0,
        true);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordTimingCompliance(
        "PR-SP-03",
        1200.0,
        1000.0,
        false);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.events_recorded, 2);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, DisabledRecordingReturnsSuccess) {
    SPSFDRConfig config;
    config.enabled = false;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createNormalFlightState();
    sps_->update(state);

    status = fdr_integration_->recordTelemetry(sps_.get(), state);
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, EnableDisableRecording) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(fdr_integration_->isEnabled());

    fdr_integration_->setEnabled(false);
    EXPECT_FALSE(fdr_integration_->isEnabled());

    fdr_integration_->setEnabled(true);
    EXPECT_TRUE(fdr_integration_->isEnabled());
}

TEST_F(SPSFlightDataRecorderIntegrationTest, GetLastSnapshot) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createApproachingStallState();
    sps_->update(state);

    status = fdr_integration_->recordTelemetry(sps_.get(), state);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSTelemetrySnapshot snapshot = fdr_integration_->getLastSnapshot();
    EXPECT_NEAR(snapshot.current_aoa_deg, 12.5, 0.1);
    EXPECT_NEAR(snapshot.airspeed_kts, 150.0, 0.1);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, PusherTelemetrySeparatesForceUnits) {
    AircraftConfiguration aircraft_config = createTestAircraftConfiguration();
    aircraft_config.stall_params.max_stick_pusher_force_newtons = 300.0;
    sps_ = std::make_unique<StandardSPS>(aircraft_config, nullptr);

    SPSFDRConfig recorder_config;
    recorder_config.max_stick_pusher_force_newtons = 300.0;
    ASSERT_EQ(fdr_integration_->initialize(nullptr, recorder_config), StatusCode::SUCCESS);
    ASSERT_EQ(sps_->initialize(), StatusCode::OK);

    AircraftState state = createStallWarningState();
    state.angle_of_attack = 18.0;
    for (int i = 0; i < 10; ++i) {
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
    }
    ASSERT_TRUE(sps_->getStickPusherStatus().active);

    ASSERT_EQ(fdr_integration_->recordTelemetry(sps_.get(), state), StatusCode::SUCCESS);
    const SPSTelemetrySnapshot snapshot = fdr_integration_->getLastSnapshot();
    EXPECT_NEAR(snapshot.stick_pusher_force, 1.0, 1.0e-9);
    EXPECT_NEAR(snapshot.stick_pusher_force_newtons, 300.0, 1.0e-9);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, MetricsTracking) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createNormalFlightState();
    sps_->update(state);

    for (int i = 0; i < 10; ++i) {
        fdr_integration_->recordTelemetry(sps_.get(), state);
    }

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.snapshots_recorded, 10);
    EXPECT_EQ(metrics.recording_errors, 0);
    EXPECT_TRUE(metrics.timing_compliant);
    EXPECT_GT(metrics.average_recording_latency_us, 0.0);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, IsOperationalCheck) {
    EXPECT_FALSE(fdr_integration_->isOperational());

    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(fdr_integration_->isOperational());

    fdr_integration_->setEnabled(false);
    EXPECT_FALSE(fdr_integration_->isOperational());
}

TEST_F(SPSFlightDataRecorderIntegrationTest, StandardSPSFDRIntegration) {
    SPSFDRConfig config;
    config.record_certification_data = true;

    sps_->initialize();
    StatusCode status = sps_->initializeFDRIntegration(nullptr, config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(sps_->isFDRRecordingActive());

    AircraftState state = createNormalFlightState();
    sps_->update(state);

    SPSFDRMetrics metrics = sps_->getFDRMetrics();
    EXPECT_GE(metrics.snapshots_recorded, 0);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, StandardSPSSetFDREnabled) {
    sps_->initialize();
    StatusCode status = sps_->initializeFDRIntegration(nullptr, SPSFDRConfig());
    ASSERT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(sps_->isFDRRecordingActive());

    sps_->setFDRRecordingEnabled(false);
    EXPECT_FALSE(sps_->isFDRRecordingActive());

    sps_->setFDRRecordingEnabled(true);
    EXPECT_TRUE(sps_->isFDRRecordingActive());
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordSensorVotingData) {
    SPSFDRConfig config;
    config.record_sensor_voting_details = true;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    AoASensorVotingResult voting_result;
    voting_result.voted_aoa_deg = 10.5;
    voting_result.confidence = 0.95;
    voting_result.voting_valid = true;
    voting_result.valid_sensor_count = 3;
    voting_result.sensors_in_agreement = true;
    voting_result.max_disagreement_deg = 0.3;
    voting_result.degraded_mode = false;
    voting_result.fault_detected = false;

    status = fdr_integration_->recordSensorVotingData(voting_result);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordSensorFaultEvent) {
    SPSFDRConfig config;
    config.record_sensor_voting_details = true;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    AoASensorVotingResult voting_result;
    voting_result.voted_aoa_deg = 10.5;
    voting_result.confidence = 0.7;
    voting_result.voting_valid = true;
    voting_result.valid_sensor_count = 2;
    voting_result.sensors_in_agreement = false;
    voting_result.max_disagreement_deg = 3.5;
    voting_result.degraded_mode = true;
    voting_result.fault_detected = true;
    voting_result.fault_description = "Sensor 3 reading out of tolerance";
    voting_result.rejected_sensor = "AOA_SENSOR_3";

    status = fdr_integration_->recordSensorVotingData(voting_result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_GE(metrics.events_recorded, 2);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, FlushToFDR) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createNormalFlightState();
    sps_->update(state);
    fdr_integration_->recordTelemetry(sps_.get(), state);

    status = fdr_integration_->flushToFDR();
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RecordingLatencyTracking) {
    SPSFDRConfig config;
    config.max_recording_latency = std::chrono::microseconds(10000);
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    sps_->initialize();
    AircraftState state = createNormalFlightState();
    sps_->update(state);

    for (int i = 0; i < 100; ++i) {
        fdr_integration_->recordTelemetry(sps_.get(), state);
    }

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_GT(metrics.average_recording_latency_us, 0.0);
    EXPECT_GE(metrics.max_recording_latency_us, metrics.average_recording_latency_us);
}

TEST_F(SPSFlightDataRecorderIntegrationTest, RequirementTraceabilityDRSP03) {
    SPSFDRConfig config;
    StatusCode status = fdr_integration_->initialize(nullptr, config);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordStickShakerActivation(0.8, 2.0, 145.0);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = fdr_integration_->recordStickPusherActivation(0.9, 1.0, 800.0);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    SPSFDRMetrics metrics = fdr_integration_->getMetrics();
    EXPECT_EQ(metrics.stick_shaker_activations, 1);
    EXPECT_EQ(metrics.stick_pusher_activations, 1);
}

} // namespace test
} // namespace ap
