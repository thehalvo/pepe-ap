#include "aircraft_configuration.h"
#include "fep_flight_data_logger.h"
#include "flight_data_recorder_interface.h"
#include "sps_flight_data_recorder_integration.h"
#include "stall_protection.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <cmath>
#include <future>
#include <limits>
#include <memory>

namespace ap {
namespace test {

TEST(SPSFlightDataRecorderTest, SlowRecorderCannotBlockProtectionOrOverwritePendingSamples) {
    RecordProperty("requirements", "CR-PT-01 CR-PT-05 DR-SP-03");
    using namespace std::chrono_literals;
    class SlowRecorder final : public StandardFlightDataRecorderInterface {
    public:
        StatusCode recordParameters(const std::map<uint16_t, double>&, const TimePoint& stamp) override {
            if (samples.empty()) {
                entered.set_value();
                if (resume.get_future().wait_for(1s) != std::future_status::ready) {
                    return StatusCode::ERROR_TIMEOUT;
                }
            }
            samples.push_back(stamp);
            return StatusCode::OK;
        }
        std::promise<void> entered;
        std::promise<void> resume;
        std::vector<TimePoint> samples;
    } recorder;

    ASSERT_EQ(recorder.initialize({}), StatusCode::OK);
    SPSFDRConfig config;
    config.background_recording = true;
    SPSFlightDataRecorderIntegration integration;
    ASSERT_EQ(integration.initialize(&recorder, config), StatusCode::OK);
    auto state = TestUtils::createTestAircraftState();
    SPSTelemetrySnapshot snapshot;
    snapshot.state = StallProtectionState::NORMAL;
    const auto first = std::chrono::steady_clock::now() - 2s;
    snapshot.timestamp = state.timestamp = first;
    ASSERT_EQ(integration.submitTelemetry(snapshot, state), StatusCode::OK);
    ASSERT_EQ(recorder.entered.get_future().wait_for(500ms), std::future_status::ready);
    for (int index = 1; index < 64; ++index) {
        snapshot.timestamp = state.timestamp = first + index * 20ms;
        EXPECT_EQ(integration.submitTelemetry(snapshot, state), StatusCode::OK);
    }
    EXPECT_EQ(integration.submitTelemetry(snapshot, state), StatusCode::ERROR_QUEUE_FULL);
    EXPECT_FALSE(integration.isOperational());
    recorder.resume.set_value();
    EXPECT_EQ(integration.shutdown(), StatusCode::ERROR_QUEUE_FULL);
    ASSERT_EQ(recorder.samples.size(), 64U);
    for (int index = 0; index < 64; ++index) {
        EXPECT_EQ(recorder.samples[index], first + index * 20ms);
    }
    EXPECT_EQ(integration.getMetrics().snapshots_recorded, 64U);
    EXPECT_EQ(integration.getMetrics().recording_errors, 1U);
    EXPECT_EQ(integration.submitTelemetry(snapshot, state), StatusCode::NOT_INITIALIZED);
}

TEST(SPSFlightDataRecorderStartupTest, SharesRecorderWithFEPAndRecordsTelemetry) {
    auto recorder = std::make_shared<StandardFlightDataRecorderInterface>();
    ASSERT_EQ(recorder->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);

    FEPFlightDataLogger fep_logger(recorder);
    ASSERT_EQ(fep_logger.initialize(), StatusCode::SUCCESS);

    StandardSPS sps(TestUtils::createTestAircraftConfiguration(), nullptr);
    ASSERT_EQ(sps.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sps.initializeFDRIntegration(recorder.get()), StatusCode::SUCCESS);
    ASSERT_TRUE(sps.isFDRRecordingActive());
    EXPECT_GT(SPSFDRParameters::SPS_STATE,
              FEPFDRParameters::FEP_AIRCRAFT_LOAD_FACTOR);

    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 2.0;
    state.attitude.pitch = 2.5;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 45.0;
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;

    ASSERT_EQ(sps.update(state), StatusCode::SUCCESS);
    EXPECT_EQ(sps.getFDRMetrics().snapshots_recorded, 1);
    EXPECT_GT(recorder->getPerformanceMetrics().parameters_recorded, 0);
}

TEST(SPSFlightDataRecorderTest, MissingAoARetainsValidTelemetry) {
    RecordProperty("requirements", "DR-SP-03 DR-SP-04 FR-SP-02");
    auto recorder = std::make_shared<StandardFlightDataRecorderInterface>();
    ASSERT_EQ(recorder->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);

    StandardSPS sps(TestUtils::createTestAircraftConfiguration(), nullptr);
    ASSERT_EQ(sps.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sps.initializeFDRIntegration(recorder.get()), StatusCode::SUCCESS);

    AircraftState state = TestUtils::createTestAircraftState();
    state.angle_of_attack = std::numeric_limits<double>::quiet_NaN();
    state.aoa_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(sps.getFDRIntegration()->recordTelemetry(&sps, state), StatusCode::SUCCESS);

    const SPSTelemetrySnapshot snapshot = sps.getFDRIntegration()->getLastSnapshot();
    EXPECT_TRUE(std::isnan(snapshot.current_aoa_deg));
    EXPECT_TRUE(std::isnan(snapshot.stall_aoa_deg));
    EXPECT_TRUE(std::isnan(snapshot.aoa_reduction_rate_deg_per_sec));
    EXPECT_GT(recorder->getPerformanceMetrics().parameters_recorded, 0u);
    ASSERT_EQ(sps.getFDRIntegration()->shutdown(), StatusCode::SUCCESS);
}

TEST(SPSFlightDataRecorderTest, ActivationEdgesRetainLatencyWithoutRepeatedEvents) {
    RecordProperty("requirements", "DR-SP-03 PR-SP-03");
    auto recorder = std::make_shared<StandardFlightDataRecorderInterface>();
    ASSERT_EQ(recorder->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);

    auto integration = createSPSFlightDataRecorderIntegration();
    ASSERT_EQ(integration->initialize(recorder.get()), StatusCode::SUCCESS);

    AircraftState state = TestUtils::createTestAircraftState();
    SPSTelemetrySnapshot snapshot;
    snapshot.timestamp = std::chrono::steady_clock::now();
    snapshot.state = StallProtectionState::STALL_PROTECTION;
    snapshot.aoa_margin_deg = -1.0;
    snapshot.current_aoa_deg = 16.0;
    snapshot.stall_aoa_deg = 15.0;
    snapshot.airspeed_kts = 120.0;
    snapshot.stick_pusher_active = true;
    snapshot.stick_pusher_force = 0.8;
    snapshot.pusher_activation_latency_ms = 375.0;

    ASSERT_EQ(integration->recordTelemetry(snapshot, state), StatusCode::SUCCESS);
    ASSERT_EQ(integration->recordTelemetry(snapshot, state), StatusCode::SUCCESS);
    EXPECT_EQ(integration->getMetrics().stick_pusher_activations, 1u);
    EXPECT_DOUBLE_EQ(integration->getLastSnapshot().pusher_activation_latency_ms, 375.0);

    snapshot.state = StallProtectionState::NORMAL;
    snapshot.stick_pusher_active = false;
    snapshot.pusher_activation_latency_ms = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(integration->recordTelemetry(snapshot, state), StatusCode::SUCCESS);
    snapshot.state = StallProtectionState::STALL_PROTECTION;
    snapshot.stick_pusher_active = true;
    snapshot.pusher_activation_latency_ms = 420.0;
    ASSERT_EQ(integration->recordTelemetry(snapshot, state), StatusCode::SUCCESS);
    EXPECT_EQ(integration->getMetrics().stick_pusher_activations, 2u);
    EXPECT_DOUBLE_EQ(integration->getLastSnapshot().pusher_activation_latency_ms, 420.0);
    ASSERT_EQ(integration->shutdown(), StatusCode::SUCCESS);
}

}
}
