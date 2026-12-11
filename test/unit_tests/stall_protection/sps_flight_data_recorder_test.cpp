#include "aircraft_configuration.h"
#include "fep_flight_data_logger.h"
#include "flight_data_recorder_interface.h"
#include "sps_flight_data_recorder_integration.h"
#include "stall_protection.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <memory>

namespace ap {
namespace test {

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

}
}
