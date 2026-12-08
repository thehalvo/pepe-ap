#include <gtest/gtest.h>

#include "stall_protection.h"
#include "test_helpers.h"

namespace ap {
namespace test {

TEST(StallAoAFallbackTest, RejectsAggregateFallbackWhenLegacySensorsDisagree) {
    auto sps = std::make_unique<StandardSPS>(createTestAircraftConfig(), nullptr);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);

    ISPSSensorFusionInterface* fusion = sps->getSensorFusionInterface();
    ASSERT_NE(fusion, nullptr);
    ASSERT_EQ(fusion->forceSensorSource(
                  "aoa",
                  SPSSensorSource::UNKNOWN,
                  "Exercise unavailable fusion selection"),
              StatusCode::OK);

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 150.0;
    state.angle_of_attack = 8.0;
    state.sensor_status.aoa_primary_deg = 8.0;
    state.sensor_status.aoa_secondary_deg = 12.0;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_primary_reading_available = true;
    state.sensor_status.aoa_secondary_reading_available = true;
    state.sensor_status.aoa_tertiary_reading_available = false;
    state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    state.sensor_status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    state.sensor_status.aoa_primary_quality = 1.0;
    state.sensor_status.aoa_secondary_quality = 1.0;
    state.sensor_status.aoa_tertiary_quality = 0.0;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.airspeed_secondary_valid = true;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(sps->update(state), StatusCode::OK);

    const AoASensorVotingResult voting = sps->getAoASensorVotingResult();
    EXPECT_FALSE(voting.voting_valid);
    EXPECT_FALSE(voting.sensors_in_agreement);
    EXPECT_LT(voting.confidence, 0.7);

    const SPSFusedSensorData fused = sps->getFusedSensorData();
    EXPECT_EQ(fused.aoa_source, SPSSensorSource::UNKNOWN);
    EXPECT_GT(sps->getAoAMargin(), 10.0);
    EXPECT_NE(sps->getState(), StallProtectionState::STALL_PROTECTION);
    EXPECT_NE(sps->getState(), StallProtectionState::STALLED);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
}

}  // namespace test
}  // namespace ap
