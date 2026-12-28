/**
 * @file aoa_sensor_voting_test.cpp
 * @brief Unit tests for AoA sensor voting and cross-check per DO-178C
 *
 * This test file validates the triplex AoA sensor voting implementation
 * for redundant AoA sensing in the Stall Protection System.
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-01]: Tests shall induce near-stall flight conditions and verify timely
 *              warnings and stick pusher behavior
 * - [VR-SIF-02]: Decision coverage for sensor-interface modules shall verify all
 *               error-handling and fallback paths
 *
 * Safety Requirements Verified:
 * - [SR-SP-05]: System shall implement redundant AoA sensing for stall detection
 * - [SR-SIF-06]: System shall implement sensor voting logic for redundant sensor inputs
 * - [SR-SIF-07]: System shall detect and annunciate sensor failures to flight crew
 *
 * Functional Requirements Verified:
 * - [FR-SIF-06]: System shall flag invalid or spurious sensor data
 * - [FR-SIF-07]: System shall trigger fallback data sources or pilot alerts
 */

#include <gtest/gtest.h>
#include "stall_protection.h"
#include "test_helpers.h"
#include <cmath>
#include <chrono>

namespace ap {
namespace test {

class AoASensorVotingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard aircraft configuration
        config_ = createTestAircraftConfig();

        // Create SPS instance
        sps_ = std::make_unique<StandardSPS>(config_, nullptr);
        sps_->initialize();
    }

    /**
     * @brief Create aircraft state with specified triplex AoA sensor values
     */
    AircraftState createStateWithTriplexAoA(double primary, double secondary, double tertiary,
                                             bool primary_valid = true, bool secondary_valid = true,
                                             bool tertiary_valid = true) {
        AircraftState state = createDefaultAircraftState();
        state.timestamp = std::chrono::steady_clock::now();
        state.airspeed = 150.0;
        state.altitude = 5000.0;
        state.angle_of_attack = primary;  // Default to primary

        // Set triplex sensor values
        state.sensor_status.aoa_primary_deg = primary;
        state.sensor_status.aoa_secondary_deg = secondary;
        state.sensor_status.aoa_tertiary_deg = tertiary;

        // Set validity flags
        state.sensor_status.aoa_primary_valid = primary_valid;
        state.sensor_status.aoa_secondary_valid = secondary_valid;
        state.sensor_status.aoa_tertiary_valid = tertiary_valid;
        state.sensor_status.aoa_primary_reading_available = primary_valid;
        state.sensor_status.aoa_secondary_reading_available = secondary_valid;
        state.sensor_status.aoa_tertiary_reading_available = tertiary_valid;
        state.sensor_status.aoa_primary_timestamp = state.timestamp;
        state.sensor_status.aoa_secondary_timestamp = state.timestamp;
        state.sensor_status.aoa_tertiary_timestamp = state.timestamp;
        state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
        state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
        state.sensor_status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";

        // Set quality factors
        state.sensor_status.aoa_primary_quality = primary_valid ? 1.0 : 0.0;
        state.sensor_status.aoa_secondary_quality = secondary_valid ? 1.0 : 0.0;
        state.sensor_status.aoa_tertiary_quality = tertiary_valid ? 1.0 : 0.0;

        // Update aggregate status
        state.sensor_status.updateAggregateStatus();

        return state;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardSPS> sps_;
};

// SR-SP-05: Test that voting uses all three sensors when all are valid
TEST_F(AoASensorVotingTest, VotingUsesAllThreeSensorsWhenValid) {
    // All sensors agree on 8 degrees AoA
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_TRUE(result.voting_valid);
    EXPECT_EQ(result.valid_sensor_count, 3);
    EXPECT_TRUE(result.primary_contributed);
    EXPECT_TRUE(result.secondary_contributed);
    EXPECT_TRUE(result.tertiary_contributed);
    EXPECT_TRUE(result.sensors_in_agreement);
    EXPECT_NEAR(result.voted_aoa_deg, 8.0, 0.1);
    EXPECT_GE(result.confidence, 0.8);
}

// SR-SP-05: Test voting with two sensors (duplex mode)
TEST_F(AoASensorVotingTest, VotingWithTwoSensors) {
    // Primary and secondary valid, tertiary invalid
    AircraftState state = createStateWithTriplexAoA(10.0, 10.0, 0.0,
                                                     true, true, false);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_TRUE(result.voting_valid);
    EXPECT_EQ(result.valid_sensor_count, 2);
    EXPECT_TRUE(result.degraded_mode);  // Less than full triplex
    EXPECT_TRUE(result.primary_contributed);
    EXPECT_TRUE(result.secondary_contributed);
    EXPECT_FALSE(result.tertiary_contributed);
    EXPECT_NEAR(result.voted_aoa_deg, 10.0, 0.1);
}

TEST_F(AoASensorVotingTest, NamedProbesWithoutReadingsDoNotEstablishAVote) {
    AircraftState state = createStateWithTriplexAoA(8.0, 9.0, 10.0);
    state.sensor_status.aoa_primary_reading_available = false;
    state.sensor_status.aoa_secondary_reading_available = false;
    state.sensor_status.aoa_tertiary_reading_available = false;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const AoASensorVotingResult result = sps_->getAoASensorVotingResult();
    EXPECT_FALSE(result.voting_valid);
    EXPECT_EQ(result.valid_sensor_count, 0);
    EXPECT_EQ(result.agreeing_sensor_count, 0);
    EXPECT_FALSE(result.primary_contributed);
    EXPECT_FALSE(result.secondary_contributed);
    EXPECT_FALSE(result.tertiary_contributed);
    EXPECT_TRUE(result.degraded_mode);
    EXPECT_TRUE(std::isnan(sps_->getVotedAoA()));
}

// SR-SP-05: Test voting with single sensor (simplex fallback)
TEST_F(AoASensorVotingTest, FallbackToSingleSensor) {
    // Only primary valid
    AircraftState state = createStateWithTriplexAoA(12.0, 0.0, 0.0,
                                                     true, false, false);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    // With default config requiring 2 sensors, voting should still work but with low confidence
    EXPECT_EQ(result.valid_sensor_count, 1);
    EXPECT_TRUE(result.degraded_mode);
    EXPECT_LT(result.confidence, 0.7);  // Reduced confidence for single sensor
}

// SR-SIF-06: Test sensor disagreement detection
TEST_F(AoASensorVotingTest, DetectsSensorDisagreement) {
    // Significant disagreement between sensors (5 degrees)
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 13.0);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_FALSE(result.sensors_in_agreement);
    EXPECT_TRUE(result.fault_detected);
    EXPECT_GT(result.max_disagreement_deg, 2.0);  // Above threshold
    EXPECT_FALSE(result.fault_description.empty());
}

// SR-SIF-06: Test that sensors within threshold are considered in agreement
TEST_F(AoASensorVotingTest, SensorsWithinThresholdAreInAgreement) {
    // Small disagreement (within typical 2 degree threshold)
    AircraftState state = createStateWithTriplexAoA(8.0, 8.5, 8.3);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_TRUE(result.sensors_in_agreement);
    EXPECT_FALSE(result.fault_detected);
}

// SR-SP-05: Test conservative voting near stall condition
TEST_F(AoASensorVotingTest, ConservativeVotingNearStall) {
    // Near stall: highest AoA sensor should be selected
    // Stall AoA is typically around 14 degrees for test config
    AircraftState state = createStateWithTriplexAoA(11.0, 12.0, 11.5);

    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_TRUE(result.voting_valid);
    // Near stall, should use most conservative (highest) value
    // The aoaVoting implementation selects max AoA near stall
    EXPECT_GE(result.voted_aoa_deg, 11.0);
}

// SR-SP-05: Test that voted AoA is used for stall margin calculation
TEST_F(AoASensorVotingTest, VotedAoAUsedForStallMargin) {
    // Set up sensors with known values
    AircraftState state = createStateWithTriplexAoA(10.0, 10.0, 10.0);
    state.angle_of_attack = 9.0;  // Single sensor value differs

    sps_->update(state);

    // The voted value should be used (10.0 degrees)
    double voted_aoa = sps_->getVotedAoA();
    EXPECT_NEAR(voted_aoa, 10.0, 0.1);
}

TEST_F(AoASensorVotingTest, GetVotedAoARemainsInvalidWithoutPhysicalVote) {
    // All sensors invalid
    AircraftState state = createStateWithTriplexAoA(0.0, 0.0, 0.0,
                                                     false, false, false);
    state.angle_of_attack = 8.0;  // Fallback value

    sps_->update(state);

    EXPECT_TRUE(std::isnan(sps_->getVotedAoA()));
}

TEST_F(AoASensorVotingTest, ConfiguredThreeSensorQuorumRejectsATwoSensorAgreement) {
    sps_->configureAoASensorVoting(2.0, 3, true);
    AircraftState state = createStateWithTriplexAoA(9.0, 9.5, 15.0);

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const AoASensorVotingResult result = sps_->getAoASensorVotingResult();
    EXPECT_FALSE(result.voting_valid);
    EXPECT_FALSE(result.sensors_in_agreement);
    EXPECT_EQ(result.valid_sensor_count, 3);
    EXPECT_EQ(result.agreeing_sensor_count, 2);
    EXPECT_DOUBLE_EQ(result.minimum_agreeing_aoa_deg, 9.0);
    EXPECT_FALSE(sps_->hasSensorRedundancy());
    EXPECT_TRUE(std::isnan(sps_->getVotedAoA()));
}

TEST_F(AoASensorVotingTest, FusionContractCannotBeBypassedByALowerVotingMinimum) {
    RecordProperty("requirements", "SR-SP-05 SR-SP-07");
    auto contract = sps_->getSensorFusionContract();
    contract.min_aoa_sensors_required = 3;
    ASSERT_EQ(sps_->updateSensorFusionContract(contract), StatusCode::OK);
    sps_->configureAoASensorVoting(2.0, 2, true);
    ASSERT_EQ(sps_->update(createStateWithTriplexAoA(16.0, 16.5, 9.0)), StatusCode::OK);
    EXPECT_FALSE(sps_->getAoASensorVotingResult().voting_valid);
    EXPECT_FALSE(sps_->hasSensorRedundancy());
    EXPECT_FALSE(sps_->getStickPusherStatus().active);
    ASSERT_EQ(sps_->update(createStateWithTriplexAoA(16.0, 16.5, 16.1)), StatusCode::OK);
    EXPECT_TRUE(sps_->getAoASensorVotingResult().voting_valid);
    EXPECT_TRUE(sps_->hasSensorRedundancy());
}

TEST_F(AoASensorVotingTest, NearStallVotingRejectsAnAmbiguousAgreementChain) {
    sps_->configureAoASensorVoting(2.0, 2, true);
    AircraftState state = createStateWithTriplexAoA(12.0, 14.0, 16.0);
    state.angle_of_attack = 12.0;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const AoASensorVotingResult result = sps_->getAoASensorVotingResult();
    EXPECT_FALSE(result.voting_valid);
    EXPECT_FALSE(result.sensors_in_agreement);
    EXPECT_EQ(result.valid_sensor_count, 3);
    EXPECT_EQ(result.agreeing_sensor_count, 0);
    EXPECT_TRUE(std::isnan(result.minimum_agreeing_aoa_deg));
    EXPECT_TRUE(std::isnan(sps_->getVotedAoA()));
}

TEST_F(AoASensorVotingTest, NearStallVotingUsesConfiguredAgreementTolerance) {
    sps_->configureAoASensorVoting(1.0, 2, true);
    AircraftState state = createStateWithTriplexAoA(12.0, 13.5, 14.5);
    state.angle_of_attack = 12.0;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const AoASensorVotingResult result = sps_->getAoASensorVotingResult();
    EXPECT_TRUE(result.voting_valid);
    EXPECT_FALSE(result.sensors_in_agreement);
    EXPECT_EQ(result.agreeing_sensor_count, 2);
    EXPECT_FALSE(result.primary_contributed);
    EXPECT_TRUE(result.secondary_contributed);
    EXPECT_TRUE(result.tertiary_contributed);
    EXPECT_DOUBLE_EQ(result.minimum_agreeing_aoa_deg, 13.5);
    EXPECT_DOUBLE_EQ(result.voted_aoa_deg, 14.5);
}

// Test getAoASensorVotingConfidence
TEST_F(AoASensorVotingTest, GetConfidenceLevel) {
    // All sensors valid and agreeing
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);

    sps_->update(state);

    double confidence = sps_->getAoASensorVotingConfidence();
    EXPECT_GE(confidence, 0.8);  // High confidence with full triplex

    // Now test with degraded sensors
    state = createStateWithTriplexAoA(8.0, 0.0, 0.0, true, false, false);
    sps_->update(state);

    confidence = sps_->getAoASensorVotingConfidence();
    EXPECT_LT(confidence, 0.7);  // Lower confidence with single sensor
}

// Test areAoASensorsInAgreement
TEST_F(AoASensorVotingTest, CheckSensorsInAgreement) {
    // Sensors in agreement
    AircraftState state = createStateWithTriplexAoA(8.0, 8.2, 8.1);
    sps_->update(state);
    EXPECT_TRUE(sps_->areAoASensorsInAgreement());

    // Sensors in disagreement
    state = createStateWithTriplexAoA(8.0, 12.0, 8.0);
    sps_->update(state);
    EXPECT_FALSE(sps_->areAoASensorsInAgreement());
}

// Test isAoASensorDegradedMode
TEST_F(AoASensorVotingTest, CheckDegradedMode) {
    // Full triplex: not degraded
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);
    sps_->update(state);
    EXPECT_FALSE(sps_->isAoASensorDegradedMode());

    // Duplex: degraded
    state = createStateWithTriplexAoA(8.0, 8.0, 0.0, true, true, false);
    sps_->update(state);
    EXPECT_TRUE(sps_->isAoASensorDegradedMode());
}

// Test getValidAoASensorCount
TEST_F(AoASensorVotingTest, GetValidSensorCount) {
    // Three sensors
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);
    sps_->update(state);
    EXPECT_EQ(sps_->getValidAoASensorCount(), 3);

    // Two sensors
    state = createStateWithTriplexAoA(8.0, 8.0, 0.0, true, true, false);
    sps_->update(state);
    EXPECT_EQ(sps_->getValidAoASensorCount(), 2);

    // One sensor
    state = createStateWithTriplexAoA(8.0, 0.0, 0.0, true, false, false);
    sps_->update(state);
    EXPECT_EQ(sps_->getValidAoASensorCount(), 1);
}

// Test configureAoASensorVoting
TEST_F(AoASensorVotingTest, ConfigureVotingParameters) {
    // Configure with stricter threshold
    sps_->configureAoASensorVoting(1.0, 2, true);

    // Now test with sensors that would pass 2.0 threshold but fail 1.0
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 9.5);
    sps_->update(state);

    // Should detect disagreement with stricter threshold
    EXPECT_FALSE(sps_->areAoASensorsInAgreement());
}

// Test voting result timing information
TEST_F(AoASensorVotingTest, VotingTimingInformation) {
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);
    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    // Voting should complete quickly (under 1ms)
    EXPECT_LT(result.voting_duration_us, 1000.0);
}

// SR-SIF-07: Test that rejected sensor is identified
TEST_F(AoASensorVotingTest, IdentifiesRejectedSensor) {
    // Tertiary sensor is outlier
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 14.0);
    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    EXPECT_FALSE(result.rejected_sensor.empty());
    // The outlier (tertiary) should be identified
    EXPECT_EQ(result.rejected_sensor, state.sensor_status.aoa_tertiary_sensor_id);
}

// Test voting algorithm selection
TEST_F(AoASensorVotingTest, VotingAlgorithmSelection) {
    AircraftState state = createStateWithTriplexAoA(8.0, 8.0, 8.0);
    sps_->update(state);

    AoASensorVotingResult result = sps_->getAoASensorVotingResult();

    // With triplex and agreement, should use appropriate algorithm
    // (either median select or 2oo3 voting)
    EXPECT_TRUE(result.algorithm_used == VotingAlgorithm::MEDIAN_SELECT ||
                result.algorithm_used == VotingAlgorithm::MAJORITY_VOTE ||
                result.algorithm_used == VotingAlgorithm::ANALYTICAL_REDUNDANCY);
}

// Test stall protection state with voted AoA
TEST_F(AoASensorVotingTest, StallProtectionUsesVotedAoA) {
    // Set AoA sensors to approach stall
    // Stall AoA is around 14 degrees, warning margin around 3 degrees
    AircraftState state = createStateWithTriplexAoA(12.0, 12.0, 12.0);
    state.angle_of_attack = 10.0;  // Single sensor shows lower value

    sps_->update(state);

    // Protection should use voted value (12.0) not single sensor (10.0)
    StallProtectionState protection_state = sps_->getState();

    // At 12 degrees (within warning margin of 14), should be in warning/approaching
    EXPECT_GE(static_cast<int>(protection_state),
              static_cast<int>(StallProtectionState::APPROACHING_STALL));
}

// Test rapid sensor updates maintain voting stability
TEST_F(AoASensorVotingTest, VotingStabilityUnderRapidUpdates) {
    // Simulate rapid updates with slight sensor variations
    double voted_values[10];

    for (int i = 0; i < 10; ++i) {
        double noise = (i % 2 == 0) ? 0.1 : -0.1;
        AircraftState state = createStateWithTriplexAoA(
            8.0 + noise, 8.0 - noise, 8.0 + noise * 0.5);
        sps_->update(state);
        voted_values[i] = sps_->getVotedAoA();
    }

    // All voted values should be close to 8.0 despite noise
    for (int i = 0; i < 10; ++i) {
        EXPECT_NEAR(voted_values[i], 8.0, 0.3);
    }
}

} // namespace test
} // namespace ap
