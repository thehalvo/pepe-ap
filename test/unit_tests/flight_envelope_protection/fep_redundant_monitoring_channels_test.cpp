/**
 * @file fep_redundant_monitoring_channels_test.cpp
 * @brief Unit tests for FEP Redundant Monitoring Channels
 *
 * Tests verify SR-FEP-04 compliance: "The system shall implement redundant
 * monitoring paths for critical envelope parameters."
 *
 * @requirement [SR-FEP-04] Redundant monitoring paths for critical FEP parameters
 * @requirement [SR-FEP-06] Maintain protection with single sensor failures
 */

#include <gtest/gtest.h>
#include "fep_redundant_monitoring_channels.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <cmath>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class FEPRedundantMonitoringChannelsTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        monitoring_config_.num_channels = 3;  // Triplex
        monitoring_config_.min_channels_for_protection = 1;
        monitoring_config_.airspeed_discrepancy_threshold_kts = 5.0;
        monitoring_config_.aoa_discrepancy_threshold_deg = 1.0;
        monitoring_config_.bank_angle_discrepancy_threshold_deg = 2.0;

        redundant_monitoring_ = std::make_unique<FEPRedundantMonitoringChannels>(
            config_, monitoring_config_);
    }

    void TearDown() override {
        redundant_monitoring_.reset();
    }

    AircraftState createNominalState(double airspeed = 250.0, double aoa = 5.0,
                                     double bank = 0.0) {
        AircraftState state;
        state.airspeed = airspeed;
        state.angle_of_attack = aoa;
        state.attitude.roll = bank;
        state.attitude.pitch = 3.0;
        state.load_factor_g = 1.0;
        state.environmental_condition = EnvironmentalCondition::CALM;
        return state;
    }

    AircraftConfiguration config_;
    RedundantMonitoringConfig monitoring_config_;
    std::unique_ptr<FEPRedundantMonitoringChannels> redundant_monitoring_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, InitializesSuccessfully) {
    StatusCode status = redundant_monitoring_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(FEPRedundantMonitoringChannelsTest, TriplexConfigurationCreatesThreeChannels) {
    redundant_monitoring_->initialize();
    auto health_list = redundant_monitoring_->getAllChannelHealth();
    EXPECT_EQ(health_list.size(), 3);
}

TEST_F(FEPRedundantMonitoringChannelsTest, DuplexConfigurationCreatesTwoChannels) {
    RedundantMonitoringConfig duplex_config;
    duplex_config.num_channels = 2;
    auto duplex_monitoring = std::make_unique<FEPRedundantMonitoringChannels>(
        config_, duplex_config);
    duplex_monitoring->initialize();

    auto health_list = duplex_monitoring->getAllChannelHealth();
    EXPECT_EQ(health_list.size(), 2);
}

TEST_F(FEPRedundantMonitoringChannelsTest, AllChannelsActiveAfterInit) {
    redundant_monitoring_->initialize();
    auto health_list = redundant_monitoring_->getAllChannelHealth();

    for (const auto& health : health_list) {
        EXPECT_EQ(health.status, MonitoringChannelStatus::ACTIVE);
        EXPECT_DOUBLE_EQ(health.health_percentage, 100.0);
    }
}

// ============================================================================
// Normal Operation Tests (SR-FEP-04)
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, UpdatesAllChannelsWithMatchingData) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState(250.0, 5.0, 10.0));
    }

    StatusCode status = redundant_monitoring_->update(states);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(FEPRedundantMonitoringChannelsTest, LoadFactorMeasurementPreservesZeroG) {
    RecordProperty("requirements", "PR-FEP-05 SR-FEP-04");
    FEPMonitoringChannel channel(0, config_);
    ASSERT_EQ(channel.initialize(), StatusCode::OK);

    AircraftState state = createNominalState();
    state.nz = 0.0;
    ASSERT_EQ(channel.update(state), StatusCode::OK);

    const auto measurement = channel.getMeasurement(EnvelopeParameterType::LOAD_FACTOR);
    ASSERT_TRUE(measurement.valid);
    EXPECT_DOUBLE_EQ(measurement.value, 0.0);
}

TEST_F(FEPRedundantMonitoringChannelsTest, LoadFactorMeasurementSupportsLegacyField) {
    RecordProperty("requirements", "PR-FEP-05 SR-FEP-04");
    FEPMonitoringChannel channel(0, config_);
    ASSERT_EQ(channel.initialize(), StatusCode::OK);

    AircraftState state = createNominalState();
    state.load_factor_g = 2.25;
    ASSERT_EQ(channel.update(state), StatusCode::OK);

    const auto measurement = channel.getMeasurement(EnvelopeParameterType::LOAD_FACTOR);
    ASSERT_TRUE(measurement.valid);
    EXPECT_DOUBLE_EQ(measurement.value, 2.25);
}

TEST_F(FEPRedundantMonitoringChannelsTest, VotedAirspeedMatchesInputWithAgreement) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState(250.0, 5.0, 0.0));
    }
    redundant_monitoring_->update(states);

    double voted_airspeed = redundant_monitoring_->getVotedAirspeed();
    EXPECT_FALSE(std::isnan(voted_airspeed));
    EXPECT_NEAR(voted_airspeed, 250.0, 0.5);
}

TEST_F(FEPRedundantMonitoringChannelsTest, VotedAOAMatchesInputWithAgreement) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState(250.0, 8.0, 0.0));
    }
    redundant_monitoring_->update(states);

    double voted_aoa = redundant_monitoring_->getVotedAOA();
    EXPECT_FALSE(std::isnan(voted_aoa));
    EXPECT_NEAR(voted_aoa, 8.0, 0.1);
}

TEST_F(FEPRedundantMonitoringChannelsTest, VotedBankAngleMatchesInputWithAgreement) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState(250.0, 5.0, 25.0));
    }
    redundant_monitoring_->update(states);

    double voted_bank = redundant_monitoring_->getVotedBankAngle();
    EXPECT_FALSE(std::isnan(voted_bank));
    EXPECT_NEAR(voted_bank, 25.0, 0.5);
}

TEST_F(FEPRedundantMonitoringChannelsTest, ProtectionAvailableWithAllChannels) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    EXPECT_TRUE(redundant_monitoring_->isProtectionAvailable());
    EXPECT_FALSE(redundant_monitoring_->isDegradedOperation());
    EXPECT_EQ(redundant_monitoring_->getActiveChannelCount(), 3);
}

// ============================================================================
// Discrepancy Detection Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, DetectsAirspeedDiscrepancy) {
    redundant_monitoring_->initialize();

    bool discrepancy_detected = false;
    redundant_monitoring_->setDiscrepancyCallback(
        [&discrepancy_detected](const ChannelDiscrepancy& d) {
            if (d.parameter_type == EnvelopeParameterType::AIRSPEED) {
                discrepancy_detected = true;
            }
        });

    std::vector<AircraftState> states;
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(260.0, 5.0, 0.0));  // 10 kts difference
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    redundant_monitoring_->update(states);

    // Force voting to trigger discrepancy detection
    redundant_monitoring_->getVotedAirspeed();

    EXPECT_TRUE(discrepancy_detected);
}

TEST_F(FEPRedundantMonitoringChannelsTest, DetectsAOADiscrepancy) {
    redundant_monitoring_->initialize();

    bool discrepancy_detected = false;
    redundant_monitoring_->setDiscrepancyCallback(
        [&discrepancy_detected](const ChannelDiscrepancy& d) {
            if (d.parameter_type == EnvelopeParameterType::AOA) {
                discrepancy_detected = true;
            }
        });

    std::vector<AircraftState> states;
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(250.0, 7.5, 0.0));  // 2.5 deg difference
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    redundant_monitoring_->update(states);

    redundant_monitoring_->getVotedAOA();

    EXPECT_TRUE(discrepancy_detected);
}

TEST_F(FEPRedundantMonitoringChannelsTest, DetectsBankAngleDiscrepancy) {
    redundant_monitoring_->initialize();

    bool discrepancy_detected = false;
    redundant_monitoring_->setDiscrepancyCallback(
        [&discrepancy_detected](const ChannelDiscrepancy& d) {
            if (d.parameter_type == EnvelopeParameterType::BANK_ANGLE) {
                discrepancy_detected = true;
            }
        });

    std::vector<AircraftState> states;
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(250.0, 5.0, 5.0));  // 5 deg difference
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    redundant_monitoring_->update(states);

    redundant_monitoring_->getVotedBankAngle();

    EXPECT_TRUE(discrepancy_detected);
}

TEST_F(FEPRedundantMonitoringChannelsTest, MedianVotingRejectsOutlier) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(300.0, 5.0, 0.0));  // Outlier
    states.push_back(createNominalState(252.0, 5.0, 0.0));
    redundant_monitoring_->update(states);

    double voted_airspeed = redundant_monitoring_->getVotedAirspeed();

    // Median should select the middle value, rejecting the outlier
    EXPECT_NEAR(voted_airspeed, 252.0, 3.0);  // Should be close to non-outlier values
}

// ============================================================================
// Channel Failure Tests (SR-FEP-06)
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, ProtectionContinuesWithOneChannelFailed) {
    redundant_monitoring_->initialize();

    // Update all channels first
    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    // Force one channel to fail
    redundant_monitoring_->forceChannelFailure(0, "Test failure");

    // Protection should still be available with 2 channels
    EXPECT_TRUE(redundant_monitoring_->isProtectionAvailable());
    EXPECT_TRUE(redundant_monitoring_->isDegradedOperation());
    EXPECT_EQ(redundant_monitoring_->getActiveChannelCount(), 2);
}

TEST_F(FEPRedundantMonitoringChannelsTest, ProtectionContinuesWithTwoChannelsFailed) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    // Force two channels to fail
    redundant_monitoring_->forceChannelFailure(0, "Test failure 1");
    redundant_monitoring_->forceChannelFailure(1, "Test failure 2");

    // Protection should still be available with min_channels_for_protection = 1
    EXPECT_TRUE(redundant_monitoring_->isProtectionAvailable());
    EXPECT_TRUE(redundant_monitoring_->isDegradedOperation());
    EXPECT_EQ(redundant_monitoring_->getActiveChannelCount(), 1);
}

TEST_F(FEPRedundantMonitoringChannelsTest, ChannelFailureCallbackInvoked) {
    redundant_monitoring_->initialize();

    bool callback_invoked = false;
    int failed_channel = -1;
    redundant_monitoring_->setChannelFailureCallback(
        [&callback_invoked, &failed_channel](int channel_id, const std::string& reason) {
            callback_invoked = true;
            failed_channel = channel_id;
        });

    redundant_monitoring_->forceChannelFailure(1, "Test failure");

    // Update to trigger callback on next measurement
    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(failed_channel, 1);
    auto health = redundant_monitoring_->getChannelHealth(1);
    EXPECT_EQ(health.status, MonitoringChannelStatus::FAILED);
}

TEST_F(FEPRedundantMonitoringChannelsTest, ChannelRecoveryRestoresOperation) {
    redundant_monitoring_->initialize();

    // Force channel failure
    redundant_monitoring_->forceChannelFailure(0, "Test failure");
    EXPECT_EQ(redundant_monitoring_->getChannelHealth(0).status, MonitoringChannelStatus::FAILED);

    // Attempt recovery
    StatusCode status = redundant_monitoring_->resetChannel(0);
    EXPECT_EQ(status, StatusCode::OK);

    // Channel should be in degraded state, not fully active yet
    auto health = redundant_monitoring_->getChannelHealth(0);
    EXPECT_NE(health.status, MonitoringChannelStatus::FAILED);
}

// ============================================================================
// Voting Algorithm Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, VotedMeasurementIncludesConfidence) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    VotedMeasurement result = redundant_monitoring_->getVotedMeasurement(
        EnvelopeParameterType::AIRSPEED);

    EXPECT_TRUE(result.valid);
    EXPECT_GT(result.confidence, 0.0);
    EXPECT_LE(result.confidence, 1.0);
}

TEST_F(FEPRedundantMonitoringChannelsTest, VotedMeasurementTracksContributingChannels) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    VotedMeasurement result = redundant_monitoring_->getVotedMeasurement(
        EnvelopeParameterType::AIRSPEED);

    EXPECT_FALSE(result.contributing_channels.empty());
}

TEST_F(FEPRedundantMonitoringChannelsTest, GetAllVotedMeasurementsReturnsThreeTypes) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    auto all_measurements = redundant_monitoring_->getAllVotedMeasurements();

    // Should return airspeed, AOA, and bank angle
    EXPECT_EQ(all_measurements.size(), 3);
}

// ============================================================================
// Statistics and Certification Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, StatisticsTrackVotingOperations) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    // Perform several voting operations
    for (int i = 0; i < 10; ++i) {
        redundant_monitoring_->getVotedAirspeed();
        redundant_monitoring_->getVotedAOA();
        redundant_monitoring_->getVotedBankAngle();
    }

    RedundantMonitoringStats stats = redundant_monitoring_->getStatistics();
    EXPECT_GT(stats.total_votes_performed, 0);
}

TEST_F(FEPRedundantMonitoringChannelsTest, StatisticsTrackTimingPerformance) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    // Perform voting
    redundant_monitoring_->getVotedAirspeed();

    RedundantMonitoringStats stats = redundant_monitoring_->getStatistics();
    EXPECT_GE(stats.avg_voting_latency_us, 0.0);
    EXPECT_GE(stats.max_voting_latency_us, stats.avg_voting_latency_us);
}

TEST_F(FEPRedundantMonitoringChannelsTest, GeneratesCertificationReport) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);
    redundant_monitoring_->getVotedAirspeed();

    std::string report = redundant_monitoring_->generateCertificationReport();

    // Report should contain key certification information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-FEP-04"), std::string::npos);
    EXPECT_NE(report.find("Channel"), std::string::npos);
}

TEST_F(FEPRedundantMonitoringChannelsTest, SelfTestPassesWithHealthyChannels) {
    redundant_monitoring_->initialize();

    StatusCode status = redundant_monitoring_->runSelfTest();
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(FEPRedundantMonitoringChannelsTest, MeetsTimingRequirementsInNormalOperation) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    for (int i = 0; i < 3; ++i) {
        states.push_back(createNominalState());
    }
    redundant_monitoring_->update(states);

    // Perform several voting operations
    for (int i = 0; i < 100; ++i) {
        redundant_monitoring_->getVotedAirspeed();
    }

    EXPECT_TRUE(redundant_monitoring_->meetsTimingRequirements());
}

// ============================================================================
// Discrepancy History Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, DiscrepancyHistoryMaintained) {
    redundant_monitoring_->initialize();

    // Create discrepancies
    std::vector<AircraftState> states;
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(270.0, 5.0, 0.0));  // Large discrepancy
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    redundant_monitoring_->update(states);
    redundant_monitoring_->getVotedAirspeed();

    auto discrepancies = redundant_monitoring_->getRecentDiscrepancies(10);
    EXPECT_GT(discrepancies.size(), 0);
}

// ============================================================================
// Edge Case Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, RejectsSingleStateForMultipleChannels) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    states.push_back(createNominalState());

    StatusCode status = redundant_monitoring_->update(states);
    EXPECT_EQ(status, StatusCode::ERROR_INVALID_PARAMETER);

    double voted_airspeed = redundant_monitoring_->getVotedAirspeed();
    EXPECT_TRUE(std::isnan(voted_airspeed));
    EXPECT_EQ(redundant_monitoring_->getStatistics().channel_update_counts[0], 0);
    EXPECT_EQ(redundant_monitoring_->getStatistics().channel_update_counts[1], 0);
}

TEST_F(FEPRedundantMonitoringChannelsTest,
       StandardFEPUsesTwoIndependentMonitoringChannels) {
    StandardFEP fep(config_);
    fep.setRedundantMonitoringEnabled(true);

    ASSERT_TRUE(fep.isRedundantMonitoringAvailable());
    FEPRedundantMonitoringChannels* monitoring = fep.getRedundantMonitoring();
    ASSERT_NE(monitoring, nullptr);
    ASSERT_EQ(monitoring->getAllChannelHealth().size(), 2);

    const AircraftState primary = createNominalState(249.0, 5.0, 10.0);
    const AircraftState secondary = createNominalState(251.0, 5.0, 10.0);
    ASSERT_EQ(fep.updateRedundantMonitoring({primary, secondary}), StatusCode::OK);

    const auto stats = monitoring->getStatistics();
    EXPECT_EQ(stats.channel_update_counts[0], 1);
    EXPECT_EQ(stats.channel_update_counts[1], 1);
    EXPECT_EQ(monitoring->getChannelHealth(0).status,
              MonitoringChannelStatus::ACTIVE);
    EXPECT_EQ(monitoring->getChannelHealth(1).status,
              MonitoringChannelStatus::ACTIVE);
    EXPECT_NEAR(monitoring->getVotedAirspeed(), 250.0, 1.0);
}

TEST_F(FEPRedundantMonitoringChannelsTest, HandlesExtremeValues) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    states.push_back(createNominalState(500.0, 15.0, 60.0));  // High values
    states.push_back(createNominalState(500.0, 15.0, 60.0));
    states.push_back(createNominalState(500.0, 15.0, 60.0));
    redundant_monitoring_->update(states);

    double voted_airspeed = redundant_monitoring_->getVotedAirspeed();
    double voted_aoa = redundant_monitoring_->getVotedAOA();
    double voted_bank = redundant_monitoring_->getVotedBankAngle();

    EXPECT_FALSE(std::isnan(voted_airspeed));
    EXPECT_FALSE(std::isnan(voted_aoa));
    EXPECT_FALSE(std::isnan(voted_bank));
}

TEST_F(FEPRedundantMonitoringChannelsTest, RejectsInvalidMeasurements) {
    redundant_monitoring_->initialize();

    std::vector<AircraftState> states;
    AircraftState invalid_state = createNominalState();
    invalid_state.airspeed = -100.0;  // Invalid negative airspeed
    states.push_back(invalid_state);
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    states.push_back(createNominalState(250.0, 5.0, 0.0));
    redundant_monitoring_->update(states);

    double voted_airspeed = redundant_monitoring_->getVotedAirspeed();

    // Should still provide valid output from remaining channels
    EXPECT_FALSE(std::isnan(voted_airspeed));
    EXPECT_NEAR(voted_airspeed, 250.0, 5.0);
}

// ============================================================================
// Integration with StandardFEP Tests
// ============================================================================

TEST_F(FEPRedundantMonitoringChannelsTest, MonitoringChannelIntegration) {
    // This test verifies the monitoring channel works correctly
    // in a more realistic scenario

    redundant_monitoring_->initialize();

    // Simulate flight progression with slight variations between channels
    for (int frame = 0; frame < 50; ++frame) {
        std::vector<AircraftState> states;

        double base_airspeed = 250.0 + frame * 0.1;  // Slowly increasing
        double base_aoa = 5.0 + std::sin(frame * 0.1) * 0.5;  // Oscillating slightly
        double base_bank = 15.0 * std::sin(frame * 0.05);  // Banking

        // Add small variations for each channel
        for (int ch = 0; ch < 3; ++ch) {
            double airspeed_var = base_airspeed + (ch - 1) * 0.5;  // +/- 0.5 kts
            double aoa_var = base_aoa + (ch - 1) * 0.1;  // +/- 0.1 deg
            double bank_var = base_bank + (ch - 1) * 0.2;  // +/- 0.2 deg

            states.push_back(createNominalState(airspeed_var, aoa_var, bank_var));
        }

        redundant_monitoring_->update(states);

        // Get voted measurements
        double voted_airspeed = redundant_monitoring_->getVotedAirspeed();
        double voted_aoa = redundant_monitoring_->getVotedAOA();
        double voted_bank = redundant_monitoring_->getVotedBankAngle();

        // All should be valid
        EXPECT_FALSE(std::isnan(voted_airspeed));
        EXPECT_FALSE(std::isnan(voted_aoa));
        EXPECT_FALSE(std::isnan(voted_bank));

        // Values should be close to base values
        EXPECT_NEAR(voted_airspeed, base_airspeed, 2.0);
        EXPECT_NEAR(voted_aoa, base_aoa, 0.5);
        EXPECT_NEAR(voted_bank, base_bank, 1.0);
    }

    // Check final statistics
    auto stats = redundant_monitoring_->getStatistics();
    EXPECT_EQ(stats.total_votes_performed, 150);  // 50 frames * 3 parameters
    EXPECT_EQ(stats.votes_with_full_redundancy, 150);
    EXPECT_EQ(stats.votes_failed, 0);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
