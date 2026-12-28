#include <gtest/gtest.h>
#include "sps_sensor_fusion_interface.h"
#include "stall_protection.h"
#include "../../test_helpers.h"
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for SPS sensor fusion interface tests
 *
 * Tests the explicit SPS sensor fusion interface per SR-SP-05.
 * Validates sensor source tracking, voting decisions, and contract compliance.
 */
class SPSSensorFusionInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default configuration
        config_ = createTestAircraftConfig();

        // Create SPS instance
        sps_ = std::make_unique<StandardSPS>(config_, nullptr);
        sps_->initialize();

        // Create sensor fusion provider
        provider_ = std::make_unique<SPSSensorFusionProvider>();
    }

    void TearDown() override {
        sps_.reset();
        provider_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardSPS> sps_;
    std::unique_ptr<SPSSensorFusionProvider> provider_;
};

/**
 * @test Verify SPSSensorFusionProvider initialization with default contract
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, InitializationWithDefaultContract) {
    SPSSensorFusionContract contract;

    StatusCode status = provider_->initialize(contract);
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(provider_->isReady());

    // Verify default contract values
    SPSSensorFusionContract retrieved = provider_->getContract();
    EXPECT_EQ(retrieved.min_aoa_sensors_required, 2);
    EXPECT_EQ(retrieved.min_airspeed_sensors_required, 2);
    EXPECT_TRUE(retrieved.require_pitch_rate);
    EXPECT_NEAR(retrieved.min_confidence_threshold, 0.7, 0.01);
}

/**
 * @test Verify SPSSensorFusionProvider initialization with custom contract
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, InitializationWithCustomContract) {
    SPSSensorFusionContract contract;
    contract.min_aoa_sensors_required = 3;
    contract.min_airspeed_sensors_required = 2;
    contract.max_aoa_uncertainty_deg = 0.5;
    contract.min_confidence_threshold = 0.8;
    contract.required_aoa_redundancy = RedundancyLevel::TRIPLEX;

    StatusCode status = provider_->initialize(contract);
    EXPECT_EQ(status, StatusCode::OK);

    SPSSensorFusionContract retrieved = provider_->getContract();
    EXPECT_EQ(retrieved.min_aoa_sensors_required, 3);
    EXPECT_NEAR(retrieved.max_aoa_uncertainty_deg, 0.5, 0.01);
    EXPECT_NEAR(retrieved.min_confidence_threshold, 0.8, 0.01);
}

/**
 * @test Verify update with sensor data populates channel information
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, UpdateWithSensorDataPopulatesChannels) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    // Create sensor data
    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;
    sensor_data.state.pitch_rate = 2.0;

    // Create sensor status with triplex AoA
    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = true;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_tertiary_reading_available = true;
    status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    status.aoa_primary_deg = 5.0;
    status.aoa_secondary_deg = 5.1;
    status.aoa_tertiary_deg = 4.9;
    status.aoa_primary_quality = 1.0;
    status.aoa_secondary_quality = 0.95;
    status.aoa_tertiary_quality = 0.9;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.updateAggregateStatus();

    StatusCode update_status = provider_->updateWithStatus(sensor_data, status);
    EXPECT_EQ(update_status, StatusCode::OK);

    // Verify channel data is populated
    auto aoa_channels = provider_->getChannelData("aoa");
    EXPECT_GE(aoa_channels.size(), 3);  // At least 3 AoA channels

    // Verify channel details
    bool found_primary = false;
    bool found_secondary = false;
    bool found_tertiary = false;
    for (const auto& channel : aoa_channels) {
        if (channel.source_type == SPSSensorSource::PRIMARY) {
            found_primary = true;
            EXPECT_EQ(channel.sensor_id, "AOA_PROBE_PRIMARY");
            EXPECT_TRUE(channel.is_valid);
            EXPECT_NEAR(channel.raw_value, 5.0, 0.01);
        }
        if (channel.source_type == SPSSensorSource::SECONDARY) {
            found_secondary = true;
            EXPECT_EQ(channel.sensor_id, "AOA_PROBE_SECONDARY");
            EXPECT_TRUE(channel.is_valid);
            EXPECT_NEAR(channel.raw_value, 5.1, 0.01);
        }
        if (channel.source_type == SPSSensorSource::TERTIARY) {
            found_tertiary = true;
            EXPECT_EQ(channel.sensor_id, "AOA_PROBE_TERTIARY");
            EXPECT_TRUE(channel.is_valid);
            EXPECT_NEAR(channel.raw_value, 4.9, 0.01);
        }
    }
    EXPECT_TRUE(found_primary);
    EXPECT_TRUE(found_secondary);
    EXPECT_TRUE(found_tertiary);
}

TEST_F(SPSSensorFusionInterfaceTest, SingleInputCannotSatisfyAoARedundancy) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.aoa_valid = true;
    sensor_data.aoa_deg = 12.0;
    sensor_data.airspeed_valid = true;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.state.airspeed = 150.0;
    sensor_data.state.attitude.pitch = 12.0;

    ASSERT_EQ(provider_->update(sensor_data), StatusCode::OK);

    const SPSFusedSensorData fused_data = provider_->getFusedData();
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 0);
    EXPECT_TRUE(fused_data.degraded_mode);
    EXPECT_FALSE(fused_data.meets_sps_requirements);
    EXPECT_EQ(fused_data.aoa_source, SPSSensorSource::BACKUP_COMPUTED);

    size_t valid_physical_channels = 0;
    for (const auto& channel : fused_data.aoa_channels) {
        if (channel.source_type == SPSSensorSource::PRIMARY ||
            channel.source_type == SPSSensorSource::SECONDARY ||
            channel.source_type == SPSSensorSource::TERTIARY) {
            valid_physical_channels += channel.is_valid ? 1U : 0U;
        }
    }
    EXPECT_EQ(valid_physical_channels, 0U);
}

TEST_F(SPSSensorFusionInterfaceTest, NamedUnavailableProbesUseOnlyAggregateFallback) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.aoa_valid = true;
    sensor_data.aoa_deg = 12.0;
    sensor_data.airspeed_valid = true;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.state.airspeed = 150.0;
    sensor_data.state.angle_of_attack = 12.0;
    sensor_data.state.sensor_status.aoa_primary_valid = true;
    sensor_data.state.sensor_status.aoa_secondary_valid = true;
    sensor_data.state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    sensor_data.state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    sensor_data.state.sensor_status.aoa_primary_deg = 12.0;
    sensor_data.state.sensor_status.aoa_secondary_deg = 12.0;

    ASSERT_EQ(provider_->update(sensor_data), StatusCode::OK);

    const SPSFusedSensorData fused_data = provider_->getFusedData();
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 0);
    EXPECT_TRUE(fused_data.degraded_mode);
    EXPECT_FALSE(fused_data.meets_sps_requirements);
    EXPECT_EQ(fused_data.aoa_source, SPSSensorSource::BACKUP_COMPUTED);
    EXPECT_NEAR(fused_data.aoa_deg, 12.0, 0.01);
}

TEST_F(SPSSensorFusionInterfaceTest, LegacyAggregateAoADoesNotClaimProbeRedundancy) {
    AircraftState state;
    state.airspeed = 150.0;
    state.angle_of_attack = 12.0;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_primary_deg = 0.0;
    state.sensor_status.aoa_secondary_deg = 0.0;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const SPSFusedSensorData fused_data = sps_->getFusedSensorData();
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 0);
    EXPECT_TRUE(fused_data.degraded_mode);
    EXPECT_FALSE(fused_data.meets_sps_requirements);
    EXPECT_EQ(fused_data.aoa_source, SPSSensorSource::BACKUP_COMPUTED);
    EXPECT_NEAR(fused_data.aoa_deg, 12.0, 0.01);
}

TEST_F(SPSSensorFusionInterfaceTest, OneReportedProbeRunsInDegradedMode) {
    AircraftState state;
    state.airspeed = 150.0;
    state.angle_of_attack = 12.0;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.aoa_primary_reading_available = true;
    state.sensor_status.aoa_primary_deg = 12.0;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const SPSFusedSensorData fused_data = sps_->getFusedSensorData();
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 1);
    EXPECT_TRUE(fused_data.degraded_mode);
    EXPECT_FALSE(fused_data.meets_sps_requirements);
    EXPECT_EQ(fused_data.aoa_source, SPSSensorSource::DEGRADED_SINGLE);
    EXPECT_NEAR(fused_data.aoa_deg, 12.0, 0.01);
}

TEST_F(SPSSensorFusionInterfaceTest, DuplicateProbeIdentityCountsAsOneSensor) {
    AircraftState state;
    state.airspeed = 150.0;
    state.angle_of_attack = 12.0;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_primary_reading_available = true;
    state.sensor_status.aoa_secondary_reading_available = true;
    state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_SHARED";
    state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SHARED";
    state.sensor_status.aoa_primary_deg = 12.0;
    state.sensor_status.aoa_secondary_deg = 19.0;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const SPSFusedSensorData fused_data = sps_->getFusedSensorData();
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 1);
    EXPECT_TRUE(fused_data.degraded_mode);
    EXPECT_FALSE(fused_data.meets_sps_requirements);
    EXPECT_EQ(fused_data.aoa_source, SPSSensorSource::DEGRADED_SINGLE);
    EXPECT_NEAR(fused_data.aoa_deg, 12.0, 0.01);
    EXPECT_EQ(sps_->getAoASensorVotingResult().valid_sensor_count, 1);
    EXPECT_TRUE(sps_->getAoASensorVotingResult().sensors_in_agreement);
}

/**
 * @test Verify fused data contains provenance tracking
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, FusedDataContainsProvenance) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;
    sensor_data.state.pitch_rate = 2.0;

    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = true;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_tertiary_reading_available = true;
    status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    status.aoa_primary_deg = 5.0;
    status.aoa_secondary_deg = 5.1;
    status.aoa_tertiary_deg = 4.9;
    status.aoa_primary_quality = 1.0;
    status.aoa_secondary_quality = 1.0;
    status.aoa_tertiary_quality = 1.0;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, status);

    SPSFusedSensorData fused = provider_->getFusedData();

    // Verify AoA provenance
    EXPECT_NE(fused.aoa_source, SPSSensorSource::UNKNOWN);
    EXPECT_GT(fused.aoa_selection.selection_confidence, 0.0);
    EXPECT_FALSE(fused.aoa_selection.selection_reason.empty());

    // Verify the voted AoA value is reasonable (should be near median of 5.0, 5.1, 4.9)
    EXPECT_NEAR(fused.aoa_deg, 5.0, 0.2);

    // Verify airspeed provenance
    EXPECT_NE(fused.airspeed_source, SPSSensorSource::UNKNOWN);

    // Verify overall metrics
    EXPECT_GT(fused.overall_confidence, 0.0);
    EXPECT_LE(fused.overall_confidence, 1.0);
}

TEST_F(SPSSensorFusionInterfaceTest, PublishesValidatedComputedAoAFallback) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 180.0;
    sensor_data.state.airspeed = 180.0;
    sensor_data.state.attitude.pitch = 8.0;
    sensor_data.state.vertical_speed = 0.0;
    sensor_data.airspeed_valid = true;
    sensor_data.attitude_valid = true;

    SensorStatus status;
    status.aoa_primary_valid = false;
    status.aoa_secondary_valid = false;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = true;
    status.aoa_computed_deg = 7.25;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.airspeed_standby_valid = false;
    status.updateAggregateStatus();

    ASSERT_EQ(provider_->updateWithStatus(sensor_data, status), StatusCode::OK);

    const SPSFusedSensorData fused = provider_->getFusedData();
    EXPECT_EQ(fused.aoa_source, SPSSensorSource::BACKUP_COMPUTED);
    EXPECT_EQ(fused.aoa_selection.selected_source, SPSSensorSource::BACKUP_COMPUTED);
    EXPECT_NEAR(fused.aoa_deg, 7.25, 0.001);
    EXPECT_GT(fused.aoa_selection.selection_confidence, 0.0);
    EXPECT_TRUE(provider_->hasBackupAvailable());

    bool fallback_contributed = false;
    for (const auto& channel : fused.aoa_channels) {
        if (channel.source_type == SPSSensorSource::BACKUP_COMPUTED) {
            fallback_contributed = channel.contributed_to_fusion;
            EXPECT_TRUE(channel.is_valid);
        }
    }
    EXPECT_TRUE(fallback_contributed);
}

TEST_F(SPSSensorFusionInterfaceTest, PublishesValidatedAnalyticalAoAFallback) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 180.0;
    sensor_data.state.airspeed = 180.0;
    sensor_data.state.attitude.pitch = 8.0;
    sensor_data.state.vertical_speed = 0.0;
    sensor_data.airspeed_valid = true;
    sensor_data.attitude_valid = true;

    SensorStatus status;
    status.aoa_primary_valid = false;
    status.aoa_secondary_valid = false;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = false;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.airspeed_standby_valid = false;
    status.updateAggregateStatus();

    ASSERT_EQ(provider_->updateWithStatus(sensor_data, status), StatusCode::OK);

    const SPSFusedSensorData fused = provider_->getFusedData();
    EXPECT_EQ(fused.aoa_source, SPSSensorSource::ANALYTICAL_MODEL);
    EXPECT_EQ(fused.aoa_selection.selected_source, SPSSensorSource::ANALYTICAL_MODEL);
    EXPECT_NEAR(fused.aoa_deg, 8.0, 0.001);
    EXPECT_GT(fused.aoa_selection.selection_confidence, 0.0);
    EXPECT_TRUE(provider_->hasBackupAvailable());
}

TEST_F(SPSSensorFusionInterfaceTest, RejectsInvalidComputedAoAFallback) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 0.0;
    sensor_data.state.airspeed = 0.0;

    SensorStatus status;
    status.aoa_primary_valid = false;
    status.aoa_secondary_valid = false;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = true;
    status.aoa_computed_deg = 100.0;
    status.airspeed_primary_valid = false;
    status.airspeed_secondary_valid = false;
    status.airspeed_standby_valid = false;
    status.updateAggregateStatus();

    ASSERT_EQ(provider_->updateWithStatus(sensor_data, status), StatusCode::OK);

    const SPSFusedSensorData fused = provider_->getFusedData();
    EXPECT_EQ(fused.aoa_source, SPSSensorSource::UNKNOWN);
    EXPECT_EQ(fused.aoa_selection.selected_source, SPSSensorSource::UNKNOWN);
    EXPECT_FALSE(provider_->hasBackupAvailable());
}

/**
 * @test Verify sensor selection decision tracking
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, SensorSelectionDecisionTracking) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;
    sensor_data.state.pitch_rate = 2.0;

    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = true;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_tertiary_reading_available = true;
    status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    status.aoa_primary_deg = 5.0;
    status.aoa_secondary_deg = 5.0;
    status.aoa_tertiary_deg = 5.0;
    status.aoa_primary_quality = 1.0;
    status.aoa_secondary_quality = 1.0;
    status.aoa_tertiary_quality = 1.0;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, status);

    // Get AoA selection decision
    SPSSensorSelectionDecision aoa_decision = provider_->getSelectionDecision("aoa");

    EXPECT_FALSE(aoa_decision.selection_reason.empty());
    EXPECT_GT(aoa_decision.selection_confidence, 0.0);
    EXPECT_FALSE(aoa_decision.forced_selection);

    // With triplex sensors, should use median select voting
    EXPECT_EQ(aoa_decision.selected_source, SPSSensorSource::VOTED_MEDIAN);
}

/**
 * @test Verify degraded mode detection when sensors fail
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(SPSSensorFusionInterfaceTest, DegradedModeDetection) {
    SPSSensorFusionContract contract;
    contract.min_aoa_sensors_required = 2;
    provider_->initialize(contract);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;
    sensor_data.state.pitch_rate = 2.0;

    // Only one valid AoA sensor
    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = false;
    status.aoa_tertiary_valid = false;
    status.aoa_primary_reading_available = true;
    status.aoa_primary_deg = 5.0;
    status.aoa_primary_quality = 1.0;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, status);

    // Should be in degraded mode
    EXPECT_TRUE(provider_->getFusedData().degraded_mode);
    EXPECT_FALSE(provider_->hasMinimumRedundancy());

    std::string mode = provider_->getOperationalMode();
    EXPECT_EQ(mode, "DEGRADED");
}

/**
 * @test Verify contract validation detects violations
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, ContractValidationDetectsViolations) {
    SPSSensorFusionContract contract;
    contract.min_aoa_sensors_required = 3;
    contract.min_confidence_threshold = 0.9;
    provider_->initialize(contract);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;

    // Only two valid AoA sensors (contract requires 3)
    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = false;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    status.aoa_primary_deg = 5.0;
    status.aoa_secondary_deg = 5.0;
    status.aoa_primary_quality = 1.0;
    status.aoa_secondary_quality = 1.0;
    status.airspeed_primary_valid = true;
    status.airspeed_secondary_valid = true;
    status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, status);

    SPSContractValidationResult result = provider_->validateContract();

    EXPECT_FALSE(result.contract_satisfied);
    EXPECT_FALSE(result.violations.empty());
    EXPECT_LT(result.compliance_score, 1.0);
}

/**
 * @test Verify forced sensor source selection
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, ForcedSensorSourceSelection) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    // Force selection of primary sensor
    StatusCode status = provider_->forceSensorSource(
        "aoa",
        SPSSensorSource::PRIMARY,
        "Testing forced selection");
    EXPECT_EQ(status, StatusCode::OK);

    // Update with sensor data
    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;

    SensorStatus sensor_status;
    sensor_status.aoa_primary_valid = true;
    sensor_status.aoa_secondary_valid = true;
    sensor_status.aoa_primary_reading_available = true;
    sensor_status.aoa_secondary_reading_available = true;
    sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    sensor_status.aoa_primary_deg = 5.0;
    sensor_status.aoa_secondary_deg = 6.0;  // Different value
    sensor_status.aoa_primary_quality = 1.0;
    sensor_status.aoa_secondary_quality = 1.0;
    sensor_status.airspeed_primary_valid = true;
    sensor_status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, sensor_status);

    // Verify forced selection
    SPSSensorSelectionDecision decision = provider_->getSelectionDecision("aoa");
    EXPECT_EQ(decision.selected_source, SPSSensorSource::PRIMARY);
    EXPECT_TRUE(decision.forced_selection);

    // Clear forced selection
    provider_->clearForcedSelections();
}

/**
 * @test Verify AoA voting result access
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, AoAVotingResultAccess) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;

    SensorStatus status;
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = true;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_tertiary_reading_available = true;
    status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    status.aoa_primary_deg = 5.0;
    status.aoa_secondary_deg = 5.1;
    status.aoa_tertiary_deg = 4.9;
    status.aoa_primary_quality = 1.0;
    status.aoa_secondary_quality = 1.0;
    status.aoa_tertiary_quality = 1.0;
    status.airspeed_primary_valid = true;
    status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, status);

    SensorVotingAlgorithms::VotingResult result = provider_->getAoAVotingResult();

    EXPECT_GT(result.confidence, 0.0);
    EXPECT_NEAR(result.voted_value, 5.0, 0.2);  // Median of 4.9, 5.0, 5.1
    EXPECT_FALSE(result.valid_sensors.empty());
}

/**
 * @test Verify callback registration and notification
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, CallbackRegistrationAndNotification) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    bool callback_invoked = false;
    SPSFusedSensorData received_data;

    auto callback = [&](const SPSFusedSensorData& data) {
        callback_invoked = true;
        received_data = data;
    };

    StatusCode status = provider_->registerUpdateCallback(callback);
    EXPECT_EQ(status, StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 150.0;
    sensor_data.aoa_deg = 5.0;

    SensorStatus sensor_status;
    sensor_status.aoa_primary_valid = true;
    sensor_status.aoa_secondary_valid = true;
    sensor_status.aoa_computed_valid = true;
    sensor_status.aoa_computed_deg = 5.0;
    sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    sensor_status.aoa_primary_deg = 5.0;
    sensor_status.aoa_secondary_deg = 5.0;
    sensor_status.aoa_primary_quality = 1.0;
    sensor_status.aoa_secondary_quality = 1.0;
    sensor_status.airspeed_primary_valid = true;
    sensor_status.updateAggregateStatus();

    provider_->updateWithStatus(sensor_data, sensor_status);

    EXPECT_TRUE(callback_invoked);
    EXPECT_NEAR(received_data.aoa_deg, 5.0, 0.1);
}

/**
 * @test Verify StandardSPS integration with sensor fusion interface
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, StandardSPSIntegration) {
    // Create default sensor fusion provider
    StatusCode status = sps_->createDefaultSensorFusionProvider();
    EXPECT_EQ(status, StatusCode::OK);

    // Verify interface is available
    ISPSSensorFusionInterface* interface = sps_->getSensorFusionInterface();
    EXPECT_NE(interface, nullptr);
    EXPECT_TRUE(interface->isReady());

    // Get fusion contract
    SPSSensorFusionContract contract = sps_->getSensorFusionContract();
    EXPECT_EQ(contract.min_aoa_sensors_required, 2);
}

TEST_F(SPSSensorFusionInterfaceTest, InitializedSPSUsesFusionProviderForUpdates) {
    ISPSSensorFusionInterface* interface = sps_->getSensorFusionInterface();
    ASSERT_NE(interface, nullptr);
    ASSERT_TRUE(interface->isReady());

    AircraftState state;
    state.airspeed = 180.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 5.0;
    state.attitude.pitch = 5.0;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_primary_reading_available = true;
    state.sensor_status.aoa_secondary_reading_available = true;
    state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    state.sensor_status.aoa_primary_deg = 4.9;
    state.sensor_status.aoa_secondary_deg = 5.1;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.airspeed_secondary_valid = true;
    state.sensor_status.airspeed_standby_valid = false;
    state.sensor_status.airspeed_primary_kts = 179.0;
    state.sensor_status.airspeed_secondary_kts = 181.0;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    const SPSFusedSensorData fused_data = sps_->getFusedSensorData();
    EXPECT_NE(fused_data.aoa_source, SPSSensorSource::UNKNOWN);
    EXPECT_NEAR(fused_data.aoa_deg, 5.0, 0.2);
    EXPECT_EQ(fused_data.valid_aoa_sensor_count, 2);
    EXPECT_NE(fused_data.airspeed_source, SPSSensorSource::UNKNOWN);
    EXPECT_NEAR(fused_data.airspeed_kts, 180.0, 1.0);

    const auto airspeed_channels = sps_->getSensorChannelData("airspeed");
    ASSERT_GE(airspeed_channels.size(), 2U);
    EXPECT_NEAR(airspeed_channels[0].raw_value, 179.0, 0.001);
    EXPECT_NEAR(airspeed_channels[1].raw_value, 181.0, 0.001);
}

TEST_F(SPSSensorFusionInterfaceTest, InvalidAirspeedChannelIsNotReplaced) {
    SPSSensorFusionContract contract;
    ASSERT_EQ(provider_->initialize(contract), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_knots = 180.0;
    sensor_data.state.airspeed = 180.0;

    SensorStatus status;
    status.airspeed_primary_valid = true;
    status.airspeed_primary_kts = std::numeric_limits<double>::infinity();
    status.airspeed_secondary_valid = true;
    status.airspeed_secondary_kts = std::numeric_limits<double>::quiet_NaN();
    status.airspeed_standby_valid = false;
    status.updateAggregateStatus();

    ASSERT_EQ(provider_->updateWithStatus(sensor_data, status), StatusCode::OK);

    const auto channels = provider_->getChannelData("airspeed");
    ASSERT_EQ(channels.size(), 2U);
    EXPECT_FALSE(channels[0].is_valid);
    EXPECT_TRUE(std::isinf(channels[0].raw_value));
    EXPECT_TRUE(channels[1].is_valid);
    EXPECT_DOUBLE_EQ(channels[1].raw_value, 180.0);
}

/**
 * @test Verify performance metrics tracking
 */
TEST_F(SPSSensorFusionInterfaceTest, PerformanceMetricsTracking) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    // Perform multiple updates
    for (int i = 0; i < 10; i++) {
        SensorData sensor_data;
        sensor_data.airspeed_knots = 150.0;
        sensor_data.aoa_deg = 5.0 + i * 0.1;

        SensorStatus status;
        status.aoa_primary_valid = true;
        status.aoa_secondary_valid = true;
        status.aoa_primary_reading_available = true;
        status.aoa_secondary_reading_available = true;
        status.aoa_primary_sensor_id = "AOA_PRIMARY";
        status.aoa_secondary_sensor_id = "AOA_SECONDARY";
        status.aoa_primary_deg = 5.0 + i * 0.1;
        status.aoa_secondary_deg = 5.0 + i * 0.1;
        status.aoa_primary_quality = 1.0;
        status.aoa_secondary_quality = 1.0;
        status.airspeed_primary_valid = true;
        status.updateAggregateStatus();

        provider_->updateWithStatus(sensor_data, status);
    }

    auto metrics = provider_->getPerformanceMetrics();

    EXPECT_EQ(metrics["total_updates"], 10);
    EXPECT_GT(metrics["avg_update_latency_ms"], 0.0);
    EXPECT_GT(metrics["current_confidence"], 0.0);
}

/**
 * @test Verify fusion history retention
 */
TEST_F(SPSSensorFusionInterfaceTest, FusionHistoryRetention) {
    SPSSensorFusionContract contract;
    provider_->initialize(contract);

    // Perform multiple updates
    for (int i = 0; i < 5; i++) {
        SensorData sensor_data;
        sensor_data.airspeed_knots = 150.0 + i;
        sensor_data.aoa_deg = 5.0 + i * 0.5;

        SensorStatus status;
        status.aoa_primary_valid = true;
        status.aoa_secondary_valid = true;
        status.aoa_primary_reading_available = true;
        status.aoa_secondary_reading_available = true;
        status.aoa_primary_sensor_id = "AOA_PRIMARY";
        status.aoa_secondary_sensor_id = "AOA_SECONDARY";
        status.aoa_primary_deg = 5.0 + i * 0.5;
        status.aoa_secondary_deg = 5.0 + i * 0.5;
        status.aoa_primary_quality = 1.0;
        status.aoa_secondary_quality = 1.0;
        status.airspeed_primary_valid = true;
        status.updateAggregateStatus();

        provider_->updateWithStatus(sensor_data, status);
    }

    // Get history
    auto history = provider_->getFusionHistory(3);
    EXPECT_EQ(history.size(), 3);

    // Verify history order (most recent last)
    EXPECT_GT(history[2].aoa_deg, history[0].aoa_deg);
}

/**
 * @test Verify hasSensorRedundancy through StandardSPS
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(SPSSensorFusionInterfaceTest, HasSensorRedundancyCheck) {
    sps_->createDefaultSensorFusionProvider();

    // Initially no data, so redundancy check uses legacy path
    // The implementation falls back to checking aoa_voting_result_
    bool has_redundancy = sps_->hasSensorRedundancy();
    // Result depends on internal state, just verify it doesn't crash
}

/**
 * @test Verify getSensorFusionMode through StandardSPS
 */
TEST_F(SPSSensorFusionInterfaceTest, GetSensorFusionModeCheck) {
    // Initialization configures the default fusion provider.
    std::string mode = sps_->getSensorFusionMode();
    EXPECT_EQ(mode, "NORMAL");

    sps_->createDefaultSensorFusionProvider();
    mode = sps_->getSensorFusionMode();
    // Should be NORMAL since no updates have degraded the system
    EXPECT_EQ(mode, "NORMAL");
}

} // namespace test
} // namespace ap
