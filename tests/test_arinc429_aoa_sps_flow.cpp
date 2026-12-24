#include <gtest/gtest.h>
#include "application_sensor_registration.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "data_fusion.h"
#include "sensor_interface.h"
#include "stall_protection.h"
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using ap::SensorData;
using ap::SensorInterface;
using ap::StatusCode;
using avionics::ARINC429DataRate;
using avionics::ARINC429Interface;
using avionics::ARINC429Label;
using avionics::ARINC429SensorInputAdapter;
using avionics::createARINC429Interface;

SensorData makeAoAState(double aggregate_aoa, ap::TimePoint timestamp) {
    SensorData data;
    data.timestamp = timestamp;
    data.state.timestamp = timestamp;
    data.state.airspeed = 215.0;
    data.airspeed_knots = 215.0;
    data.airspeed_valid = true;
    data.state.altitude = 12000.0;
    data.altitude_ft = 12000.0;
    data.altitude_valid = true;
    data.state.attitude.pitch = 2.0;
    data.state.attitude.roll = 1.0;
    data.state.attitude.yaw = 90.0;
    data.attitude = data.state.attitude;
    data.attitude_valid = true;
    data.state.angle_of_attack = aggregate_aoa;
    data.aoa_deg = aggregate_aoa;
    data.aoa_valid = true;
    data.signalQuality = 1.0;
    return data;
}

SensorInterface::RedundantSourceSample makeAoASample(
    const std::string& interface_name,
    double aoa,
    double quality,
    ap::TimePoint timestamp) {
    SensorInterface::RedundantSourceSample sample;
    sample.interface_name = interface_name;
    sample.sensor_data = makeAoAState(aoa, timestamp);
    sample.sensor_data.signalQuality = quality;
    sample.aoa_timestamp = timestamp;
    return sample;
}

void registerAoAInputs(SensorInterface& sensor_interface,
                       const std::string& primary_id,
                       const std::string& secondary_id) {
    using Type = SensorInterface::SensorSourceType;
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "primary_aoa", "primary", Type::ANGLE_OF_ATTACK,
                  50.0, "aoa", primary_id), StatusCode::OK);
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "secondary_aoa", "secondary", Type::ANGLE_OF_ATTACK,
                  50.0, "aoa", secondary_id), StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);
}

void transmitCompleteFrame(const std::shared_ptr<ARINC429Interface>& bus,
                           double angle_of_attack) {
    ASSERT_EQ(bus->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAngleOfAttack(angle_of_attack), StatusCode::OK);
    for (const auto label : {ARINC429Label::PITCH_RATE,
                             ARINC429Label::ROLL_RATE,
                             ARINC429Label::YAW_RATE}) {
        ASSERT_EQ(bus->transmitLabel(
                      label,
                      ARINC429Interface::encodeFloatToARINC429(0.0F)),
                  StatusCode::OK);
    }
}

void initializeSps(ap::StandardSPS& sps) {
    sps.setHardwareRequiredAtStartup(false);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
}

}

TEST(ARINC429AoASPSFlowTest, TwoActiveBusesReachSpsAsIndependentAoASources) {
    auto sensor_interface = std::make_shared<SensorInterface>();
    ASSERT_EQ(ap::registerApplicationBusSensors(
                  *sensor_interface, "primary", "secondary",
                  "AOA_PROBE_A", "AOA_PROBE_B"), StatusCode::OK);
    ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);

    ARINC429SensorInputAdapter adapter;
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);
    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary_bus = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(bus_config));
    auto secondary_bus = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(bus_config));
    ASSERT_NE(primary_bus, nullptr);
    ASSERT_NE(secondary_bus, nullptr);
    ASSERT_EQ(primary_bus->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary_bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("primary", primary_bus), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("secondary", secondary_bus), StatusCode::OK);
    ASSERT_EQ(adapter.connectSensorInterface(sensor_interface), StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    bool published = false;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
        transmitCompleteFrame(primary_bus, 0.0);
        transmitCompleteFrame(secondary_bus, 1.0);
        const auto data = sensor_interface->getSensorData();
        const auto& status = data.state.sensor_status;
        if (status.aoa_primary_reading_available &&
            status.aoa_secondary_reading_available &&
            status.aoa_primary_sensor_id == "AOA_PROBE_A" &&
            status.aoa_secondary_sensor_id == "AOA_PROBE_B" &&
            status.aoa_primary_timestamp != ap::TimePoint{} &&
            status.aoa_secondary_timestamp != ap::TimePoint{}) {
            published = true;
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(published);

    const auto published_data = sensor_interface->getSensorData();
    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    ASSERT_EQ(sps.update(published_data.state), StatusCode::OK);

    const auto voting = sps.getAoASensorVotingResult();
    EXPECT_EQ(voting.valid_sensor_count, 2);
    EXPECT_TRUE(voting.primary_contributed);
    EXPECT_TRUE(voting.secondary_contributed);
    const auto fused = sps.getFusedSensorData();
    std::vector<ap::SPSSensorChannelData> physical_channels;
    for (const auto& channel : fused.aoa_channels) {
        if (channel.source_type == ap::SPSSensorSource::PRIMARY ||
            channel.source_type == ap::SPSSensorSource::SECONDARY) {
            physical_channels.push_back(channel);
        }
    }
    ASSERT_EQ(physical_channels.size(), 2U);
    EXPECT_EQ(physical_channels[0].sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(physical_channels[1].sensor_id, "AOA_PROBE_B");
    EXPECT_TRUE(physical_channels[0].is_valid);
    EXPECT_TRUE(physical_channels[1].is_valid);
    EXPECT_DOUBLE_EQ(physical_channels[0].filtered_value, 0.0);
    EXPECT_NEAR(physical_channels[1].filtered_value, 1.0, 0.01);
    EXPECT_GT(physical_channels[0].quality_factor, 0.0);
    EXPECT_GT(physical_channels[1].quality_factor, 0.0);
    EXPECT_EQ(physical_channels[0].timestamp,
              published_data.state.sensor_status.aoa_primary_timestamp);
    EXPECT_EQ(physical_channels[1].timestamp,
              published_data.state.sensor_status.aoa_secondary_timestamp);

    const auto primary_source = adapter.getValidatedSensorDataForSource("primary");
    const auto secondary_source = adapter.getValidatedSensorDataForSource("secondary");
    ASSERT_TRUE(primary_source.has_value());
    ASSERT_TRUE(secondary_source.has_value());
    EXPECT_NE(primary_source->state.sensor_status.aoa_primary_timestamp,
              ap::TimePoint{});
    EXPECT_NE(secondary_source->state.sensor_status.aoa_primary_timestamp,
              ap::TimePoint{});
    ap::DataFusionManager fusion_manager;
    ASSERT_EQ(fusion_manager.initialize(), StatusCode::OK);
    std::vector<ap::DataFusionManager::SensorChannelInput> fusion_inputs(2);
    fusion_inputs[0].source_id = "primary";
    fusion_inputs[0].physical_aoa_sensor_id = "AOA_PROBE_A";
    fusion_inputs[0].sensor_data = *primary_source;
    fusion_inputs[0].valid = true;
    fusion_inputs[1].source_id = "secondary";
    fusion_inputs[1].physical_aoa_sensor_id = "AOA_PROBE_B";
    fusion_inputs[1].sensor_data = *secondary_source;
    fusion_inputs[1].valid = true;
    ASSERT_EQ(fusion_manager.updateWithIndependentSources(fusion_inputs),
              StatusCode::OK);
    const auto fused_state = fusion_manager.getFusedState();
    EXPECT_EQ(fused_state.sensor_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(fused_state.sensor_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_EQ(fused_state.sensor_status.aoa_primary_timestamp,
              primary_source->state.sensor_status.aoa_primary_timestamp);
    EXPECT_EQ(fused_state.sensor_status.aoa_secondary_timestamp,
              secondary_source->state.sensor_status.aoa_primary_timestamp);
    EXPECT_FALSE(fused_state.sensor_status.aoa_tertiary_valid);
    EXPECT_FALSE(fused_state.sensor_status.aoa_tertiary_reading_available);

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, MissingAndStaleSamplesDoNotFillRegisteredAoASlots) {
    SensorInterface sensor_interface;
    registerAoAInputs(sensor_interface, "AOA_PROBE_A", "AOA_PROBE_B");
    auto now = std::chrono::steady_clock::now();
    const auto first_sample = makeAoASample("secondary", 3.0, 0.8, now);
    auto fused = makeAoAState(3.0, now);
    ASSERT_EQ(sensor_interface.updateFromRedundantSources({first_sample}, fused),
              StatusCode::OK);

    auto state = sensor_interface.getSensorData().state;
    EXPECT_EQ(state.sensor_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(state.sensor_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_FALSE(state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(state.sensor_status.aoa_secondary_reading_available);
    EXPECT_TRUE(state.sensor_status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(state.sensor_status.aoa_secondary_deg, 3.0);

    now = std::chrono::steady_clock::now();
    const auto stale_primary = makeAoASample(
        "primary", 0.0, 0.9, now - 250ms);
    const auto fresh_secondary = makeAoASample("secondary", 4.0, 0.7, now);
    fused = makeAoAState(2.0, now);
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {stale_primary, fresh_secondary}, fused), StatusCode::OK);
    state = sensor_interface.getSensorData().state;
    EXPECT_FALSE(state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(state.sensor_status.aoa_primary_valid);
    EXPECT_EQ(state.sensor_status.aoa_primary_timestamp, now - 250ms);
    EXPECT_TRUE(state.sensor_status.aoa_secondary_reading_available);
    EXPECT_TRUE(state.sensor_status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(state.sensor_status.aoa_secondary_deg, 4.0);

    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    ASSERT_EQ(sps.update(state), StatusCode::OK);
    EXPECT_EQ(sps.getAoASensorVotingResult().valid_sensor_count, 1);
}

TEST(ARINC429AoASPSFlowTest, DuplicatePhysicalProbeIdentityProducesOneVote) {
    SensorInterface sensor_interface;
    registerAoAInputs(sensor_interface, "AOA_SHARED_PROBE", "AOA_SHARED_PROBE");
    const auto now = std::chrono::steady_clock::now();
    const auto primary = makeAoASample("primary", 2.0, 0.9, now);
    const auto secondary = makeAoASample("secondary", 2.5, 0.8, now);
    const auto fused = makeAoAState(2.25, now);
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, secondary}, fused), StatusCode::OK);

    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    ASSERT_EQ(sps.update(sensor_interface.getSensorData().state), StatusCode::OK);
    const auto voting = sps.getAoASensorVotingResult();
    EXPECT_EQ(voting.valid_sensor_count, 1);
    EXPECT_TRUE(voting.primary_contributed);
    EXPECT_FALSE(voting.secondary_contributed);
}

TEST(ARINC429AoASPSFlowTest, AoAAggregateRejectionIsNotRestoredAsPhysicalVote) {
    SensorInterface sensor_interface;
    registerAoAInputs(sensor_interface, "AOA_PROBE_A", "AOA_PROBE_B");
    const auto now = std::chrono::steady_clock::now();
    const auto primary = makeAoASample("primary", 2.0, 0.9, now);
    auto rejected_secondary = makeAoASample("secondary", 7.0, 0.8, now);
    rejected_secondary.aoa_rejected = true;
    auto fused = makeAoAState(2.0, now);
    fused.fusion_metadata.rejected_sources.push_back("secondary");
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, rejected_secondary}, fused), StatusCode::OK);

    const auto state = sensor_interface.getSensorData().state;
    EXPECT_TRUE(state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(state.sensor_status.aoa_secondary_reading_available);
    EXPECT_FALSE(state.sensor_status.aoa_secondary_valid);
    EXPECT_EQ(state.sensor_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_NEAR(state.sensor_status.aoa_secondary_deg, 7.0, 0.001);

    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    ASSERT_EQ(sps.update(state), StatusCode::OK);
    EXPECT_EQ(sps.getAoASensorVotingResult().valid_sensor_count, 1);
}
