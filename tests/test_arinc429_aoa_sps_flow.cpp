#include <gtest/gtest.h>
#include <algorithm>
#include "application_sensor_registration.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "data_fusion.h"
#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "multi_fcc_hardware_architecture.h"
#include "sensor_interface.h"
#include "stall_protection.h"
#include "../test/fcc_memory_protection_test_support.h"
#include <chrono>
#include <limits>
#include <memory>
#include <optional>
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
using avionics::ARINC429SSM;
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
                           std::optional<double> angle_of_attack,
                           double airspeed = 215.0, double altitude = 12000.0,
                           double heading = 90.0) {
    ASSERT_EQ(bus->transmitAirspeed(airspeed), StatusCode::OK);
    ASSERT_EQ(bus->transmitAltitude(altitude), StatusCode::OK);
    ASSERT_EQ(bus->transmitAttitude(2.0, 1.0, heading), StatusCode::OK);
    if (angle_of_attack) {
        ASSERT_EQ(bus->transmitAngleOfAttack(*angle_of_attack), StatusCode::OK);
    }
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

ap::AircraftState makeMeasuredAoAState(double angle_of_attack) {
    ap::AircraftState state;
    state.timestamp = std::chrono::steady_clock::now();
    state.airspeed = 180.0;
    state.altitude = 12000.0;
    state.angle_of_attack = angle_of_attack;
    state.sensor_status.any_airspeed_valid = true;
    return state;
}

void setPhysicalAoAProbe(ap::AircraftState& state,
                         std::size_t index,
                         const std::string& sensor_id,
                         double angle_of_attack,
                         bool valid = true) {
    auto channels = state.sensor_status.physicalAoAChannels();
    channels[index].valid = valid;
    channels[index].reading_available = true;
    channels[index].sensor_id = sensor_id;
    channels[index].value = angle_of_attack;
    channels[index].quality = 1.0;
    channels[index].timestamp = state.timestamp;
    state.sensor_status.updateAggregateStatus();
}

void submitTwoAoASamples(ap::StandardSPS& sps, ap::AircraftState& state) {
    const auto now = std::chrono::steady_clock::now();
    for (const auto sample : {now - 20ms, now}) {
        state.timestamp = sample;
        for (const auto& channel : state.sensor_status.physicalAoAChannels()) {
            if (channel.reading_available) channel.timestamp = sample;
        }
        ASSERT_EQ(sps.update(state), StatusCode::OK);
        if (sample != now) EXPECT_FALSE(sps.getStickPusherStatus().active);
    }
}

class PredictiveTestSPS final : public ap::StandardSPS {
public:
    using ap::StandardSPS::StandardSPS;

    void forcePrediction(double predicted_margin) {
        state_ = ap::StallProtectionState::NORMAL;
        predicted_stall_ = true;
        predicted_time_to_stall_sec_ = 0.0;
        prediction_confidence_ = 1.0;
        predicted_aoa_margin_ = predicted_margin;
    }
};

}

TEST(ARINC429AoASPSFlowTest, CurrentFusionSnapshotPreservesRegisteredProbeSlots) {
    RecordProperty("requirements", "IR-SIF-03 SR-SIF-06");
    auto sensor_interface = std::make_shared<SensorInterface>();
    registerAoAInputs(*sensor_interface, "AOA_PROBE_A", "AOA_PROBE_B");

    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = 80ms;
    ARINC429SensorInputAdapter adapter(adapter_config);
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

    const auto empty_snapshot = adapter.getCurrentSensorData();
    EXPECT_FALSE(empty_snapshot.sensor_data.state.sensor_status.aoa_primary_valid);
    EXPECT_FALSE(empty_snapshot.sensor_data.state.sensor_status.aoa_secondary_valid);
    EXPECT_FALSE(empty_snapshot.sensor_data.state.sensor_status.any_aoa_valid);

    const auto wait_for_snapshot = [&](double primary_aoa, double secondary_aoa,
                                       double primary_heading = 90.0,
                                       double secondary_heading = 90.0) {
        ARINC429SensorInputAdapter::SensorDataMapping snapshot;
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            transmitCompleteFrame(primary_bus, primary_aoa, 215.0, 12000.0,
                                  primary_heading);
            transmitCompleteFrame(secondary_bus, secondary_aoa, 215.0, 12000.0,
                                  secondary_heading);
            snapshot = adapter.getCurrentSensorData();
            const auto& status = snapshot.sensor_data.state.sensor_status;
            if (status.aoa_primary_reading_available &&
                status.aoa_secondary_reading_available &&
                std::abs(status.aoa_primary_deg - primary_aoa) < 0.1 &&
                std::abs(status.aoa_secondary_deg - secondary_aoa) < 0.1) {
                return snapshot;
            }
            std::this_thread::sleep_for(10ms);
        }
        return adapter.getCurrentSensorData();
    };

    auto snapshot = wait_for_snapshot(4.0, 6.0, 359.5, 0.5);
    const auto& initial_status = snapshot.sensor_data.state.sensor_status;
    ASSERT_TRUE(initial_status.aoa_primary_reading_available);
    ASSERT_TRUE(initial_status.aoa_secondary_reading_available);
    EXPECT_EQ(initial_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(initial_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_TRUE(initial_status.aoa_primary_valid);
    EXPECT_TRUE(initial_status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(initial_status.aoa_primary_deg, 4.0);
    EXPECT_DOUBLE_EQ(initial_status.aoa_secondary_deg, 6.0);
    EXPECT_NE(initial_status.aoa_primary_timestamp, ap::TimePoint{});
    EXPECT_NE(initial_status.aoa_secondary_timestamp, ap::TimePoint{});
    EXPECT_NE(initial_status.aoa_primary_timestamp,
              initial_status.aoa_secondary_timestamp);
    EXPECT_EQ(initial_status.countValidPhysicalAoASensors(), 2);
    EXPECT_FALSE(snapshot.sensor_data.aoa_valid);
    EXPECT_FALSE(snapshot.aoa_from_arinc);
    EXPECT_TRUE(snapshot.sensor_data.attitude_valid);
    EXPECT_NEAR(std::remainder(snapshot.sensor_data.state.heading, 360.0), 0.0, 0.1);

    snapshot = wait_for_snapshot(4.4, 4.8);
    ASSERT_TRUE(snapshot.sensor_data.aoa_valid);
    EXPECT_TRUE(snapshot.aoa_from_arinc);
    EXPECT_NEAR(snapshot.sensor_data.state.angle_of_attack, 4.6, 0.1);
    EXPECT_TRUE(snapshot.sensor_data.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(snapshot.sensor_data.state.sensor_status.aoa_secondary_valid);

    const auto quiet_bus_deadline = std::chrono::steady_clock::now() + 120ms;
    while (std::chrono::steady_clock::now() < quiet_bus_deadline) {
        transmitCompleteFrame(secondary_bus, 6.0);
        std::this_thread::sleep_for(10ms);
    }
    snapshot = adapter.getCurrentSensorData();
    const auto& quiet_status = snapshot.sensor_data.state.sensor_status;
    EXPECT_EQ(quiet_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(quiet_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_FALSE(quiet_status.aoa_primary_reading_available);
    EXPECT_FALSE(quiet_status.aoa_primary_valid);
    EXPECT_TRUE(quiet_status.aoa_secondary_reading_available);
    EXPECT_TRUE(quiet_status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(quiet_status.aoa_secondary_deg, 6.0);

    snapshot = wait_for_snapshot(35.0, 5.0);
    EXPECT_TRUE(snapshot.sensor_data.state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(snapshot.sensor_data.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(snapshot.sensor_data.state.sensor_status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(snapshot.sensor_data.state.sensor_status.aoa_primary_deg, 35.0);
    EXPECT_DOUBLE_EQ(snapshot.sensor_data.state.sensor_status.aoa_secondary_deg, 5.0);
    ASSERT_TRUE(snapshot.sensor_data.aoa_valid);
    EXPECT_DOUBLE_EQ(snapshot.sensor_data.state.angle_of_attack, 5.0);
    EXPECT_TRUE(snapshot.sensor_data.state.sensor_status.aoa_degraded);

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, TwoActiveBusesReachSpsAsIndependentAoASources) {
    RecordProperty("requirements", "IR-SP-01 SR-SP-05");
    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    ap::FlightControlComputer fcc(50.0);
    ap::StandardSPS direct_input_sps(ap::AircraftConfiguration{});
    initializeSps(direct_input_sps);
    ap::FlightControlComputer single_source_fcc(50.0);
    ap::StandardSPS single_source_sps(ap::AircraftConfiguration{});
    initializeSps(single_source_sps);
    ap::DataFusionManager fusion_manager;
    ASSERT_EQ(fusion_manager.initialize(), StatusCode::OK);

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
    ASSERT_TRUE(primary_source->state.sensor_status.aoa_primary_reading_available);
    ASSERT_TRUE(secondary_source->state.sensor_status.aoa_primary_reading_available);
    EXPECT_EQ(primary_source->state.sensor_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(secondary_source->state.sensor_status.aoa_primary_sensor_id, "AOA_PROBE_B");
    EXPECT_NE(primary_source->state.sensor_status.aoa_primary_timestamp,
              ap::TimePoint{});
    EXPECT_NE(secondary_source->state.sensor_status.aoa_primary_timestamp,
              ap::TimePoint{});

    SensorData accepted_sample;
    ASSERT_EQ(fcc.updateRedundantSensorData(
                  {*primary_source, *secondary_source}, &accepted_sample),
              StatusCode::OK);
    const auto& accepted_aoa_status = accepted_sample.state.sensor_status;
    EXPECT_TRUE(accepted_aoa_status.aoa_primary_reading_available);
    EXPECT_TRUE(accepted_aoa_status.aoa_secondary_reading_available);
    EXPECT_TRUE(accepted_aoa_status.aoa_primary_valid);
    EXPECT_TRUE(accepted_aoa_status.aoa_secondary_valid);
    EXPECT_EQ(accepted_aoa_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(accepted_aoa_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_DOUBLE_EQ(accepted_aoa_status.aoa_primary_deg, 0.0);
    EXPECT_NEAR(accepted_aoa_status.aoa_secondary_deg, 1.0, 0.01);

    ASSERT_EQ(direct_input_sps.update(accepted_sample.state), StatusCode::OK);
    const auto direct_input_vote = direct_input_sps.getAoASensorVotingResult();
    EXPECT_EQ(direct_input_vote.valid_sensor_count, 2);
    EXPECT_TRUE(direct_input_vote.primary_contributed);
    EXPECT_TRUE(direct_input_vote.secondary_contributed);

    auto rejected_primary = *primary_source;
    rejected_primary.fusion_metadata.valid = false;
    rejected_primary.state.sensor_status.aoa_primary_valid = false;
    SensorData single_source_accepted;
    ASSERT_EQ(single_source_fcc.updateRedundantSensorData(
                  {rejected_primary, *secondary_source}, &single_source_accepted),
              StatusCode::OK);
    EXPECT_FALSE(single_source_accepted.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(single_source_accepted.state.sensor_status.aoa_secondary_valid);

    ASSERT_EQ(single_source_sps.update(single_source_accepted.state), StatusCode::OK);
    const auto single_source_vote = single_source_sps.getAoASensorVotingResult();
    EXPECT_EQ(single_source_vote.valid_sensor_count, 1);
    EXPECT_FALSE(single_source_vote.primary_contributed);
    EXPECT_TRUE(single_source_vote.secondary_contributed);

    std::vector<ap::DataFusionManager::SensorChannelInput> fusion_inputs(2);
    fusion_inputs[0].source_id = "primary";
    fusion_inputs[0].physical_aoa_sensor_id = primary_source->state.sensor_status.aoa_primary_sensor_id;
    fusion_inputs[0].sensor_data = *primary_source;
    fusion_inputs[0].valid = true;
    fusion_inputs[1].source_id = "secondary";
    fusion_inputs[1].physical_aoa_sensor_id = secondary_source->state.sensor_status.aoa_primary_sensor_id;
    fusion_inputs[1].sensor_data = *secondary_source;
    fusion_inputs[1].valid = true;
    // Keep each probe independent of the aggregate angle carried on its bus.
    fusion_inputs[0].sensor_data.state.sensor_status.aoa_primary_deg += 0.25;
    ASSERT_EQ(fusion_manager.updateWithIndependentSources(fusion_inputs),
              StatusCode::OK);
    const auto fused_state = fusion_manager.getFusedState();
    EXPECT_EQ(fused_state.sensor_status.aoa_primary_sensor_id, "AOA_PROBE_A");
    EXPECT_EQ(fused_state.sensor_status.aoa_secondary_sensor_id, "AOA_PROBE_B");
    EXPECT_DOUBLE_EQ(fused_state.sensor_status.aoa_primary_deg,
                     primary_source->state.sensor_status.aoa_primary_deg + 0.25);
    EXPECT_DOUBLE_EQ(fused_state.sensor_status.aoa_secondary_deg,
                     secondary_source->state.sensor_status.aoa_primary_deg);
    EXPECT_EQ(fused_state.sensor_status.aoa_primary_timestamp,
              primary_source->state.sensor_status.aoa_primary_timestamp);
    EXPECT_EQ(fused_state.sensor_status.aoa_secondary_timestamp,
              secondary_source->state.sensor_status.aoa_primary_timestamp);
    EXPECT_FALSE(fused_state.sensor_status.aoa_tertiary_valid);
    EXPECT_FALSE(fused_state.sensor_status.aoa_tertiary_reading_available);

    auto aggregate_only_inputs = fusion_inputs;
    for (auto& input : aggregate_only_inputs) {
        input.sensor_data.state.sensor_status.aoa_primary_reading_available = false;
    }
    ap::DataFusionManager aggregate_only_fusion_manager;
    ASSERT_EQ(aggregate_only_fusion_manager.initialize(), StatusCode::OK);
    ASSERT_EQ(aggregate_only_fusion_manager.updateWithIndependentSources(
                  aggregate_only_inputs), StatusCode::OK);
    const auto aggregate_only_state = aggregate_only_fusion_manager.getFusedState();
    EXPECT_FALSE(aggregate_only_state.sensor_status.aoa_primary_valid);
    EXPECT_FALSE(aggregate_only_state.sensor_status.aoa_secondary_valid);
    EXPECT_FALSE(aggregate_only_state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(aggregate_only_state.sensor_status.aoa_secondary_reading_available);
    EXPECT_EQ(aggregate_only_state.sensor_status.countValidPhysicalAoASensors(), 0);
    EXPECT_TRUE(aggregate_only_state.sensor_status.aoa_computed_valid);
    EXPECT_TRUE(aggregate_only_state.sensor_status.any_aoa_valid);

    const auto verify_untraceable_angle = [&](auto inputs) {
        ap::DataFusionManager manager;
        ASSERT_EQ(manager.initialize(), StatusCode::OK);
        ASSERT_EQ(manager.updateWithIndependentSources(inputs), StatusCode::OK);
        const auto status = manager.getFusedState().sensor_status;
        EXPECT_EQ(status.countValidPhysicalAoASensors(), 0);
        EXPECT_FALSE(status.aoa_computed_valid);
        EXPECT_FALSE(status.any_aoa_valid);
    };
    auto mismatched_identity = aggregate_only_inputs;
    mismatched_identity[0].sensor_data.state.sensor_status.aoa_primary_sensor_id =
        "UNREGISTERED_PROBE";
    ASSERT_NO_FATAL_FAILURE(verify_untraceable_angle(mismatched_identity));
    auto expired_reading = aggregate_only_inputs;
    expired_reading[1].sensor_data.state.sensor_status.aoa_primary_timestamp =
        std::chrono::steady_clock::now() - 1s;
    ASSERT_NO_FATAL_FAILURE(verify_untraceable_angle(expired_reading));

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, CriticalAoARequiresDistinctFreshProbeSamplesBeforePusher) {
    RecordProperty("requirements", "SR-SP-05 PR-SP-03 IR-SP-01");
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

    const auto transmitCriticalFrame = [&] {
        transmitCompleteFrame(primary_bus, 20.0);
        transmitCompleteFrame(secondary_bus, 20.0);
    };
    const auto waitForFreshCriticalSnapshot = [&](ap::TimePoint after)
        -> std::optional<ap::AircraftState> {
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        const auto minimum_sample_time = after == ap::TimePoint{}
            ? ap::TimePoint{}
            : after + 20ms;
        while (std::chrono::steady_clock::now() < deadline) {
            transmitCriticalFrame();
            const auto data = sensor_interface->getSensorData();
            const auto& status = data.state.sensor_status;
            if (status.aoa_primary_reading_available &&
                status.aoa_secondary_reading_available &&
                status.aoa_primary_valid && status.aoa_secondary_valid &&
                status.aoa_primary_timestamp != ap::TimePoint{} &&
                status.aoa_secondary_timestamp != ap::TimePoint{} &&
                status.aoa_primary_timestamp >= minimum_sample_time &&
                status.aoa_secondary_timestamp >= minimum_sample_time &&
                status.aoa_primary_deg >= 20.0 &&
                status.aoa_secondary_deg >= 20.0) {
                return data.state;
            }
            std::this_thread::sleep_for(2ms);
        }
        return std::nullopt;
    };

    ap::StandardSPS sps(ap::AircraftConfiguration{});
    initializeSps(sps);
    auto first_snapshot = waitForFreshCriticalSnapshot(ap::TimePoint{});
    ASSERT_TRUE(first_snapshot.has_value())
        << "No fresh critical probe snapshot arrived before the deadline";
    auto first_state = *first_snapshot;
    ASSERT_TRUE(first_state.sensor_status.aoa_primary_valid);
    ASSERT_TRUE(first_state.sensor_status.aoa_secondary_valid);
    ASSERT_EQ(first_state.sensor_status.countValidPhysicalAoASensors(), 2);
    first_state.control_column_position = 0.0;
    ASSERT_EQ(sps.update(first_state), StatusCode::OK);
    EXPECT_EQ(sps.getState(), ap::StallProtectionState::STALLED);
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_FALSE(sps.getStickPusherStatus().active);

    std::this_thread::sleep_for(25ms);
    auto second_snapshot = waitForFreshCriticalSnapshot(
        std::max(first_state.sensor_status.aoa_primary_timestamp,
                 first_state.sensor_status.aoa_secondary_timestamp));
    ASSERT_TRUE(second_snapshot.has_value())
        << "No second critical probe snapshot arrived 20 ms after the first";
    auto second_state = *second_snapshot;
    second_state.control_column_position = 0.0;
    ASSERT_EQ(sps.update(second_state), StatusCode::OK);
    EXPECT_EQ(sps.getState(), ap::StallProtectionState::STALLED);
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_TRUE(sps.getStickPusherStatus().active);

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, PartialHeadingDoesNotMarkAttitudeComplete) {
    RecordProperty("requirements", "IR-SIF-03 SR-SIF-06");
    ARINC429SensorInputAdapter adapter;
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(bus_config));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("partial_attitude", bus), StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() + 1s;
    ARINC429SensorInputAdapter::SensorDataMapping snapshot;
    while (std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(bus->transmitLabel(
                      ARINC429Label::PITCH_ANGLE,
                      ARINC429Interface::encodeFloatToARINC429(2.0F)), StatusCode::OK);
        ASSERT_EQ(bus->transmitLabel(
                      ARINC429Label::ROLL_ANGLE,
                      ARINC429Interface::encodeFloatToARINC429(1.0F)), StatusCode::OK);
        snapshot = adapter.getCurrentSensorData();
        if (snapshot.pitch_from_arinc && snapshot.roll_from_arinc) break;
        std::this_thread::sleep_for(5ms);
    }

    EXPECT_TRUE(snapshot.pitch_from_arinc);
    EXPECT_TRUE(snapshot.roll_from_arinc);
    EXPECT_FALSE(snapshot.heading_from_arinc);
    EXPECT_FALSE(snapshot.attitude_from_arinc);
    EXPECT_FALSE(snapshot.sensor_data.attitude_valid);

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, AoASourcesExpireAndRecoverIndependentlyAtAdapterLimit) {
    RecordProperty("requirements", "FR-SIF-06");
    auto sensor_interface = std::make_shared<SensorInterface>();
    registerAoAInputs(*sensor_interface, "AOA_PROBE_A", "AOA_PROBE_B");

    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = 80ms;
    ARINC429SensorInputAdapter adapter(adapter_config);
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

    const auto status_for = [&](const std::string& source_id) {
        const auto statuses = sensor_interface->getSensorSourceRuntimeStatus();
        const auto found = std::find_if(statuses.begin(), statuses.end(),
            [&](const auto& value) { return value.source_id == source_id; });
        return found == statuses.end()
            ? SensorInterface::SensorSourceRuntimeStatus{}
            : *found;
    };
    const auto wait_until = [](auto&& ready) {
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (ready()) return true;
            std::this_thread::sleep_for(2ms);
        }
        return ready();
    };

    transmitCompleteFrame(primary_bus, 2.0);
    transmitCompleteFrame(secondary_bus, 3.0);
    ASSERT_TRUE(wait_until([&] {
        return status_for("primary_aoa").valid &&
               status_for("secondary_aoa").valid;
    }));
    EXPECT_EQ(status_for("primary_aoa").freshness_timeout, 80ms);
    const auto primary_last_measurement = status_for("primary_aoa").last_update;
    const auto secondary_last_measurement = status_for("secondary_aoa").last_update;

    for (int frame = 0; frame < 14; ++frame) {
        transmitCompleteFrame(primary_bus, std::nullopt);
        transmitCompleteFrame(secondary_bus, std::nullopt);
        std::this_thread::sleep_for(10ms);
    }

    EXPECT_FALSE(status_for("primary_aoa").fresh);
    EXPECT_FALSE(status_for("secondary_aoa").fresh);
    EXPECT_FALSE(status_for("primary_aoa").valid);
    EXPECT_FALSE(status_for("secondary_aoa").valid);
    EXPECT_EQ(status_for("primary_aoa").last_update, primary_last_measurement);
    EXPECT_EQ(status_for("secondary_aoa").last_update, secondary_last_measurement);
    EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
    EXPECT_FALSE(adapter.getValidatedSensorDataForSource("secondary"));
    const auto expired_data = sensor_interface->getSensorData();
    EXPECT_TRUE(expired_data.airspeed_valid);
    EXPECT_FALSE(expired_data.aoa_valid);
    EXPECT_TRUE(expired_data.state.sensor_status.all_aoa_invalid);

    ASSERT_EQ(primary_bus->transmitAngleOfAttack(4.0), StatusCode::OK);
    ASSERT_TRUE(wait_until([&] {
        return status_for("primary_aoa").valid &&
               !status_for("secondary_aoa").valid;
    }));
    const auto recovered_primary_measurement =
        status_for("primary_aoa").last_update;
    for (int frame = 0; frame < 3; ++frame) {
        transmitCompleteFrame(primary_bus, std::nullopt);
        transmitCompleteFrame(secondary_bus, std::nullopt);
        std::this_thread::sleep_for(10ms);
    }

    auto invalid_primary_aoa = avionics::arinc429_utils::encodeAngleOfAttack(5.0);
    invalid_primary_aoa.setSSM(static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST));
    invalid_primary_aoa.calculateParity();
    invalid_primary_aoa.timestamp = std::chrono::steady_clock::now();
    const auto invalid_timestamp = invalid_primary_aoa.timestamp;
    const auto ssm_failures_before = adapter.getLabelStatistics(
        ARINC429Label::ANGLE_OF_ATTACK).ssm_failures.load();
    ASSERT_EQ(primary_bus->transmitWord(invalid_primary_aoa), StatusCode::OK);
    ASSERT_TRUE(wait_until([&] {
        return adapter.getLabelStatistics(ARINC429Label::ANGLE_OF_ATTACK)
                   .ssm_failures.load() > ssm_failures_before &&
               !status_for("primary_aoa").valid;
    }));
    EXPECT_FALSE(status_for("primary_aoa").valid);
    EXPECT_FALSE(status_for("primary_aoa").fresh);
    EXPECT_EQ(status_for("primary_aoa").last_update,
              recovered_primary_measurement);

    auto delayed_normal_aoa = avionics::arinc429_utils::encodeAngleOfAttack(6.0);
    delayed_normal_aoa.timestamp = invalid_timestamp - 1ms;
    ASSERT_EQ(primary_bus->transmitWord(delayed_normal_aoa), StatusCode::OK);
    std::this_thread::sleep_for(30ms);
    EXPECT_FALSE(status_for("primary_aoa").valid);
    EXPECT_FALSE(status_for("secondary_aoa").valid);

    ASSERT_EQ(primary_bus->transmitAngleOfAttack(6.0), StatusCode::OK);
    ASSERT_TRUE(wait_until([&] {
        return status_for("primary_aoa").valid &&
               !status_for("secondary_aoa").valid;
    }));

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, RuntimeStatusExpiresWithoutAnotherPublication) {
    RecordProperty("requirements", "FR-SIF-06");
    SensorInterface sensor_interface;
    registerAoAInputs(sensor_interface, "AOA_PROBE_A", "AOA_PROBE_B");
    const auto timestamp = std::chrono::steady_clock::now();
    auto primary = makeAoASample("primary", 2.0, 1.0, timestamp);
    auto secondary = makeAoASample("secondary", 3.0, 1.0, timestamp);
    primary.freshness_timeout = 40ms;
    secondary.freshness_timeout = 40ms;
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, secondary}, makeAoAState(2.5, timestamp)),
              StatusCode::OK);

    std::this_thread::sleep_for(60ms);
    const auto statuses = sensor_interface.getSensorSourceRuntimeStatus();
    ASSERT_EQ(statuses.size(), 2U);
    for (const auto& status : statuses) {
        EXPECT_FALSE(status.fresh);
        EXPECT_FALSE(status.valid);
        EXPECT_EQ(status.last_update, timestamp);
        EXPECT_EQ(status.freshness_timeout, 40ms);
    }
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

    // Allow one degree of motion at the configured limit of five degrees per second.
    std::this_thread::sleep_until(now + 200ms);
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

TEST(ARINC429AoASPSFlowTest, CompleteAoALossUsesFreshAirspeedInEveryFCCMode) {
    RecordProperty("requirements", "FR-SIF-07 FR-SIF-08 DR-SP-04 SR-SP-07");

    for (const auto connection : {
             ARINC429SensorInputAdapter::FCCConnection::DIRECT_INPUT,
             ARINC429SensorInputAdapter::FCCConnection::MONITORING_ONLY,
             ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION}) {
        SCOPED_TRACE(static_cast<int>(connection));

        ARINC429SensorInputAdapter::Config adapter_config;
        adapter_config.authoritative_source_priority = {"primary", "secondary"};
        adapter_config.stale_data_timeout = 75ms;
        ARINC429SensorInputAdapter adapter(adapter_config);
        ASSERT_EQ(adapter.initialize(), StatusCode::OK);

        const std::vector<std::string> source_ids = {"primary", "secondary"};
        auto provider = ap::createSimulationFCCHardwareConfigurationProvider();
        ASSERT_NE(provider, nullptr);
        std::vector<ap::FCCHardwareConfig> channel_configs;
        ASSERT_EQ(provider->createChannels(
                      ap::AircraftConfiguration{}, 50.0, source_ids, channel_configs),
                  StatusCode::OK);
        auto architecture = std::make_shared<ap::MultiFCCHardwareArchitecture>(
            2, ap::FCCHardwareExecutionMode::SIMULATION);
        ASSERT_EQ(architecture->initialize(channel_configs), StatusCode::OK);

        auto fcc = std::make_shared<ap::FlightControlComputer>(50.0);
        ASSERT_EQ(fcc->setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
        ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));
        auto fep = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
        ASSERT_EQ(fep->initialize(), StatusCode::OK);
        fep->setRedundantMonitoringEnabled(true);
        fcc->setFEP(fep);
        auto sps = std::make_shared<ap::StandardSPS>(ap::AircraftConfiguration{});
        initializeSps(*sps);
        fcc->setSPS(sps);
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
        fcc->setTargets(12000.0, 90.0);

        auto sensor_interface = std::make_shared<SensorInterface>();
        ASSERT_EQ(ap::registerApplicationBusSensors(
                      *sensor_interface, "primary", "secondary",
                      "AOA_PROBE_A", "AOA_PROBE_B"), StatusCode::OK);
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter.connectSensorInterface(sensor_interface), StatusCode::OK);
        ASSERT_EQ(adapter.connectFCC(fcc, connection), StatusCode::OK);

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
        ASSERT_EQ(adapter.startReception(), StatusCode::OK);

        ap::DataFusionManager fusion_manager;
        ASSERT_EQ(fusion_manager.initialize(), StatusCode::OK);
        ap::TimePoint last_publication{};
        const auto flight_start = std::chrono::steady_clock::now();
        // Start clear of the temperature adjusted stall warning and its hysteresis.
        constexpr double initial_cruise_speed = 155.0;
        double airspeed = initial_cruise_speed;
        const auto feed = [&](std::chrono::milliseconds duration, double target_airspeed,
                              std::optional<double> aoa) {
            const auto start = std::chrono::steady_clock::now();
            const auto deadline = start + duration;
            const double initial_airspeed = airspeed;
            do {
                const auto now = std::chrono::steady_clock::now();
                const double fraction = std::chrono::duration<double>(now - start) / duration;
                airspeed = initial_airspeed + (target_airspeed - initial_airspeed) * fraction;
                const double altitude = 12000.0 +
                    10.0 * std::chrono::duration<double>(now - flight_start).count();
                transmitCompleteFrame(primary_bus, aoa, airspeed, altitude);
                transmitCompleteFrame(secondary_bus, aoa, airspeed, altitude);
                std::this_thread::sleep_for(10ms);
                if (connection == ARINC429SensorInputAdapter::FCCConnection::DIRECT_INPUT) continue;
                const auto acquisition =
                    connection == ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION
                        ? adapter.acquireForFusion() : adapter.getValidatedAcquisition();
                if (!acquisition || acquisition->size() != 2) continue;
                const auto& first = (*acquisition)[0];
                const auto& second = (*acquisition)[1];
                const auto newest = std::max(first.timestamp, second.timestamp);
                if (newest <= last_publication) continue;
                const auto result = fusion_manager.updateWithIndependentSources({
                    {"primary", first, first.fusion_metadata.valid, "AOA_PROBE_A"},
                    {"secondary", second, second.fusion_metadata.valid, "AOA_PROBE_B"}});
                if (result != StatusCode::OK) continue;
                const auto publication = fusion_manager.getLatestPublishedState();
                ASSERT_TRUE(publication);
                if (adapter.updateFCCWithPublishedState(*publication, acquisition) == StatusCode::OK) {
                    last_publication = newest;
                }
            } while (std::chrono::steady_clock::now() < deadline);
        };

        ASSERT_EQ(architecture->startAll(), StatusCode::OK);
        feed(120ms, initial_cruise_speed, 3.0);
        ASSERT_GT(adapter.getComplianceStatus().total_fcc_updates, 0U);
        ASSERT_EQ(fcc->start(), StatusCode::OK);
        feed(200ms, initial_cruise_speed, 3.0);
        ASSERT_EQ(sps->getState(), ap::StallProtectionState::NORMAL);
        EXPECT_GT(sps->getAoAMargin(), 0.0);

        feed(160ms, initial_cruise_speed, std::nullopt);
        const auto complete_updates = adapter.getComplianceStatus().total_fcc_updates;
        EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
        EXPECT_FALSE(adapter.getValidatedSensorDataForSource("secondary"));
        EXPECT_FALSE(adapter.getValidatedAcquisition());
        EXPECT_FALSE(fcc->getPublishedAircraftState());
        EXPECT_EQ(sps->getState(), ap::StallProtectionState::NORMAL);
        auto remaining_protection = fep->getFusedSensorValues();
        EXPECT_TRUE(remaining_protection.airspeed_valid);
        EXPECT_FALSE(remaining_protection.aoa_valid);
        EXPECT_TRUE(remaining_protection.bank_angle_valid);
        EXPECT_NEAR(remaining_protection.airspeed_kts,
                    sensor_interface->getSensorData().state.airspeed, 0.1);

        // Keep both ramps below the airspeed validation limit of 20 knots per second.
        constexpr auto speed_change_time = 4s;
        feed(speed_change_time, 88.0, std::nullopt);
        EXPECT_EQ(adapter.getComplianceStatus().total_fcc_updates, complete_updates);
        EXPECT_TRUE(sensor_interface->getSensorData().state.sensor_status.all_aoa_invalid);
        EXPECT_EQ(sps->getAoASensorVotingResult().valid_sensor_count, 0);
        EXPECT_LT(sps->getAoAMargin(), 0.0)
            << "Bus airspeed " << adapter.getCurrentSensorData().sensor_data.state.airspeed
            << ", validated airspeed " << sensor_interface->getSensorData().state.airspeed
            << ", SPS updates " << sps->getPerformanceMetrics().at("total_updates");
        EXPECT_GE(sps->getState(), ap::StallProtectionState::STALL_WARNING);
        EXPECT_TRUE(sps->getStickShakerStatus().active);
        EXPECT_FALSE(sps->getStickPusherStatus().active);

        feed(speed_change_time, initial_cruise_speed, std::nullopt);
        EXPECT_GT(sps->getAoAMargin(), 0.0);
        feed(350ms, initial_cruise_speed, 3.0);
        EXPECT_GT(adapter.getComplianceStatus().total_fcc_updates, complete_updates);
        EXPECT_EQ(sps->getState(), ap::StallProtectionState::NORMAL);
        EXPECT_FALSE(sps->getStickPusherStatus().active);

        ASSERT_EQ(fcc->stop(), StatusCode::OK);
        feed(500ms, initial_cruise_speed - 5.0, std::nullopt);
        feed(120ms, initial_cruise_speed - 5.0, std::nullopt);
        remaining_protection = fep->getFusedSensorValues();
        EXPECT_TRUE(remaining_protection.airspeed_valid);
        EXPECT_FALSE(remaining_protection.aoa_valid);
        EXPECT_NEAR(remaining_protection.airspeed_kts,
                    sensor_interface->getSensorData().state.airspeed, 0.1);
        EXPECT_FALSE(fcc->getPublishedAircraftState());

        EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
        EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
        EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
        EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
    }
}

TEST(ARINC429AoASPSFlowTest, DirectAoALossFeedsOnlyFreshAirspeedWarning) {
    RecordProperty("requirements", "FR-SP-02 FR-SP-04 IR-SP-02 DR-SP-04 SR-SP-07");

    auto fcc = std::make_shared<ap::FlightControlComputer>(50.0);
    ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));
    auto sps = std::make_shared<ap::StandardSPS>(ap::AircraftConfiguration{});
    ASSERT_NO_FATAL_FAILURE(initializeSps(*sps));
    fcc->setSPS(sps);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(12000.0, 90.0);

    const auto sample = [](double airspeed, ap::TimePoint timestamp, bool aoa_valid = false) {
        auto data = makeAoAState(
            aoa_valid ? 3.0 : std::numeric_limits<double>::quiet_NaN(), timestamp);
        data.state.airspeed = data.airspeed_knots = airspeed;
        data.aoa_valid = aoa_valid;
        data.rates_valid = true;
        data.state.vstall_current = 130.0;
        return data;
    };
    const auto updates = [&] { return sps->getPerformanceMetrics().at("total_updates"); };
    const auto reject_without_backup = [&](const SensorData& data) {
        const double before = updates();
        EXPECT_EQ(fcc->updateSensorData(data), StatusCode::ERROR_SENSOR_FAILURE);
        std::this_thread::sleep_for(100ms);
        EXPECT_DOUBLE_EQ(updates(), before);
        EXPECT_NE(fcc->getActuatorDelivery().source, ap::FCCActuatorSource::CHANNEL_VOTE);
        EXPECT_FALSE(sps->getStickPusherStatus().active);
    };

    // Both submissions arrive before the first cycle. Only one observation is fresh.
    const auto first = sample(160.0, std::chrono::steady_clock::now());
    const double before = updates();
    ASSERT_EQ(fcc->updateSensorData(first), StatusCode::ERROR_SENSOR_FAILURE);
    ASSERT_EQ(fcc->updateSensorData(first), StatusCode::ERROR_SENSOR_FAILURE);
    ASSERT_EQ(fcc->start(), StatusCode::OK);
    std::this_thread::sleep_for(100ms);
    ASSERT_DOUBLE_EQ(updates(), before + 1.0);
    EXPECT_EQ(sps->getState(), ap::StallProtectionState::NORMAL);
    EXPECT_FALSE(sps->getStickShakerStatus().active);

    reject_without_backup(sample(80.0, std::chrono::steady_clock::now()));
    reject_without_backup(sample(600.0, std::chrono::steady_clock::now()));
    reject_without_backup(sample(160.0, {}));
    reject_without_backup(sample(160.0, std::chrono::steady_clock::now() - 1s));
    auto invalid_speed = sample(120.0, std::chrono::steady_clock::now());
    invalid_speed.airspeed_valid = false;
    reject_without_backup(invalid_speed);

    auto invalid_attitude = sample(160.0, std::chrono::steady_clock::now(), true);
    invalid_attitude.attitude.pitch = invalid_attitude.state.attitude.pitch = 95.0;
    const double before_partial = updates();
    ASSERT_EQ(fcc->updateSensorData(invalid_attitude), StatusCode::ERROR_SENSOR_FAILURE);
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    while (updates() == before_partial && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
    }
    EXPECT_DOUBLE_EQ(updates(), before_partial + 1.0);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_NE(fcc->getActuatorDelivery().source, ap::FCCActuatorSource::CHANNEL_VOTE);

    const auto feed = [&](double from, double to, bool aoa_valid) {
        const auto start = std::chrono::steady_clock::now();
        const auto expected = aoa_valid ? StatusCode::OK : StatusCode::ERROR_SENSOR_FAILURE;
        for (;;) {
            const auto now = std::chrono::steady_clock::now();
            const double fraction = std::min(1.0, std::chrono::duration<double>(now - start) / 2s);
            const double airspeed = from + (to - from) * fraction;
            ASSERT_EQ(fcc->updateSensorData(sample(airspeed, now, aoa_valid)), expected);
            std::this_thread::sleep_for(20ms);
            if (fraction >= 1.0) break;
        }
    };
    ASSERT_NO_FATAL_FAILURE(feed(160.0, 124.0, false));
    EXPECT_EQ(sps->getState(), ap::StallProtectionState::STALL_PROTECTION);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_FALSE(sps->isAutopilotOverrideActive());
    EXPECT_NE(fcc->getActuatorDelivery().source, ap::FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_FALSE(fcc->getAutopilotCommands().valid);

    ASSERT_NO_FATAL_FAILURE(feed(124.0, 160.0, true));
    EXPECT_EQ(sps->getState(), ap::StallProtectionState::NORMAL);
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, PartialAirspeedWarningsSurviveRejectedInertialData) {
    RecordProperty("requirements", "IR-SP-02 DR-SP-04 SR-SP-07");

    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {"primary", "secondary"};
    adapter_config.stale_data_timeout = 75ms;
    ARINC429SensorInputAdapter adapter(adapter_config);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);

    auto fcc = std::make_shared<ap::FlightControlComputer>(50.0);
    ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));
    auto sps = std::make_shared<ap::StandardSPS>(ap::AircraftConfiguration{});
    ASSERT_NO_FATAL_FAILURE(initializeSps(*sps));
    fcc->setSPS(sps);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(12000.0, 90.0);

    auto sensor_interface = std::make_shared<SensorInterface>();
    ASSERT_EQ(ap::registerApplicationBusSensors(
                  *sensor_interface, "primary", "secondary",
                  "AOA_PROBE_A", "AOA_PROBE_B"), StatusCode::OK);
    ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectSensorInterface(sensor_interface), StatusCode::OK);
    ASSERT_EQ(adapter.connectFCC(
                  fcc, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
              StatusCode::OK);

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
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const auto wait_until = [](auto&& ready) {
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (ready()) return true;
            std::this_thread::sleep_for(2ms);
        }
        return ready();
    };
    const auto transmit_airspeed = [&](double airspeed) {
        ASSERT_EQ(primary_bus->transmitAirspeed(airspeed), StatusCode::OK);
        ASSERT_EQ(secondary_bus->transmitAirspeed(airspeed), StatusCode::OK);
    };
    const auto transmit_position = [&](const std::shared_ptr<ARINC429Interface>& bus) {
        ASSERT_EQ(bus->transmitLabel(
                      ARINC429Label::PRESENT_POSITION_LATITUDE,
                      ARINC429Interface::encodeFloatToARINC429(40.0F, 1000.0F)),
                  StatusCode::OK);
        ASSERT_EQ(bus->transmitLabel(
                      ARINC429Label::PRESENT_POSITION_LONGITUDE,
                      ARINC429Interface::encodeFloatToARINC429(-75.0F, 1000.0F)),
                  StatusCode::OK);
    };
    const auto transmit_rejected_inertial_data = [&] {
        ASSERT_EQ(primary_bus->transmitAttitude(200.0, 1.0, 90.0), StatusCode::OK);
        ASSERT_EQ(secondary_bus->transmitAttitude(200.0, 1.0, 90.0), StatusCode::OK);
    };

    transmitCompleteFrame(primary_bus, 3.0, 155.0);
    transmitCompleteFrame(secondary_bus, 3.5, 155.0);
    ASSERT_NO_FATAL_FAILURE(transmit_position(primary_bus));
    ASSERT_NO_FATAL_FAILURE(transmit_position(secondary_bus));
    ASSERT_TRUE(wait_until([&] {
        const auto acquisition = adapter.acquireForFusion();
        return acquisition && acquisition->size() == 2;
    }));
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto expire_other_labels = [&] {
        const auto deadline = std::chrono::steady_clock::now() + 120ms;
        while (std::chrono::steady_clock::now() < deadline) {
            ASSERT_NO_FATAL_FAILURE(transmit_airspeed(155.0));
            adapter.acquireForFusion();
            std::this_thread::sleep_for(10ms);
        }
    };
    ASSERT_NO_FATAL_FAILURE(expire_other_labels());
    auto speed_only_data = sensor_interface->getSensorData();
    EXPECT_TRUE(speed_only_data.airspeed_valid);
    EXPECT_FALSE(speed_only_data.altitude_valid);
    EXPECT_FALSE(speed_only_data.aoa_valid);
    EXPECT_TRUE(speed_only_data.state.sensor_status.all_aoa_invalid);

    const auto feed = [&](std::chrono::milliseconds duration,
                          double initial_airspeed, double target_airspeed) {
        const auto start = std::chrono::steady_clock::now();
        do {
            const auto now = std::chrono::steady_clock::now();
            const double fraction = std::min(
                1.0, std::chrono::duration<double>(now - start) / duration);
            const double airspeed = initial_airspeed +
                (target_airspeed - initial_airspeed) * fraction;
            ASSERT_NO_FATAL_FAILURE(transmit_airspeed(airspeed));
            ASSERT_NO_FATAL_FAILURE(transmit_rejected_inertial_data());
            adapter.acquireForFusion();
            std::this_thread::sleep_for(10ms);
            if (fraction >= 1.0) break;
        } while (true);
    };
    ASSERT_NO_FATAL_FAILURE(feed(4s, 155.0, 88.0));
    const auto runtime_status = sensor_interface->getSensorSourceRuntimeStatus();
    const auto find_source_status = [&](const std::string& source_id) {
        const auto found = std::find_if(runtime_status.begin(), runtime_status.end(),
            [&](const auto& status) { return status.source_id == source_id; });
        return found == runtime_status.end()
            ? SensorInterface::SensorSourceRuntimeStatus{}
            : *found;
    };
    const auto air_data_status = find_source_status("ARINC429_PRIMARY_AIR_DATA");
    const auto inertial_status = find_source_status("ARINC429_PRIMARY_INERTIAL");
    EXPECT_FALSE(air_data_status.valid);
    EXPECT_TRUE(air_data_status.airspeed_valid);
    EXPECT_FALSE(inertial_status.valid);
    EXPECT_GE(sps->getState(), ap::StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_FALSE(fcc->getPublishedAircraftState());
    EXPECT_NE(fcc->getActuatorDelivery().source,
              ap::FCCActuatorSource::CHANNEL_VOTE);

    auto invalid_speed = avionics::arinc429_utils::encodeAirspeed(88.0);
    invalid_speed.setSSM(static_cast<uint8_t>(ARINC429SSM::FAILURE_WARNING));
    invalid_speed.calculateParity();
    invalid_speed.timestamp = std::chrono::steady_clock::now();
    const auto failures_before = adapter.getLabelStatistics(
        ARINC429Label::COMPUTED_AIRSPEED).ssm_failures.load();
    ASSERT_EQ(primary_bus->transmitWord(invalid_speed), StatusCode::OK);
    invalid_speed.setSSM(static_cast<uint8_t>(ARINC429SSM::NO_COMPUTED_DATA));
    invalid_speed.calculateParity();
    ASSERT_EQ(secondary_bus->transmitWord(invalid_speed), StatusCode::OK);
    ASSERT_TRUE(wait_until([&] {
        adapter.acquireForFusion();
        return adapter.getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                   .ssm_failures.load() >= failures_before + 2 &&
               !sensor_interface->getSensorData().airspeed_valid;
    }));
    const double updates_after_invalidation =
        sps->getPerformanceMetrics().at("total_updates");
    std::this_thread::sleep_for(120ms);
    EXPECT_DOUBLE_EQ(sps->getPerformanceMetrics().at("total_updates"),
                     updates_after_invalidation);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary_bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary_bus->shutdown(), StatusCode::OK);
}

TEST(ARINC429AoASPSFlowTest, CorrectivePusherUsesConfiguredReferenceAndMeasuredAoA) {
    RecordProperty("requirements", "PR-SP-05 VR-SP-02");
    ap::AircraftConfiguration configuration;
    configuration.stall_params.base_stall_aoa_deg = 14.0;

    ap::StandardSPS sps(configuration);
    sps.setHardwareRequiredAtStartup(false);
    sps.setStallAoA(8.0);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    auto state = makeMeasuredAoAState(8.0);
    setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", 8.0);
    setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", 8.0);
    ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
    EXPECT_EQ(sps.getState(), ap::StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_FALSE(sps.getStickPusherStatus().active);
}

TEST(ARINC429AoASPSFlowTest, CorrectivePusherAllowsConfiguredFiveDegreeBoundary) {
    for (const double configured_stall_aoa : {14.0, 18.0}) {
        SCOPED_TRACE(configured_stall_aoa);
        ap::AircraftConfiguration configuration;
        configuration.stall_params.base_stall_aoa_deg = configured_stall_aoa;

        ap::StandardSPS sps(configuration);
        sps.setHardwareRequiredAtStartup(false);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);

        const double measured_aoa = configured_stall_aoa - 5.0;
        auto state = makeMeasuredAoAState(measured_aoa);
        state.mach_number = 1.0;
        state.load_factor_g = 6.0;
        setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", measured_aoa);
        setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", measured_aoa);
        ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
        EXPECT_TRUE(sps.getStickPusherStatus().active);

        state.timestamp = std::chrono::steady_clock::now();
        setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", measured_aoa - 0.01);
        ASSERT_EQ(sps.update(state), StatusCode::OK);
        EXPECT_FALSE(sps.getStickPusherStatus().active);

        state.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
        setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", measured_aoa);
        ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
        ASSERT_TRUE(sps.getStickPusherStatus().active);
        state.angle_of_attack = measured_aoa - 0.01;
        ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
        EXPECT_TRUE(sps.getStickShakerStatus().active);
        EXPECT_FALSE(sps.getStickPusherStatus().active);
    }
}

TEST(ARINC429AoASPSFlowTest, RejectedAoAProbeDoesNotBlockAnAgreeingMeasuredPair) {
    RecordProperty("requirements", "PR-SP-05 VR-SP-02");
    ap::AircraftConfiguration configuration;
    configuration.stall_params.base_stall_aoa_deg = 14.0;

    ap::StandardSPS sps(configuration);
    sps.setHardwareRequiredAtStartup(false);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    auto state = makeMeasuredAoAState(9.25);
    state.mach_number = 1.0;
    state.load_factor_g = 6.0;
    setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", 9.0);
    setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", 9.5);
    setPhysicalAoAProbe(state, 2, "AOA_PROBE_C", 8.0, false);

    ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
    EXPECT_EQ(sps.getAoASensorVotingResult().valid_sensor_count, 2);
    EXPECT_TRUE(sps.getAoASensorVotingResult().sensors_in_agreement);
    EXPECT_TRUE(sps.getStickPusherStatus().active);
}

TEST(ARINC429AoASPSFlowTest, AoADisagreementCannotAuthorizePredictivePusher) {
    RecordProperty("requirements", "PR-SP-05 VR-SP-02");
    ap::AircraftConfiguration configuration;
    configuration.stall_params.base_stall_aoa_deg = 14.0;

    ap::StandardSPS sps(configuration);
    sps.setHardwareRequiredAtStartup(false);
    sps.setStallAoA(15.0);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    auto state = makeMeasuredAoAState(14.0);
    state.mach_number = 1.0;
    state.load_factor_g = 6.0;
    setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", 8.0);
    setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", 14.0);

    ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
    EXPECT_FALSE(sps.getAoASensorVotingResult().sensors_in_agreement);
    EXPECT_GE(sps.getState(), ap::StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_FALSE(sps.getStickPusherStatus().active);
}

TEST(ARINC429AoASPSFlowTest, StaleOrSyntheticAoACannotAuthorizeCorrectivePusher) {
    const auto check_unavailable_measurement = [](bool synthetic) {
        ap::AircraftConfiguration configuration;
        configuration.stall_params.base_stall_aoa_deg = 14.0;

        ap::StandardSPS sps(configuration);
        sps.setHardwareRequiredAtStartup(false);
        sps.setStallAoA(15.0);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);

        auto state = makeMeasuredAoAState(18.0);
        if (synthetic) {
            state.sensor_status.aoa_computed_valid = true;
            state.sensor_status.updateAggregateStatus();
        } else {
            setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", 18.0);
            setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", 18.0);
            state.sensor_status.aoa_primary_timestamp =
                state.sensor_status.aoa_secondary_timestamp = state.timestamp - 1s;
        }

        state.timestamp -= 20ms;
        ASSERT_EQ(sps.update(state), StatusCode::OK);
        state.timestamp += 20ms;
        ASSERT_EQ(sps.update(state), StatusCode::OK);
        EXPECT_FALSE(sps.getStickPusherStatus().active);
    };

    check_unavailable_measurement(true);
    check_unavailable_measurement(false);
}

TEST(ARINC429AoASPSFlowTest, PredictivePitchDownBiasRequiresConfiguredMeasuredMargin) {
    RecordProperty("requirements", "PR-SP-05 VR-SP-02");
    ap::AircraftConfiguration configuration;
    configuration.stall_params.base_stall_aoa_deg = 14.0;

    PredictiveTestSPS sps(configuration);
    sps.setHardwareRequiredAtStartup(false);
    sps.setStallAoA(11.0);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    auto state = makeMeasuredAoAState(8.0);
    setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", 8.0);
    setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", 8.0);
    ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));

    sps.forcePrediction(1.0);
    ap::ControlCommands commands;
    commands.elevator = 0.0;
    EXPECT_DOUBLE_EQ(sps.protectCommands(commands).elevator, 0.0);

    commands.elevator = -0.5;
    const double pitch_up_limited = sps.protectCommands(commands).elevator;
    EXPECT_LT(pitch_up_limited, 0.0);
    EXPECT_GT(pitch_up_limited, -0.5);
}

TEST(ARINC429AoASPSFlowTest, OnlyTheAgreeingProbePairCanAuthorizeCorrection) {
    RecordProperty("requirements", "PR-SP-03 PR-SP-05 SR-SP-05");
    for (const bool critical : {false, true}) {
        SCOPED_TRACE(critical);
        ap::StandardSPS sps(ap::AircraftConfiguration{});
        ASSERT_NO_FATAL_FAILURE(initializeSps(sps));
        const double pair = critical ? 16.0 : 12.0;
        auto state = makeMeasuredAoAState(pair);
        setPhysicalAoAProbe(state, 0, "AOA_PROBE_A", critical ? 8.0 : 20.0);
        setPhysicalAoAProbe(state, 1, "AOA_PROBE_B", pair);
        setPhysicalAoAProbe(state, 2, "AOA_PROBE_C", pair);
        ASSERT_NO_FATAL_FAILURE(submitTwoAoASamples(sps, state));
        const auto vote = sps.getAoASensorVotingResult();
        EXPECT_FALSE(vote.sensors_in_agreement);
        EXPECT_DOUBLE_EQ(vote.minimum_agreeing_aoa_deg, pair);
        EXPECT_FALSE(vote.primary_contributed);
        EXPECT_TRUE(vote.secondary_contributed);
        EXPECT_TRUE(vote.tertiary_contributed);
        EXPECT_EQ(sps.getStickPusherStatus().active, critical);
    }
}
