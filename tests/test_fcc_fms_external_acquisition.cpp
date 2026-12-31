#include <gtest/gtest.h>

#include "afdm_fcc_command_interface.h"
#include "approach_capture_monitor.h"
#include "approach_guidance.h"
#include "autopilot_flight_director.h"
#include "data_fusion.h"
#include "fcc_fms_arinc429_protocol.h"
#include "fcc_fms_navigation_interface.h"
#include "fcc_hardware_configuration_provider.h"
#include "fms_autopilot_integration.h"
#include "fms_interface.h"
#include "multi_fcc_hardware_architecture.h"
#include "redundancy_manager.h"
#include "../test/autopilot_flight_director_test_support.h"
#include "../test/fcc_memory_protection_test_support.h"
#include "navigation_database.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

namespace ap::test {
namespace {

class TestARINC429Bus final : public avionics::ARINC429Interface {
public:
    explicit TestARINC429Bus(const Config& config)
        : avionics::ARINC429Interface(config) {}

    StatusCode registerLabelHandler(
        avionics::ARINC429Label label,
        const avionics::ARINC429LabelHandler& handler) override {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers_[static_cast<uint8_t>(label)] = handler.handler;
        return StatusCode::OK;
    }

    StatusCode unregisterLabelHandler(avionics::ARINC429Label label) override {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers_.erase(static_cast<uint8_t>(label));
        return StatusCode::OK;
    }

    void deliver(const std::vector<avionics::ARINC429Word>& words) {
        for (auto word : words) {
            if (word.timestamp == TimePoint{}) word.timestamp = std::chrono::steady_clock::now();
            std::function<void(const avionics::ARINC429Word&)> handler;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto found = handlers_.find(word.getLabel());
                if (found != handlers_.end()) handler = found->second;
            }
            if (handler) handler(word);
        }
    }

private:
    std::mutex mutex_;
    std::unordered_map<
        uint8_t,
        std::function<void(const avionics::ARINC429Word&)>> handlers_;
};

AircraftConfiguration makeAircraftConfiguration() {
    AircraftConfiguration config;
    config.cruise_speed = 250.0;
    config.cruise_altitude = 35000.0;
    config.max_altitude = 41000.0;
    config.max_speed = 350.0;
    config.max_bank_angle = 30.0;
    config.max_pitch_angle = 20.0;
    return config;
}

FlightPlan makeFlightPlan(const std::string& identifier) {
    FlightPlan plan;
    plan.flight_plan_id = identifier;
    plan.departure_airport = "KAAA";
    plan.arrival_airport = "KBBB";
    plan.alternate_airport = "KCCC";
    plan.active_waypoint_index = 0;
    plan.total_distance_nm = 150.0;
    plan.total_flight_time = std::chrono::hours(1);

    for (uint32_t index = 0; index < 3; ++index) {
        Waypoint waypoint;
        waypoint.identifier = "WPT0" + std::to_string(index + 1);
        waypoint.position = Position(
            34.0 + static_cast<double>(index) * 1.2,
            -118.0 + static_cast<double>(index) * 1.4,
            1000.0 + static_cast<double>(index) * 1000.0,
            true);
        waypoint.type = WaypointType::INTERSECTION;
        waypoint.leg_type = index == 0
            ? LegType::INITIAL_FIX : LegType::TRACK_TO_FIX;
        waypoint.target_speed = 220.0 + index * 10.0;
        waypoint.target_altitude = 8000.0 + index * 2000.0;
        waypoint.course_to_waypoint = 125.0 + index;
        waypoint.distance_nm = 40.0 + index * 20.0;
        waypoint.altitude_constraint = true;
        waypoint.speed_constraint = true;
        waypoint.procedure_name = "SID1";
        plan.waypoints.push_back(waypoint);
    }
    return plan;
}

FCCLateralGuidance makeLateralGuidance(double roll_command) {
    FCCLateralGuidance lateral;
    lateral.desired_track = 91.0;
    lateral.target_heading = 89.0;
    lateral.cross_track_error_nm = 0.2;
    lateral.track_angle_error_deg = 1.5;
    lateral.roll_steering_command_deg = roll_command;
    lateral.waypoint_bearing = 92.0;
    lateral.waypoint_distance_nm = 18.0;
    lateral.guidance_valid = true;
    lateral.capture_mode = true;
    return lateral;
}

FCCVerticalGuidance makeVerticalGuidance() {
    FCCVerticalGuidance vertical;
    vertical.target_altitude = 12000.0;
    vertical.target_vertical_speed_fpm = 900.0;
    vertical.vertical_deviation_ft = 80.0;
    vertical.flight_path_angle_deg = 2.5;
    vertical.pitch_steering_command_deg = 1.5;
    vertical.distance_to_tod_nm = 28.0;
    vertical.guidance_valid = true;
    vertical.vnav_path_mode = true;
    return vertical;
}

FlightPlan makeApproachFlightPlan(const std::string& identifier) {
    FlightPlan plan = makeFlightPlan(identifier);
    plan.active_waypoint_index = 2;
    plan.waypoints[0].identifier = "KAAA";
    plan.waypoints[0].type = WaypointType::AIRPORT;
    plan.waypoints[0].procedure_name.clear();
    plan.waypoints[1].type = WaypointType::INTERSECTION;
    plan.waypoints[1].procedure_name = "ILS09";
    plan.waypoints[2].identifier = "RW09";
    plan.waypoints[2].type = WaypointType::RUNWAY;
    plan.waypoints[2].leg_type = LegType::COURSE_TO_FIX;
    plan.waypoints[2].procedure_name = "ILS09";
    return plan;
}

AircraftState makeAircraftState() {
    AircraftState state;
    state.timestamp = std::chrono::steady_clock::now();
    state.position.latitude = 0.0;
    state.position.longitude = 0.0;
    state.position.altitude = 10000.0;
    state.altitude = 10000.0;
    state.airspeed = 220.0;
    state.heading = 70.0;
    state.attitude.yaw = 70.0;
    state.nav_valid = true;
    state.flight_phase = FlightPhase::CRUISE;
    return state;
}

AircraftState makeApproachState() {
    AircraftState state = makeAircraftState();
    state.flight_phase = FlightPhase::DESCENT;
    state.altitude = state.position.altitude = 2000.0;
    state.radar_altitude = state.radio_altitude = state.altitude;
    state.airspeed = state.ground_speed = 145.0;
    state.heading = state.attitude.yaw = state.track = 89.5;
    state.track_valid = true;
    state.temperature_c = 11.0;
    state.vertical_speed = -550.0;
    state.nav_valid = false;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.updateAggregateStatus();
    return state;
}

std::vector<SensorData> makeApproachInputs(const std::vector<std::string>& sources) {
    const auto now = std::chrono::steady_clock::now();
    std::vector<SensorData> inputs(sources.size());
    for (size_t id = 0; id < inputs.size(); ++id) {
        auto& input = inputs[id];
        input.state = makeApproachState();
        input.state.flight_phase = FlightPhase::APPROACH;
        input.state.sensor_validity_flags = 0x3FU;
        input.aoa_deg = input.state.angle_of_attack = 3.0;
        input.attitude = input.state.attitude;
        input.airspeed_knots = input.state.airspeed;
        input.altitude_ft = input.state.altitude;
        input.airspeed_valid = input.altitude_valid = input.attitude_valid = true;
        input.aoa_valid = input.rates_valid = true;
        auto& metadata = input.fusion_metadata;
        input.origin = input.state.origin = metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        input.timestamp = input.state.timestamp = metadata.fusion_time = now;
        metadata.valid = true;
        metadata.source_id = sources[id];
        metadata.contributing_sources = {sources[id]};
        metadata.quality_factor = metadata.confidence = input.signalQuality = 1.0;
    }
    return inputs;
}

FCCVerticalGuidance makeApproachVerticalGuidance() {
    auto vertical = makeVerticalGuidance();
    vertical.target_altitude = 1920.0;
    vertical.target_vertical_speed_fpm = -550.0;
    vertical.flight_path_angle_deg = -3.0;
    return vertical;
}

template <typename Predicate>
bool waitFor(Predicate predicate) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return predicate();
}

class FCCFMSExternalAcquisitionTest : public ::testing::Test {
protected:
    void SetUp() override {
        aircraft_config_ = makeAircraftConfiguration();
        fms_ = std::make_shared<FMSInterface>(aircraft_config_);
        ASSERT_EQ(fms_->initialize(), StatusCode::OK);
        ASSERT_EQ(fms_->configureExternalNavigationGuidance(
                      true, std::chrono::milliseconds(100)),
                  StatusCode::OK);

        avionics::ARINC429Interface::Config bus_config;
        bus_config.port_name = "simulation_fms_bus_external_test";
        bus_ = std::make_shared<TestARINC429Bus>(bus_config);
        ASSERT_EQ(bus_->initialize(), StatusCode::OK);

        FCCFMSNavigationInterface::Config navigation_config;
        navigation_config.external_guidance_required = true;
        navigation_config.max_data_age = std::chrono::milliseconds(100);
        navigation_config.guidance_update_timeout = std::chrono::milliseconds(100);
        navigation_config.max_plan_transfer_duration = std::chrono::seconds(1);
        navigation_ = std::make_shared<FCCFMSNavigationInterface>(navigation_config);
        ASSERT_EQ(navigation_->connectARINC429(bus_), StatusCode::OK);
        ASSERT_EQ(navigation_->connectFMSInterface(fms_), StatusCode::OK);
        ASSERT_EQ(navigation_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        if (navigation_) navigation_->shutdown();
        if (bus_) bus_->shutdown();
    }

    void deliverFrame(const std::vector<avionics::ARINC429Word>& words) {
        const auto previous = navigation_->getReceptionStats().total_messages_received;
        bus_->deliver(words);
        ASSERT_TRUE(waitFor([this, previous] {
            return navigation_->getReceptionStats().total_messages_received > previous;
        }));
    }

    void sendPlan(const FlightPlan& plan, uint16_t revision) {
        const auto words = fcc_fms_arinc429::encodeFlightPlan(plan, revision);
        ASSERT_TRUE(words.has_value());
        deliverFrame(*words);
    }

    bool waitForPlan(const std::string& identifier) const {
        return waitFor([this, &identifier] {
            const auto data = navigation_->getFlightPlanData();
            return data && data->plan_valid &&
                   data->flight_plan_id == identifier;
        });
    }

    void sendGuidance(
        const FCCLateralGuidance& lateral,
        const FCCVerticalGuidance& vertical,
        uint16_t sequence,
        uint16_t revision,
        uint8_t waypoint_index = 0) {
        const auto words = fcc_fms_arinc429::encodeGuidance(
            lateral, vertical, sequence, revision, waypoint_index);
        ASSERT_TRUE(words.has_value());
        deliverFrame(*words);
    }

    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<TestARINC429Bus> bus_;
    std::shared_ptr<FCCFMSNavigationInterface> navigation_;
};

TEST_F(FCCFMSExternalAcquisitionTest, BasicApproachTracksBothAxesThroughTheDirectorAndFCCVote) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 FR-AFDM-02 FR-AFDM-03 FR-AFDM-07 FR-AFDM-08");
    aircraft_config_.control_law_params.heading_hold = {1.0, 0.0, 0.0};
    aircraft_config_.control_law_params.pitch_attitude = {1.0, 0.0, 0.0};
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
    FlightControlComputer fcc(aircraft_config_);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setFMSNavigationInterface(navigation_);
    std::shared_ptr<AFDMFCCCommandInterface> publisher, receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    fcc.setAFDMCommandInterface(receiver);
    sendPlan(makeApproachFlightPlan("VOTE09"), 1);
    ASSERT_TRUE(waitForPlan("VOTE09"));
    auto lateral = makeLateralGuidance(0.0);
    lateral.capture_mode = false;
    lateral.track_angle_error_deg = 0.0;
    auto vertical = makeApproachVerticalGuidance();
    vertical.pitch_steering_command_deg = 0.0;
    vertical.flight_path_angle_deg = -2.5;
    SensorData sample;
    auto& state = sample.state;
    state = makeApproachState();
    state.flight_phase = FlightPhase::APPROACH;
    state.attitude.pitch = -2.5;
    state.angle_of_attack = 3.0;
    sample.airspeed_knots = state.airspeed;
    sample.altitude_ft = state.altitude;
    sample.attitude = state.attitude;
    sample.aoa_deg = state.angle_of_attack;
    sample.airspeed_valid = sample.altitude_valid = sample.attitude_valid = true;
    sample.aoa_valid = sample.rates_valid = true;

    for (int sequence = 1; sequence <= 2; ++sequence) {
        const double sign = sequence == 1 ? 1.0 : -1.0;
        lateral.cross_track_error_nm = sign * 0.1;
        vertical.vertical_deviation_ft = sign * 50.0;
        sendGuidance(lateral, vertical, sequence, 1, 2);
        state.timestamp = sample.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
        if (sequence == 2) {
            // The next runway frame may arrive between director releases.
            const auto live = fcc.evaluateSimulationCommands();
            ASSERT_TRUE(live.valid);
            EXPECT_NEAR(live.pitch_angle_command, -1.5, 1e-6);
            EXPECT_NEAR(live.bank_angle_command, 1.0, 1e-6);
        }
        ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
        if (sequence == 1) {
            ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
        }
        const auto cue = director.generateControlCommands(state, {});
        ASSERT_TRUE(cue.valid);
        EXPECT_NEAR(cue.pitch_angle_command, -2.5 - sign, 1e-6);
        EXPECT_NEAR(cue.bank_angle_command, -sign, 1e-6);
        ASSERT_EQ(director.publishCommandToFCC(cue, AutopilotMode::APPROACH), StatusCode::OK);
        ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
        ASSERT_EQ(fcc.getMode(), AutopilotMode::APPROACH);
        const auto result = fcc.evaluateSimulationCommands();
        ASSERT_TRUE(result.valid);
        EXPECT_DOUBLE_EQ(result.pitch_angle_command, cue.pitch_angle_command);
        EXPECT_DOUBLE_EQ(result.bank_angle_command, cue.bank_angle_command);
        if (sequence == 1) {
            EXPECT_GT(result.elevator, 0.0);
            EXPECT_LT(result.aileron, 0.0);
        }
        for (int id : {0, 1}) {
            CrossChannelData channel;
            ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(id, channel));
            EXPECT_DOUBLE_EQ(channel.commands.pitch_angle_command, cue.pitch_angle_command);
            EXPECT_DOUBLE_EQ(channel.commands.bank_angle_command, cue.bank_angle_command);
        }
    }
    vertical.guidance_valid = false;
    sendGuidance(lateral, vertical, 3, 1, 2);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::GO_AROUND);
}

TEST_F(FCCFMSExternalAcquisitionTest, LiveDuplexControlRejectsMissingAndWithdrawnRunwayGuidance) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 IR-FCC-05 IR-FCC-06 SR-FCC-02");
    const std::vector<std::string> sources{"approach_primary", "approach_secondary"};
    auto provider = createSimulationFCCHardwareConfigurationProvider();
    ASSERT_NE(provider, nullptr);
    std::vector<FCCHardwareConfig> channels;
    ASSERT_EQ(provider->createChannels(aircraft_config_, 50.0, sources, channels), StatusCode::OK);
    auto hardware = std::make_shared<MultiFCCHardwareArchitecture>(
        2, FCCHardwareExecutionMode::SIMULATION);
    ASSERT_EQ(hardware->initialize(channels), StatusCode::OK);
    FlightControlComputer fcc(aircraft_config_);
    ASSERT_EQ(fcc.setMultiFCCHardwareArchitecture(hardware), StatusCode::OK);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setFMSNavigationInterface(navigation_);
    sendPlan(makeApproachFlightPlan("LIVE09"), 1);
    ASSERT_TRUE(waitForPlan("LIVE09"));
    auto inputs = makeApproachInputs(sources);
    const auto refresh = [&] {
        const auto now = std::chrono::steady_clock::now();
        for (auto& input : inputs) {
            input.timestamp = input.state.timestamp = input.fusion_metadata.fusion_time = now;
        }
        return fcc.updateRedundantSensorData(inputs);
    };
    ASSERT_EQ(refresh(), StatusCode::OK);
    EXPECT_EQ(fcc.setMode(AutopilotMode::APPROACH), StatusCode::ERROR_INVALID_STATE);
    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    const auto vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 1, 1, 2);
    ASSERT_EQ(refresh(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    ASSERT_TRUE(waitFor([&] {
        return refresh() == StatusCode::OK && fcc.getAutopilotCommands().valid;
    }));
    const auto vote = fcc.getAutopilotCommands();
    EXPECT_NEAR(vote.bank_angle_command, -0.75, 1e-6);
    EXPECT_NEAR(vote.pitch_angle_command, -3.1, 1e-6);
    EXPECT_EQ(fcc.getActuatorDelivery().channel_mask, 3U);
    lateral.guidance_valid = false;
    sendGuidance(lateral, vertical, 2, 1, 2);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
    fcc.stop();
}

TEST_F(FCCFMSExternalAcquisitionTest, DirectorRevertsOnFCCReceiverLossWithLiveFMS) {
    RecordProperty("requirements", "FR-AFDM-07 FR-AFDM-08 FR-FCC-05 SR-AFDM-05");
    auto fcc = std::make_shared<FlightControlComputer>(aircraft_config_);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    fcc->setFMSNavigationInterface(navigation_);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    fcc->setAFDMCommandInterface(link);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);
    DataFusionManager fusion;
    ASSERT_EQ(fusion.initialize(), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("FMS09"), 1);
    ASSERT_TRUE(waitForPlan("FMS09"));
    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    sendGuidance(lateral, makeApproachVerticalGuidance(), 1, 1, 2);
    auto inputs = makeApproachInputs({"runway_primary", "runway_secondary"});
    for (auto& input : inputs) {
        auto& sensors = input.state.sensor_status;
        sensors.aoa_primary_sensor_id = "left_vane";
        sensors.aoa_secondary_sensor_id = "right_vane";
        sensors.aoa_primary_reading_available = sensors.aoa_secondary_reading_available = true;
        sensors.aoa_primary_deg = 2.9;
        sensors.aoa_secondary_deg = 3.1;
    }
    ASSERT_EQ(fusion.updateWithIndependentSources({
                  {inputs[0].fusion_metadata.source_id, inputs[0], true, ""},
                  {inputs[1].fusion_metadata.source_id, inputs[1], true, ""}}), StatusCode::OK);
    const auto publication = fusion.getLatestPublishedState();
    ASSERT_TRUE(publication);
    ASSERT_EQ(fcc->updatePublishedAircraftState(*publication, inputs), StatusCode::OK);
    ASSERT_EQ(director.processInputs({}, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc->getMode(), AutopilotMode::APPROACH);
    fcc->setFMSNavigationInterface(nullptr);
    ASSERT_TRUE(navigation_->tryGetApproachGuidance(TimePoint::max()));
    EXPECT_NE(fcc->getAFDMCommunicationLossStatus().approach_loss_authority, 0U);
    ASSERT_EQ(director.processInputs({}, {}), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::GO_AROUND);
    EXPECT_EQ(fcc->getAFDMCommunicationLossStatus().approach_loss_authority, 0U);
}

TEST_F(FCCFMSExternalAcquisitionTest, ProtocolRoundTripChecksParityCRCAndLabels) {
    const FlightPlan plan = makeFlightPlan("TEST06");
    const auto encoded = fcc_fms_arinc429::encodeFlightPlan(plan, 7);
    ASSERT_TRUE(encoded.has_value());
    ASSERT_EQ(encoded->size(), fcc_fms_arinc429::PLAN_HEADER_WORD_COUNT +
                                   3 * fcc_fms_arinc429::PLAN_WORDS_PER_WAYPOINT + 1);
    EXPECT_EQ(encoded->front().getLabel(), static_cast<uint8_t>(
        avionics::ARINC429Label::FMS_PLAN_START));
    EXPECT_EQ(encoded->back().getLabel(), static_cast<uint8_t>(
        avionics::ARINC429Label::FMS_PLAN_COMMIT));
    for (const auto& word : *encoded) {
        EXPECT_TRUE(word.isValid());
        EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(
            avionics::ARINC429SSM::NORMAL_OPERATION));
    }

    const auto decoded = fcc_fms_arinc429::decodeFlightPlan(*encoded);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->revision, 7);
    EXPECT_EQ(decoded->flight_plan.flight_plan_id, plan.flight_plan_id);
    EXPECT_EQ(decoded->flight_plan.departure_airport, plan.departure_airport);
    EXPECT_EQ(decoded->flight_plan.arrival_airport, plan.arrival_airport);
    ASSERT_EQ(decoded->flight_plan.waypoints.size(), plan.waypoints.size());
    EXPECT_EQ(decoded->flight_plan.waypoints[1].identifier,
              plan.waypoints[1].identifier);
    EXPECT_NEAR(decoded->flight_plan.waypoints[1].position.latitude_degrees,
                plan.waypoints[1].position.latitude_degrees, 0.00001);

    auto corrupt = *encoded;
    corrupt[20].setData(corrupt[20].getData() ^ 1U);
    corrupt[20].calculateParity();
    EXPECT_FALSE(fcc_fms_arinc429::decodeFlightPlan(corrupt).has_value());

    EXPECT_TRUE(fcc_fms_arinc429::isPlanLabel(static_cast<uint8_t>(
        avionics::ARINC429Label::FMS_PLAN_START)));
    EXPECT_FALSE(fcc_fms_arinc429::isPlanLabel(static_cast<uint8_t>(
        avionics::ARINC429Label::DESIRED_TRACK)));
    EXPECT_FALSE(fcc_fms_arinc429::isGuidanceLabel(static_cast<uint8_t>(
        avionics::ARINC429Label::WAYPOINT_DISTANCE)));

    const auto encoded_guidance = fcc_fms_arinc429::encodeGuidance(
        makeLateralGuidance(3.25), makeVerticalGuidance(), 1, 7, 0);
    ASSERT_TRUE(encoded_guidance.has_value());
    const auto decoded_guidance =
        fcc_fms_arinc429::decodeGuidance(*encoded_guidance);
    ASSERT_TRUE(decoded_guidance.has_value());
    EXPECT_EQ(decoded_guidance->plan_revision, 7);
    EXPECT_NEAR(decoded_guidance->lateral.roll_steering_command_deg, 3.25, 0.001);
    EXPECT_NEAR(decoded_guidance->vertical.pitch_steering_command_deg, 1.5, 0.001);

    const auto withdrawal = fcc_fms_arinc429::encodeGuidance(
        FCCLateralGuidance{}, FCCVerticalGuidance{}, 2, 7, 0);
    ASSERT_TRUE(withdrawal.has_value());
    const auto decoded_withdrawal = fcc_fms_arinc429::decodeGuidance(*withdrawal);
    ASSERT_TRUE(decoded_withdrawal.has_value());
    EXPECT_FALSE(decoded_withdrawal->lateral.guidance_valid);
    EXPECT_FALSE(decoded_withdrawal->vertical.guidance_valid);
}

TEST_F(FCCFMSExternalAcquisitionTest, AcceptsGuidanceImmediatelyAfterEachPlanCommit) {
    RecordProperty("requirements", "FR-AFDM-02 IR-AFDM-04 IR-FCC-06");
    for (uint16_t revision : {1, 2}) {
        const auto plan = fcc_fms_arinc429::encodeFlightPlan(makeFlightPlan("SAMEID"), revision);
        auto vertical = makeVerticalGuidance();
        vertical.target_altitude = 11000.0 + revision * 1000.0;
        const auto guidance = fcc_fms_arinc429::encodeGuidance(
            makeLateralGuidance(2.0 * revision), vertical, 1, revision, 0);
        ASSERT_TRUE(plan);
        ASSERT_TRUE(guidance);
        const auto previous = navigation_->getReceptionStats().valid_messages;
        bus_->deliver(*plan);
        bus_->deliver(*guidance);
        ASSERT_TRUE(waitFor([this, previous] {
            return navigation_->getReceptionStats().valid_messages == previous + 2;
        }));
        const auto version = fms_->getActivePlanVersion();
        ASSERT_TRUE(version);
        EXPECT_EQ(version->revision, revision);
        const auto snapshot = navigation_->getGuidanceSnapshot();
        ASSERT_TRUE(snapshot.lateral);
        ASSERT_TRUE(snapshot.vertical);
        EXPECT_NEAR(snapshot.lateral->roll_steering_command_deg, 2.0 * revision, 0.001);
        EXPECT_DOUBLE_EQ(snapshot.vertical->target_altitude, vertical.target_altitude);
    }
    EXPECT_EQ(navigation_->getReceptionStats().invalid_messages, 0U);
}

TEST_F(FCCFMSExternalAcquisitionTest, RejectsExpiredAndUnorderedPlanTransfers) {
    RecordProperty("requirements", "FR-AFDM-02 IR-AFDM-04");
    sendPlan(makeFlightPlan("TEST01"), 1);
    auto plan = fcc_fms_arinc429::encodeFlightPlan(makeFlightPlan("TEST02"), 2);
    ASSERT_TRUE(plan);
    const auto now = std::chrono::steady_clock::now();
    for (auto& word : *plan) word.timestamp = now - std::chrono::seconds(2);
    deliverFrame(*plan);
    for (auto& word : *plan) word.timestamp = now;
    plan->at(1).timestamp -= std::chrono::milliseconds(1);
    deliverFrame(*plan);
    const auto retained = navigation_->getFlightPlanData();
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained->flight_plan_id, "TEST01");
    EXPECT_EQ(navigation_->getReceptionStats().invalid_messages, 2U);
    sendPlan(makeFlightPlan("TEST02"), 2);
    ASSERT_TRUE(waitForPlan("TEST02"));
}

TEST_F(FCCFMSExternalAcquisitionTest, ReceiverDiscardsIncompleteFramesAfterQueueOverflow) {
    RecordProperty("requirements", "FR-AFDM-02 IR-AFDM-04");
    ASSERT_EQ(navigation_->shutdown(), StatusCode::OK);
    FCCFMSNavigationInterface::Config config;
    config.external_guidance_required = true;
    navigation_ = std::make_shared<FCCFMSNavigationInterface>(config);
    ASSERT_EQ(navigation_->connectARINC429(bus_), StatusCode::OK);
    ASSERT_EQ(navigation_->initialize(), StatusCode::OK);

    // Delay the FMS connection until the bus has overrun the receive queue.
    const auto plan = fcc_fms_arinc429::encodeFlightPlan(makeFlightPlan("TEST01"), 1);
    ASSERT_TRUE(plan);
    bus_->deliver({plan->front()});
    bus_->deliver(std::vector<avionics::ARINC429Word>(4096, plan->at(1)));
    bus_->deliver(std::vector<avionics::ARINC429Word>(plan->begin() + 2, plan->end()));
    ASSERT_EQ(navigation_->connectFMSInterface(fms_), StatusCode::OK);
    ASSERT_TRUE(waitFor([this] {
        return navigation_->getReceptionStats().invalid_messages > 0;
    }));
    EXPECT_FALSE(fms_->getActivePlanVersion());
    EXPECT_FALSE(navigation_->getFlightPlanData());
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());

    sendPlan(makeFlightPlan("TEST02"), 2);
    ASSERT_TRUE(waitForPlan("TEST02"));
    sendGuidance(makeLateralGuidance(3.0), makeVerticalGuidance(), 1, 2);
    EXPECT_TRUE(navigation_->hasFreshExternalGuidance());
}

TEST_F(FCCFMSExternalAcquisitionTest, RevisionCommitPreservesBusOrderAndRejectsOldGuidance) {
    RecordProperty("requirements", "FR-AFDM-02 IR-AFDM-04 IR-FCC-06");
    const auto first_plan = makeFlightPlan("TEST06");
    sendPlan(first_plan, 1);
    ASSERT_TRUE(waitForPlan("TEST06"));

    sendGuidance(makeLateralGuidance(3.25), makeVerticalGuidance(), 1, 1);
    AircraftState state = makeAircraftState();
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    auto guidance = navigation_->getGuidanceSnapshot();
    ASSERT_TRUE(guidance.lateral);
    ASSERT_TRUE(guidance.vertical);
    EXPECT_NEAR(guidance.lateral->roll_steering_command_deg, 3.25, 0.001);
    EXPECT_DOUBLE_EQ(guidance.vertical->target_altitude, 12000.0);
    EXPECT_TRUE(navigation_->hasFreshExternalGuidance());

    auto second_plan = makeFlightPlan("TEST07");
    second_plan.waypoints.front().identifier = "REV02";
    const auto second_words = fcc_fms_arinc429::encodeFlightPlan(second_plan, 2);
    ASSERT_TRUE(second_words.has_value());
    const size_t split = second_words->size() / 2;
    bus_->deliver(std::vector<avionics::ARINC429Word>(
        second_words->begin(), second_words->begin() + split));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    sendGuidance(makeLateralGuidance(4.5), makeVerticalGuidance(), 2, 1);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    guidance = navigation_->getGuidanceSnapshot();
    ASSERT_TRUE(guidance.lateral);
    ASSERT_TRUE(guidance.vertical);
    EXPECT_NEAR(guidance.lateral->roll_steering_command_deg, 4.5, 0.001);
    EXPECT_DOUBLE_EQ(guidance.vertical->target_altitude, 12000.0);
    const auto previous_waypoint = navigation_->getActiveWaypoint();
    ASSERT_TRUE(previous_waypoint);
    EXPECT_EQ(previous_waypoint->identifier, first_plan.waypoints.front().identifier);

    deliverFrame(std::vector<avionics::ARINC429Word>(
        second_words->begin() + split, second_words->end()));
    ASSERT_TRUE(waitForPlan("TEST07"));
    const auto revised_waypoint = navigation_->getActiveWaypoint();
    ASSERT_TRUE(revised_waypoint);
    EXPECT_EQ(revised_waypoint->identifier, second_plan.waypoints.front().identifier);
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());
    guidance = navigation_->getGuidanceSnapshot();
    EXPECT_FALSE(guidance.lateral);
    EXPECT_FALSE(guidance.vertical);
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    auto revised_vertical = makeVerticalGuidance();
    revised_vertical.target_altitude = 14000.0;
    sendGuidance(makeLateralGuidance(6.75), revised_vertical, 1, 2);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    guidance = navigation_->getGuidanceSnapshot();
    ASSERT_TRUE(guidance.lateral);
    ASSERT_TRUE(guidance.vertical);
    EXPECT_NEAR(guidance.lateral->roll_steering_command_deg, 6.75, 0.001);
    EXPECT_DOUBLE_EQ(guidance.vertical->target_altitude, 14000.0);

    sendGuidance(makeLateralGuidance(-3.0), makeVerticalGuidance(), 3, 1);
    guidance = navigation_->getGuidanceSnapshot();
    ASSERT_TRUE(guidance.lateral);
    ASSERT_TRUE(guidance.vertical);
    EXPECT_NEAR(guidance.lateral->roll_steering_command_deg, 6.75, 0.001);
    EXPECT_DOUBLE_EQ(guidance.vertical->target_altitude, 14000.0);
    const auto retained = fms_->computeLateralGuidance(state);
    EXPECT_TRUE(retained.guidance_valid);
    EXPECT_NEAR(retained.roll_steering_command_deg, 6.75, 0.001);

    const auto errors_before = navigation_->getReceptionStats().sequence_errors;
    sendPlan(first_plan, 1);
    EXPECT_TRUE(waitFor([this, errors_before] {
        return navigation_->getReceptionStats().sequence_errors > errors_before;
    }));
    const auto active_plan = navigation_->getFlightPlanData();
    ASSERT_TRUE(active_plan.has_value());
    EXPECT_EQ(active_plan->flight_plan_id, "TEST07");

    const auto invalid_plan = fcc_fms_arinc429::encodeFlightPlan(
        makeFlightPlan("TEST08"), 3);
    ASSERT_TRUE(invalid_plan.has_value());
    auto corrupt_plan = *invalid_plan;
    corrupt_plan[20].setData(corrupt_plan[20].getData() ^ 1U);
    corrupt_plan[20].calculateParity();
    const auto invalid_count_before =
        navigation_->getReceptionStats().invalid_messages;
    bus_->deliver(corrupt_plan);
    EXPECT_TRUE(waitFor([this, invalid_count_before] {
        return navigation_->getReceptionStats().invalid_messages >
               invalid_count_before;
    }));
    const auto unchanged_plan = navigation_->getFlightPlanData();
    ASSERT_TRUE(unchanged_plan.has_value());
    EXPECT_EQ(unchanged_plan->flight_plan_id, "TEST07");
}

TEST_F(FCCFMSExternalAcquisitionTest, ExternalGuidanceSequencesOnlyTheNextLeg) {
    RecordProperty("requirements", "IR-FCC-06 IR-AFDM-04");
    const auto plan = makeFlightPlan("TEST06");
    sendPlan(plan, 1);
    ASSERT_TRUE(waitForPlan("TEST06"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 1);
    auto state = makeAircraftState();
    state.position.latitude = plan.waypoints[0].position.latitude_degrees;
    state.position.longitude = plan.waypoints[0].position.longitude_degrees;
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 0U);
    EXPECT_EQ(fms_->proceedToNextWaypoint(), StatusCode::ERROR_ACCESS_DENIED);

    Waypoint local_waypoint = plan.waypoints[1];
    local_waypoint.identifier = "LOCAL";
    local_waypoint.position.latitude_degrees = 38.0;
    local_waypoint.position.longitude_degrees = -115.0;
    EXPECT_EQ(fms_->insertWaypoint(local_waypoint, 1), StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fms_->deleteWaypoint(2), StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fms_->activateDirectToNavigation(local_waypoint),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fms_->loadFlightPlan(makeFlightPlan("LOCAL01")),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fms_->loadExternalFlightPlan(plan, 1), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(fms_->getActiveFlightPlan().waypoints.size(), plan.waypoints.size());
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 0U);

    sendGuidance(makeLateralGuidance(3.0), makeVerticalGuidance(), 2, 1, 2);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 0U);
    sendGuidance(makeLateralGuidance(4.0), makeVerticalGuidance(), 3, 1, 1);
    const auto active = navigation_->getActiveWaypoint();
    ASSERT_TRUE(active);
    EXPECT_EQ(active->identifier, plan.waypoints[1].identifier);
    const auto next = navigation_->getNextWaypoint();
    ASSERT_TRUE(next);
    EXPECT_EQ(next->identifier, plan.waypoints[2].identifier);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    const auto refreshed = navigation_->getActiveWaypoint();
    ASSERT_TRUE(refreshed);
    EXPECT_EQ(refreshed->identifier, active->identifier);
    sendGuidance(makeLateralGuidance(5.0), makeVerticalGuidance(), 4, 1, 0);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 1U);
    const auto guidance = navigation_->getLateralGuidance();
    ASSERT_TRUE(guidance);
    EXPECT_NEAR(guidance->roll_steering_command_deg, 4.0, 0.001);
}

TEST_F(FCCFMSExternalAcquisitionTest, WithdrawalConsumesSequenceWithoutAdvancingTheLeg) {
    RecordProperty("requirements", "IR-AFDM-04 IR-FCC-06");
    const auto plan = makeFlightPlan("WITHDRAW1");
    sendPlan(plan, 1);
    ASSERT_TRUE(waitForPlan("WITHDRAW1"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 1);

    const auto state = makeAircraftState();
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    ASSERT_TRUE(navigation_->hasFreshExternalGuidance());
    const auto active_version = fms_->getActivePlanVersion();
    ASSERT_TRUE(active_version);
    ASSERT_TRUE(fms_->hasRequiredExternalGuidance(true, true));

    const auto invalid_advance = fcc_fms_arinc429::encodeGuidance(
        FCCLateralGuidance{}, FCCVerticalGuidance{}, 2, 1, 1);
    ASSERT_TRUE(invalid_advance.has_value());
    deliverFrame(*invalid_advance);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 0U);
    EXPECT_TRUE(navigation_->hasFreshExternalGuidance());
    EXPECT_TRUE(fms_->hasRequiredExternalGuidance(true, true));

    const auto withdrawn = fcc_fms_arinc429::encodeGuidance(
        FCCLateralGuidance{}, FCCVerticalGuidance{}, 2, 1, 0);
    ASSERT_TRUE(withdrawn.has_value());
    const auto valid_before = navigation_->getReceptionStats().valid_messages;
    deliverFrame(*withdrawn);
    ASSERT_TRUE(waitFor([this, valid_before] {
        return navigation_->getReceptionStats().valid_messages == valid_before + 1;
    }));
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());
    EXPECT_FALSE(navigation_->getGuidanceSnapshot().lateral);
    EXPECT_FALSE(navigation_->getGuidanceSnapshot().vertical);
    EXPECT_FALSE(fms_->hasRequiredExternalGuidance(true, true));
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 0U);
    const auto withdrawn_version = fms_->getActivePlanVersion();
    ASSERT_TRUE(withdrawn_version);
    EXPECT_GT(withdrawn_version->generation, active_version->generation);

    const auto errors_before = navigation_->getReceptionStats().sequence_errors;
    sendGuidance(makeLateralGuidance(9.0), makeVerticalGuidance(), 2, 1);
    ASSERT_TRUE(waitFor([this, errors_before] {
        return navigation_->getReceptionStats().sequence_errors > errors_before;
    }));
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    sendGuidance(makeLateralGuidance(3.0), makeVerticalGuidance(), 3, 1);
    ASSERT_TRUE(waitFor([this] { return navigation_->hasFreshExternalGuidance(); }));
    EXPECT_TRUE(fms_->hasRequiredExternalGuidance(true, true));
}

TEST_F(FCCFMSExternalAcquisitionTest, ValidAxisRemainsAvailableWhenTheOtherIsWithdrawn) {
    RecordProperty("requirements", "IR-AFDM-04 FR-AFDM-08");
    sendPlan(makeFlightPlan("AXES"), 1);
    ASSERT_TRUE(waitForPlan("AXES"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 1);
    ASSERT_TRUE(fms_->hasRequiredExternalGuidance(true, true));

    FCCVerticalGuidance unavailable_vertical;
    unavailable_vertical.target_altitude = std::numeric_limits<double>::quiet_NaN();
    sendGuidance(makeLateralGuidance(3.0), unavailable_vertical, 2, 1);
    auto guidance = navigation_->getGuidanceSnapshot();
    ASSERT_TRUE(guidance.lateral);
    EXPECT_NEAR(guidance.lateral->roll_steering_command_deg, 3.0, 0.001);
    EXPECT_FALSE(guidance.vertical);
    EXPECT_TRUE(fms_->hasRequiredExternalGuidance(true, false));
    EXPECT_FALSE(fms_->hasRequiredExternalGuidance(false, true));

    FCCLateralGuidance unavailable_lateral;
    unavailable_lateral.target_heading = std::numeric_limits<double>::quiet_NaN();
    sendGuidance(unavailable_lateral, makeVerticalGuidance(), 3, 1);
    guidance = navigation_->getGuidanceSnapshot();
    EXPECT_FALSE(guidance.lateral);
    ASSERT_TRUE(guidance.vertical);
    EXPECT_FALSE(fms_->hasRequiredExternalGuidance(true, false));
    EXPECT_TRUE(fms_->hasRequiredExternalGuidance(false, true));
}

TEST_F(FCCFMSExternalAcquisitionTest, GuidanceFaultAndExpiryInvalidateFCCAndFlightDirector) {
    auto nav_database = std::make_shared<NavigationDatabaseManager>(aircraft_config_);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(fms_, nav_database), StatusCode::OK);
    sendPlan(makeFlightPlan("TEST06"), 1);
    ASSERT_TRUE(waitForPlan("TEST06"));
    sendGuidance(makeLateralGuidance(3.25), makeVerticalGuidance(), 1, 1);

    AircraftState state = makeAircraftState();
    state.nav_valid = true;
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    ASSERT_TRUE(navigation_->getLateralGuidance().has_value());

    auto bad_guidance = fcc_fms_arinc429::encodeGuidance(
        makeLateralGuidance(5.0), makeVerticalGuidance(), 2, 1, 0);
    ASSERT_TRUE(bad_guidance.has_value());
    bad_guidance->back().setData(bad_guidance->back().getData() ^ 1U);
    bad_guidance->back().calculateParity();
    deliverFrame(*bad_guidance);
    EXPECT_FALSE(navigation_->getLateralGuidance());
    EXPECT_FALSE(navigation_->getVerticalGuidance());
    navigation_->processNavigationData(state);
    EXPECT_EQ(navigation_->getDataStatus(), FCCFMSDataStatus::INVALID);
    EXPECT_FALSE(navigation_->getLateralGuidance().has_value());
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    sendGuidance(makeLateralGuidance(4.25), makeVerticalGuidance(), 2, 1);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    ASSERT_TRUE(navigation_->hasFreshExternalGuidance());

    ASSERT_EQ(
        submitCurrentAircraftState(director, state),
        StatusCode::OK);

    ASSERT_EQ(director.requestModeEngagement(AutopilotMode::LNAV), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::LNAV), StatusCode::OK);
    AircraftState director_state = state;
    director_state.heading = 260.0;
    director_state.attitude.yaw = 260.0;
    ASSERT_EQ(director.updateFMSGuidance(director_state), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::LNAV);
    EXPECT_NEAR(director.getModeTarget(AutopilotMode::LNAV), 259.94, 0.02);

    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    EXPECT_EQ(navigation_->getDataStatus(), FCCFMSDataStatus::STALE);
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());
    EXPECT_FALSE(navigation_->getLateralGuidance().has_value());
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    director_state.timestamp = state.timestamp;
    EXPECT_NE(director.updateFMSGuidance(director_state), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(director.getCurrentState().selected_heading, state.heading);
}

TEST_F(FCCFMSExternalAcquisitionTest, ExternalUpdateCannotRestoreDisconnectedNavigationMode) {
    RecordProperty("requirements", "FR-AFDM-02 FR-AFDM-06 SR-AFDM-06");
    auto database = std::make_shared<NavigationDatabaseManager>(aircraft_config_);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(fms_, database), StatusCode::OK);
    FMSAutopilotIntegration pending_update(fms_, database);
    ASSERT_EQ(pending_update.initialize(), StatusCode::OK);
    sendPlan(makeFlightPlan("TEST07"), 1);
    ASSERT_TRUE(waitForPlan("TEST07"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 1);
    ASSERT_TRUE(navigation_->hasFreshExternalGuidance());
    ASSERT_EQ(director.processInputs(makeAircraftState(), {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::LNAV), StatusCode::OK);
    ASSERT_EQ(pending_update.setLNAVEnabled(true), StatusCode::OK);
    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    EXPECT_EQ(pending_update.updateGuidance(makeAircraftState(), director),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV));
}

TEST_F(FCCFMSExternalAcquisitionTest, DirectorDropsCachedGuidanceAcrossLegAndPlanRevisions) {
    RecordProperty("requirements", "FR-AFDM-02 IR-FCC-06 IR-AFDM-04");
    auto nav_database = std::make_shared<NavigationDatabaseManager>(aircraft_config_);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(fms_, nav_database), StatusCode::OK);

    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    const auto first_plan = makeFlightPlan("SAMEID");
    sendPlan(first_plan, 1);
    ASSERT_TRUE(waitFor([this] {
        const auto version = fms_->getActivePlanVersion();
        return version && version->revision == 1;
    }));

    auto first_lateral = makeLateralGuidance(2.0);
    first_lateral.target_heading = 89.0;
    first_lateral.desired_track = 90.0;
    sendGuidance(first_lateral, makeVerticalGuidance(), 1, 1, 0);
    ASSERT_TRUE(waitFor([this] { return navigation_->hasFreshExternalGuidance(); }));

    AircraftState state = makeAircraftState();
    ASSERT_EQ(director.processInputs(state, ControlCommands{}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 45.0),
              StatusCode::OK);
    ASSERT_EQ(director.requestModeEngagement(AutopilotMode::LNAV), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::LNAV), StatusCode::OK);
    ASSERT_EQ(director.updateFMSGuidance(state), StatusCode::OK);
    EXPECT_TRUE(director.getCurrentState().heading_target_available);
    EXPECT_NEAR(director.getCurrentState().selected_heading, 89.0, 0.01);
    const auto previous_leg = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC({}, previous_leg.current_mode, previous_leg),
              StatusCode::OK);
    const auto first_target = director.getModeTargetInfo(AutopilotMode::LNAV);
    ASSERT_TRUE(first_target.valid);
    ASSERT_TRUE(first_target.fms_plan_version);
    EXPECT_EQ(first_target.fms_plan_version->revision, 1U);
    auto expired = first_target;
    expired.timestamp -= std::chrono::milliseconds(101);
    EXPECT_EQ(director.validateModeTarget(AutopilotMode::LNAV, expired).status,
              ModeTargetValidity::STALE);
    expired.timestamp = TimePoint::min();
    EXPECT_EQ(director.validateModeTarget(AutopilotMode::LNAV, expired).status,
              ModeTargetValidity::INVALID_TIMESTAMP);

    auto next_leg_lateral = makeLateralGuidance(3.0);
    next_leg_lateral.target_heading = 121.0;
    next_leg_lateral.desired_track = 122.0;
    sendGuidance(next_leg_lateral, makeVerticalGuidance(), 2, 1, 1);
    ASSERT_TRUE(waitFor([this] {
        const auto version = fms_->getActivePlanVersion();
        return version && version->revision == 1 &&
               version->active_waypoint_index == 1;
    }));

    auto state_after_leg_change = director.getCurrentState();
    EXPECT_FALSE(state_after_leg_change.heading_target_available);
    EXPECT_EQ(director.publishCommandToFCC({}, previous_leg.current_mode, previous_leg),
              StatusCode::ERROR_DATA_STALE);
    EXPECT_FALSE(director.getModeTargetInfo(AutopilotMode::LNAV).valid);
    EXPECT_EQ(director.getModeTargetValidation(AutopilotMode::LNAV).status,
              ModeTargetValidity::STALE);
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_FALSE(director.generateControlCommands(state, ControlCommands{}).valid);

    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.updateFMSGuidance(state), StatusCode::OK);
    EXPECT_TRUE(director.getCurrentState().heading_target_available);
    EXPECT_NEAR(director.getCurrentState().selected_heading, 121.0, 0.01);
    EXPECT_EQ(director.publishCommandToFCC({}, previous_leg.current_mode, previous_leg),
              StatusCode::ERROR_DATA_STALE);
    EXPECT_EQ(link->getStatistics().published_messages, 1U);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::LNAV), StatusCode::OK);

    auto second_plan = makeFlightPlan("SAMEID");
    second_plan.waypoints[0].position.latitude_degrees += 0.1;
    sendPlan(second_plan, 2);
    ASSERT_TRUE(waitFor([this] {
        const auto version = fms_->getActivePlanVersion();
        return version && version->revision == 2;
    }));

    state_after_leg_change = director.getCurrentState();
    EXPECT_FALSE(state_after_leg_change.heading_target_available);
    EXPECT_FALSE(director.isModeTargetValid(AutopilotMode::LNAV));
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_FALSE(director.generateControlCommands(state, ControlCommands{}).valid);

    auto revised_lateral = makeLateralGuidance(4.0);
    revised_lateral.target_heading = 151.0;
    revised_lateral.desired_track = 152.0;
    sendGuidance(revised_lateral, makeVerticalGuidance(), 1, 2, 0);
    ASSERT_TRUE(waitFor([this] { return navigation_->hasFreshExternalGuidance(); }));
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.updateFMSGuidance(state), StatusCode::OK);
    EXPECT_TRUE(director.getCurrentState().heading_target_available);
    EXPECT_NEAR(director.getCurrentState().selected_heading, 151.0, 0.01);

    ASSERT_EQ(fms_->invalidateExternalNavigationGuidance(), StatusCode::OK);
    const auto state_after_invalidation = director.getCurrentState();
    EXPECT_FALSE(state_after_invalidation.heading_target_available);
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_FALSE(director.generateControlCommands(state, ControlCommands{}).valid);

    // Restoring the same leg cannot restore the withdrawn reference.
    revised_lateral.target_heading = 171.0;
    sendGuidance(revised_lateral, makeVerticalGuidance(), 2, 2, 0);
    ASSERT_TRUE(waitFor([this] {
        return fms_->hasRequiredExternalGuidance(true, false);
    }));
    EXPECT_FALSE(director.getCurrentState().heading_target_available);
    ASSERT_EQ(director.updateFMSGuidance(makeAircraftState()), StatusCode::OK);
    EXPECT_NEAR(director.getCurrentState().selected_heading, 171.0, 0.01);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    sendPlan(makeFlightPlan("SAMEID"), 3);
    ASSERT_TRUE(waitFor([this] {
        const auto version = fms_->getActivePlanVersion();
        return version && version->revision == 3;
    }));
    ASSERT_EQ(director.processInputs(makeAircraftState(), {}), StatusCode::OK);
    EXPECT_EQ(director.engageMode(AutopilotMode::LNAV), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    sendGuidance(revised_lateral, makeVerticalGuidance(), 1, 3, 0);
    ASSERT_TRUE(waitFor([this] {
        return fms_->hasRequiredExternalGuidance(true, true);
    }));
    ASSERT_EQ(director.processInputs(makeAircraftState(), {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::LNAV), StatusCode::OK);
    ASSERT_EQ(director.updateFMSGuidance(makeAircraftState()), StatusCode::OK);
    EXPECT_NEAR(director.getCurrentState().selected_heading, 171.0, 0.01);
}

TEST(FCCFMSExternalAcquisitionDefaultsTest, ReceivesPlansAndGuidanceThroughTheBusWorkers) {
    RecordProperty("requirements", "FR-AFDM-02 IR-FCC-06 IR-AFDM-04");
    const auto aircraft = makeAircraftConfiguration();
    auto fms = std::make_shared<FMSInterface>(aircraft);
    ASSERT_EQ(fms->initialize(), StatusCode::OK);
    ASSERT_EQ(fms->configureExternalNavigationGuidance(
                  true, std::chrono::milliseconds(100)), StatusCode::OK);

    avionics::ARINC429Interface::Config config;
    config.port_name = "simulation_fms_bus";
    config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    auto bus = std::make_shared<avionics::ARINC429Interface>(config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_TRUE(bus->usesSimulationBackend());
    ASSERT_EQ(bus->runBuiltInTest(), StatusCode::OK);

    FCCFMSNavigationInterface::Config settings;
    settings.external_guidance_required = true;
    settings.max_data_age = std::chrono::milliseconds(100);
    settings.guidance_update_timeout = std::chrono::milliseconds(100);
    FCCFMSNavigationInterface navigation(settings);
    ASSERT_EQ(navigation.initialize(), StatusCode::OK);
    ASSERT_EQ(navigation.connectFMSInterface(fms), StatusCode::OK);
    ASSERT_EQ(navigation.connectARINC429(bus), StatusCode::OK);
    AutopilotFlightDirector director(aircraft);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms, std::make_shared<NavigationDatabaseManager>(aircraft)), StatusCode::OK);

    for (uint16_t revision : {1, 2}) {
        const auto identifier = std::string("ROUTE") + std::to_string(revision);
        const auto plan = fcc_fms_arinc429::encodeFlightPlan(makeFlightPlan(identifier), revision);
        ASSERT_TRUE(plan);
        for (const auto& word : *plan) ASSERT_EQ(bus->transmitWord(word), StatusCode::OK);
        ASSERT_TRUE(waitFor([&] {
            const auto active = navigation.getFlightPlanData();
            return active && active->plan_valid && active->flight_plan_id == identifier;
        }));
        EXPECT_FALSE(navigation.hasFreshExternalGuidance());
        if (revision == 2) {
            const auto pending = director.getCurrentState();
            EXPECT_FALSE(pending.heading_target_available);
            EXPECT_FALSE(pending.altitude_target_available);
            EXPECT_FALSE(pending.vertical_speed_target_available);
            EXPECT_FALSE(director.isModeTargetValid(AutopilotMode::LNAV_VNAV));
        }

        auto vertical = makeVerticalGuidance();
        vertical.target_altitude = 11000.0 + revision * 1000.0;
        vertical.target_vertical_speed_fpm = revision == 1 ? 900.0 : 0.0;
        const auto update = fcc_fms_arinc429::encodeGuidance(
            makeLateralGuidance(2.0 * revision), vertical, 1, revision, 0);
        ASSERT_TRUE(update);
        for (const auto& word : *update) ASSERT_EQ(bus->transmitWord(word), StatusCode::OK);
        ASSERT_TRUE(waitFor([&] { return navigation.hasFreshExternalGuidance(); }));
        const auto state = makeAircraftState();
        ASSERT_EQ(navigation.processNavigationData(state), StatusCode::OK);
        const auto guidance = navigation.getLateralGuidance();
        ASSERT_TRUE(guidance);
        EXPECT_NEAR(guidance->roll_steering_command_deg, 2.0 * revision, 0.001);
        ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
        if (revision == 1) {
            ASSERT_EQ(director.engageMode(AutopilotMode::LNAV_VNAV), StatusCode::OK);
        }
        ASSERT_EQ(director.updateFMSGuidance(state), StatusCode::OK);
        const auto selected = director.getCurrentState();
        EXPECT_EQ(selected.current_mode, AutopilotMode::LNAV_VNAV);
        EXPECT_TRUE(selected.heading_target_available);
        EXPECT_TRUE(selected.altitude_target_available);
        EXPECT_TRUE(selected.vertical_speed_target_available);
        EXPECT_DOUBLE_EQ(selected.selected_altitude, vertical.target_altitude);
        EXPECT_DOUBLE_EQ(selected.selected_vertical_speed, vertical.target_vertical_speed_fpm);
        EXPECT_TRUE(director.isModeTargetValid(AutopilotMode::LNAV_VNAV));
        auto local = fms->computeVerticalGuidance(state);
        ASSERT_TRUE(local.plan_version);
        local.external_source = false;
        local.target_altitude += 1000.0;
        EXPECT_EQ(director.setVNAVGuidance(local, local.timestamp), StatusCode::ERROR_DATA_INVALID);
        EXPECT_DOUBLE_EQ(director.getCurrentState().target_altitude, vertical.target_altitude);
    }

    ASSERT_EQ(navigation.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(FCCFMSExternalAcquisitionTest, ArmedApproachCapturesAndLatchesLossBeforeTheNextModeCycle) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-03 FR-AFDM-04 FR-AFDM-07 FR-AFDM-08 SR-AFDM-06 FR-FCC-04 FR-FCC-05");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("APP1"), 1);
    ASSERT_TRUE(waitForPlan("APP1"));
    auto lateral = makeLateralGuidance(1.0);
    auto vertical = makeApproachVerticalGuidance();
    auto state = makeApproachState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    auto submit = [&] {
        state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
        return director.processInputs(state, {});
    };

    sendGuidance(lateral, vertical, 1, 1, 2);
    state.approach_captured = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(director.getCurrentFlightPhase(), FlightPhase::DESCENT);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    lateral.capture_mode = false;
    sendGuidance(lateral, vertical, 2, 1, 2);
    state.approach_captured = false;
    ASSERT_EQ(submit(), StatusCode::OK);
    ASSERT_EQ(director.getCurrentFlightPhase(), FlightPhase::APPROACH);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);
    const auto snapshot = director.getCurrentState();
    const auto commands = director.generateControlCommands(state, {});
    ASSERT_TRUE(commands.valid);
    EXPECT_TRUE(director.getFlightDirectorCueSnapshot().fresh);
    ASSERT_EQ(director.publishCommandToFCC(commands, snapshot.current_mode, snapshot), StatusCode::OK);

    vertical.vertical_deviation_ft = 125.0;
    sendGuidance(lateral, vertical, 3, 1, 2);
    EXPECT_FALSE(director.getFlightDirectorCueSnapshot().fresh);
    EXPECT_EQ(director.publishCommandToFCC(commands, snapshot.current_mode, snapshot),
              StatusCode::ERROR_DATA_STALE);
    EXPECT_FALSE(director.generateControlCommands(state, {}).valid);

    // Restoring the signal between the command and mode tasks cannot undo a loss.
    sendGuidance(lateral, makeApproachVerticalGuidance(), 4, 1, 2);
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = director.getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
}

TEST_F(FCCFMSExternalAcquisitionTest, ExternalApproachUsesOneCapturedFrameForStateCueAndPublication) {
    RecordProperty("requirements", "FR-AFDM-07 FR-FCC-04 FR-FCC-05");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)),
              StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::SPEED, 136.0), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("APPFRAME"), 1);
    ASSERT_TRUE(waitForPlan("APPFRAME"));

    auto lateral = makeLateralGuidance(1.0);
    auto vertical = makeApproachVerticalGuidance();
    AircraftState aircraft = makeApproachState();
    aircraft.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    auto submit = [&] {
        aircraft.timestamp = aircraft.oldest_contributing_sample =
            std::chrono::steady_clock::now();
        return director.processInputs(aircraft, {});
    };

    lateral.capture_mode = true;
    sendGuidance(lateral, vertical, 1, 1, 2);
    aircraft.approach_captured = true;
    ASSERT_EQ(submit(), StatusCode::OK);

    lateral.capture_mode = false;
    sendGuidance(lateral, vertical, 2, 1, 2);
    aircraft.approach_captured = false;
    ASSERT_EQ(submit(), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);

    bool external_enabled = false;
    const auto sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(external_enabled);
    ASSERT_TRUE(sample);
    const auto reference = basicApproachReference(aircraft_config_, *sample);
    ASSERT_TRUE(reference);

    const auto state = director.getCurrentState();
    ASSERT_TRUE(state.fms_plan_version);
    EXPECT_EQ(*state.fms_plan_version, sample->plan_version);
    EXPECT_EQ(state.approach_guidance_timestamp, sample->timestamp);
    EXPECT_TRUE(state.heading_target_available);
    EXPECT_TRUE(state.altitude_target_available);
    EXPECT_TRUE(state.vertical_speed_target_available);
    EXPECT_DOUBLE_EQ(state.target_heading, sample->target_heading_deg);
    EXPECT_DOUBLE_EQ(state.target_altitude, sample->target_altitude_ft);
    EXPECT_DOUBLE_EQ(state.target_vertical_speed, sample->target_vertical_speed_fpm);
    EXPECT_DOUBLE_EQ(state.target_airspeed, 136.0);

    const auto commands = director.generateControlCommands(aircraft, {});
    ASSERT_TRUE(commands.valid);
    EXPECT_DOUBLE_EQ(commands.pitch, reference->pitch_deg);
    EXPECT_DOUBLE_EQ(commands.pitch_angle_command, reference->pitch_deg);
    EXPECT_DOUBLE_EQ(commands.roll, reference->bank_deg);
    EXPECT_DOUBLE_EQ(commands.bank_angle_command, reference->bank_deg);
    const auto cue = director.getFlightDirectorCueSnapshot();
    ASSERT_TRUE(cue.fresh);
    EXPECT_DOUBLE_EQ(cue.pitch_command_deg, reference->pitch_deg);
    EXPECT_DOUBLE_EQ(cue.roll_command_deg, reference->bank_deg);
    auto wrong_speed = state;
    wrong_speed.target_airspeed += 5.0;
    EXPECT_EQ(director.publishCommandToFCC(commands, AutopilotMode::APPROACH, wrong_speed),
              StatusCode::ERROR_DATA_STALE);
    auto wrong_bank = commands;
    wrong_bank.roll = wrong_bank.bank_angle_command = commands.roll + 1.0;
    EXPECT_EQ(director.publishCommandToFCC(wrong_bank, AutopilotMode::APPROACH, state),
              StatusCode::ERROR_DATA_STALE);
    ASSERT_EQ(director.publishCommandToFCC(commands, AutopilotMode::APPROACH, state),
              StatusCode::OK);

    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_EQ(message.approach_plan, sample->plan_version);
    EXPECT_EQ(message.timestamp_us,
              AFDMFCCCommandInterface::timePointToMicroseconds(sample->timestamp));
    EXPECT_TRUE((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID) != 0U);
    EXPECT_TRUE((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID) != 0U);
    EXPECT_TRUE((message.flags &
                 AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID) != 0U);
    EXPECT_TRUE((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID) != 0U);
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch, reference->pitch_deg);
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll, reference->bank_deg);

    vertical.target_altitude = 1940.0;
    vertical.target_vertical_speed_fpm = -600.0;
    sendGuidance(lateral, vertical, 3, 1, 2);
    EXPECT_FALSE(director.getFlightDirectorCueSnapshot().fresh);
    EXPECT_EQ(director.publishCommandToFCC(commands, AutopilotMode::APPROACH, state),
              StatusCode::ERROR_DATA_STALE);

    const auto updated_commands = director.generateControlCommands(aircraft, {});
    ASSERT_TRUE(updated_commands.valid);
    const auto current_state = director.getCurrentState();
    ASSERT_TRUE(current_state.fms_plan_version);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::APPROACH, current_state),
              StatusCode::OK);
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_GT(message.timestamp_us,
              AFDMFCCCommandInterface::timePointToMicroseconds(sample->timestamp));
    EXPECT_EQ(message.approach_plan, *current_state.fms_plan_version);
}

TEST_F(FCCFMSExternalAcquisitionTest, DirectApproachModeOnlyPublicationComputesBoundedGuidance) {
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState aircraft = makeApproachState();
    aircraft.origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    aircraft.nav_valid = true;
    aircraft.approach_captured = true;
    aircraft.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(aircraft, {}), StatusCode::OK);
    if (director.getActiveMode() != AutopilotMode::APPROACH) {
        ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    }

    const auto generated = director.generateControlCommands(aircraft, {});
    ASSERT_TRUE(generated.valid);
    const auto bounded = limitApproachReference(
        aircraft_config_, {generated.pitch, generated.roll});
    ASSERT_TRUE(bounded);
    EXPECT_TRUE(bounded->matches(generated));
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::APPROACH), StatusCode::OK);

    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_TRUE(message.guidance_commands.valid);
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch, bounded->pitch_deg);
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch_angle_command, bounded->pitch_deg);
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll, bounded->bank_deg);
    EXPECT_DOUBLE_EQ(message.guidance_commands.bank_angle_command, bounded->bank_deg);
}

TEST_F(FCCFMSExternalAcquisitionTest, ScheduledEngagementRequiresCurrentExternalCapture) {
    RecordProperty("requirements", "FR-AFDM-08 SR-AFDM-06");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("APP2"), 1);
    ASSERT_TRUE(waitForPlan("APP2"));
    auto state = makeApproachState();
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = state.localizer_captured = state.glideslope_captured = true;
    ASSERT_EQ(director.updateScheduledAircraftState(state), StatusCode::OK);
    EXPECT_FALSE(director.evaluateEngagementInterlocks(
                     AutopilotMode::APPROACH, state).engagement_permitted);

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    sendGuidance(lateral, makeApproachVerticalGuidance(), 1, 1, 2);
    ASSERT_TRUE(director.evaluateEngagementInterlocks(
                    AutopilotMode::APPROACH, state).engagement_permitted);
    ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.updateScheduledAircraftState(state), StatusCode::OK);
    ASSERT_EQ(director.updateFMSGuidance(state), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
}

TEST_F(FCCFMSExternalAcquisitionTest, ExplicitCaptureEventRechecksBothAxes) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    sendPlan(makeApproachFlightPlan("APP3"), 1);
    ASSERT_TRUE(waitForPlan("APP3"));
    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    auto vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 1, 1, 2);
    const auto state = makeApproachState();
    ASSERT_EQ(director.updateScheduledAircraftState(state), StatusCode::OK);
    vertical.guidance_valid = false;
    sendGuidance(lateral, vertical, 2, 1, 2);
    EXPECT_EQ(director.processFlightPhaseEvent(FlightPhaseEvent::APPROACH_CAPTURED, state),
              TransitionResult::GUARD_REJECTED);
    EXPECT_EQ(director.getCurrentFlightPhase(), FlightPhase::DESCENT);
}

TEST_F(FCCFMSExternalAcquisitionTest, WithdrawalOfEitherAxisRevertsCoupledApproachModes) {
    RecordProperty("requirements", "FR-AFDM-03 FR-AFDM-08 SR-AFDM-06");
    sendPlan(makeApproachFlightPlan("APP4"), 1);
    ASSERT_TRUE(waitForPlan("APP4"));
    uint16_t sequence = 0;
    for (auto mode : {AutopilotMode::APPROACH_LNAV, AutopilotMode::APPROACH_VNAV}) {
        SCOPED_TRACE(static_cast<int>(mode));
        AutopilotFlightDirector director(aircraft_config_);
        ASSERT_EQ(director.initialize(), StatusCode::OK);
        ASSERT_EQ(director.initializeFMSIntegration(
                      fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)), StatusCode::OK);
        auto lateral = makeLateralGuidance(1.0);
        lateral.capture_mode = false;
        auto vertical = makeApproachVerticalGuidance();
        sendGuidance(lateral, vertical, ++sequence, 1, 2);
        auto state = makeApproachState();
        state.flight_phase = FlightPhase::APPROACH;
        ASSERT_EQ(submitCurrentAircraftState(director, state), StatusCode::OK);
        ASSERT_EQ(director.engageMode(mode), StatusCode::OK);
        if (mode == AutopilotMode::APPROACH_LNAV) {
            vertical.guidance_valid = false;
        } else {
            lateral.guidance_valid = false;
        }
        sendGuidance(lateral, vertical, ++sequence, 1, 2);
        ASSERT_EQ(submitCurrentAircraftState(director, state), StatusCode::OK);
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
        const auto history = director.getModeReversionHistory();
        ASSERT_EQ(history.size(), 1U);
        EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
    }
}

TEST_F(FCCFMSExternalAcquisitionTest, AcquiresCoherentExternalGuidanceOnTheRunwayLeg) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-03 FR-AFDM-04 FR-AFDM-07 FR-AFDM-08 SR-AFDM-06 FR-FCC-04 FR-FCC-05");
    bool external_enabled = false;
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));
    EXPECT_TRUE(external_enabled);

    sendPlan(makeApproachFlightPlan("APPROACH1"), 1);
    ASSERT_TRUE(waitForPlan("APPROACH1"));
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));
    EXPECT_TRUE(external_enabled);

    auto vertical = makeVerticalGuidance();
    vertical.vnav_altitude_mode = true;
    sendGuidance(makeLateralGuidance(2.75), vertical, 1, 1, 2);
    const auto sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(sample);
    EXPECT_TRUE(external_enabled);
    EXPECT_EQ(sample->plan_version.revision, 1U);
    EXPECT_EQ(sample->plan_version.active_waypoint_index, 2U);
    EXPECT_GT(sample->timestamp, TimePoint{});
    EXPECT_NEAR(sample->cross_track_error_nm, 0.2, 0.001);
    EXPECT_NEAR(sample->track_angle_error_deg, 1.5, 0.001);
    EXPECT_NEAR(sample->vertical_deviation_ft, 80.0, 0.001);
    EXPECT_NEAR(sample->flight_path_angle_deg, 2.5, 0.001);
    EXPECT_TRUE(sample->capture_mode);
    EXPECT_TRUE(sample->vnav_path_mode);
    EXPECT_TRUE(sample->vnav_altitude_mode);
}

TEST_F(FCCFMSExternalAcquisitionTest, AcquiresChangingLateralFieldsFromEachExternalRunwayFrame) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05");
    sendPlan(makeApproachFlightPlan("APPROACH1A"), 1);
    ASSERT_TRUE(waitForPlan("APPROACH1A"));

    auto first_lateral = makeLateralGuidance(2.0);
    first_lateral.target_heading = 86.5;
    first_lateral.desired_track = 89.25;
    first_lateral.cross_track_error_nm = 0.31;
    first_lateral.track_angle_error_deg = 0.75;
    sendGuidance(first_lateral, makeVerticalGuidance(), 1, 1, 2);

    bool external_enabled = false;
    const auto first_sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(first_sample);
    EXPECT_TRUE(external_enabled);
    EXPECT_NEAR(first_sample->target_heading_deg, 86.5, 0.001);
    EXPECT_NEAR(first_sample->desired_track_deg, 89.25, 0.001);
    EXPECT_NEAR(first_sample->roll_steering_command_deg, 2.0, 0.001);
    EXPECT_NEAR(first_sample->cross_track_error_nm, 0.31, 0.001);
    EXPECT_NEAR(first_sample->track_angle_error_deg, 0.75, 0.001);

    auto second_lateral = makeLateralGuidance(-3.5);
    second_lateral.target_heading = 92.5;
    second_lateral.desired_track = 95.25;
    second_lateral.cross_track_error_nm = -0.42;
    second_lateral.track_angle_error_deg = -1.25;
    sendGuidance(second_lateral, makeVerticalGuidance(), 2, 1, 2);

    const auto second_sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(second_sample);
    EXPECT_TRUE(external_enabled);
    EXPECT_GT(second_sample->timestamp, first_sample->timestamp);
    EXPECT_EQ(second_sample->plan_version, first_sample->plan_version);
    EXPECT_NEAR(second_sample->target_heading_deg, 92.5, 0.001);
    EXPECT_NEAR(second_sample->desired_track_deg, 95.25, 0.001);
    EXPECT_NEAR(second_sample->roll_steering_command_deg, -3.5, 0.001);
    EXPECT_NEAR(second_sample->cross_track_error_nm, -0.42, 0.001);
    EXPECT_NEAR(second_sample->track_angle_error_deg, -1.25, 0.001);
}

TEST_F(FCCFMSExternalAcquisitionTest, RejectsPartialStaleAndWithdrawnApproachPairs) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-04");
    sendPlan(makeApproachFlightPlan("APPROACH2"), 1);
    ASSERT_TRUE(waitForPlan("APPROACH2"));
    bool external_enabled = false;

    sendGuidance(makeLateralGuidance(2.0), FCCVerticalGuidance{}, 1, 1, 2);
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));
    EXPECT_TRUE(external_enabled);

    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 2, 1, 2);
    ASSERT_TRUE(fms_->getApproachGuidance(external_enabled));
    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));

    sendGuidance(makeLateralGuidance(3.0), makeVerticalGuidance(), 3, 1, 2);
    ASSERT_TRUE(fms_->getApproachGuidance(external_enabled));
    sendGuidance(FCCLateralGuidance{}, FCCVerticalGuidance{}, 4, 1, 2);
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));
}

TEST_F(FCCFMSExternalAcquisitionTest, RejectsFutureFramesAndNonRunwayLegs) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-08 FR-FCC-04");
    sendPlan(makeApproachFlightPlan("APPROACH3"), 1);
    ASSERT_TRUE(waitForPlan("APPROACH3"));
    bool external_enabled = false;

    const auto future = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
    LateralGuidanceCommand lateral;
    lateral.target_heading = 89.0;
    lateral.target_track = 91.0;
    lateral.cross_track_error_nm = 0.2;
    lateral.track_angle_error_deg = 1.5;
    lateral.guidance_valid = true;
    VerticalGuidanceCommand vertical;
    vertical.target_altitude = 12000.0;
    vertical.vertical_deviation_ft = 80.0;
    vertical.guidance_valid = true;
    ASSERT_EQ(fms_->publishExternalNavigationGuidance(lateral, vertical, 1, 2, future),
              StatusCode::OK);
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));

    auto missed_plan = makeApproachFlightPlan("MISSED01");
    Waypoint missed = missed_plan.waypoints[2];
    missed.identifier = "MISSD";
    missed.type = WaypointType::MISSED_APPROACH;
    missed.position.latitude_degrees += 0.2;
    missed.procedure_name = "MISSED1";
    missed_plan.waypoints.insert(missed_plan.waypoints.begin() + 2, missed);
    missed_plan.active_waypoint_index = 2;
    sendPlan(missed_plan, 2);
    ASSERT_TRUE(waitForPlan("MISSED01"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 2, 2);
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));

    auto cruise_plan = makeFlightPlan("CRUISE01");
    sendPlan(cruise_plan, 3);
    ASSERT_TRUE(waitForPlan("CRUISE01"));
    sendGuidance(makeLateralGuidance(2.0), makeVerticalGuidance(), 1, 3, 0);
    EXPECT_FALSE(fms_->getApproachGuidance(external_enabled));
    EXPECT_TRUE(external_enabled);
}

TEST(FCCFMSExternalAcquisitionDefaultsTest, InternalFMSGuidanceRemainsEnabledByDefault) {
    const auto config = makeAircraftConfiguration();
    FMSInterface fms(config);
    ASSERT_EQ(fms.initialize(), StatusCode::OK);
    ASSERT_EQ(fms.loadFlightPlan(makeFlightPlan("TEST06")), StatusCode::OK);
    AircraftState state = makeAircraftState();
    ASSERT_EQ(fms.updateCurrentPosition(Position(0.0, 0.0, 10000.0, true)),
              StatusCode::OK);
    ASSERT_EQ(fms.activateNavigationMode(FMSNavigationMode::LNAV), StatusCode::OK);
    const auto guidance = fms.computeLateralGuidance(state);
    EXPECT_TRUE(guidance.guidance_valid);
    EXPECT_FALSE(guidance.external_source);
}

TEST_F(FCCFMSExternalAcquisitionTest, CapturesLiveVerticalFrameFieldsAndRequiresThemToMatch) {
    sendPlan(makeApproachFlightPlan("VERTICAL1"), 1);
    ASSERT_TRUE(waitForPlan("VERTICAL1"));

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    auto vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 1, 1, 2);
    bool external_enabled = false;
    const auto first_sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(first_sample);
    EXPECT_TRUE(external_enabled);
    EXPECT_DOUBLE_EQ(first_sample->target_altitude_ft, vertical.target_altitude);
    EXPECT_DOUBLE_EQ(first_sample->target_vertical_speed_fpm, vertical.target_vertical_speed_fpm);
    EXPECT_DOUBLE_EQ(first_sample->pitch_steering_command_deg,
                     vertical.pitch_steering_command_deg);

    vertical.target_altitude = 1940.0;
    vertical.target_vertical_speed_fpm = -600.0;
    vertical.pitch_steering_command_deg = -1.0;
    sendGuidance(lateral, vertical, 2, 1, 2);
    const auto updated_sample = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(updated_sample);
    EXPECT_GT(updated_sample->timestamp, first_sample->timestamp);
    EXPECT_DOUBLE_EQ(updated_sample->target_altitude_ft, vertical.target_altitude);
    EXPECT_DOUBLE_EQ(updated_sample->target_vertical_speed_fpm,
                     vertical.target_vertical_speed_fpm);
    EXPECT_DOUBLE_EQ(updated_sample->pitch_steering_command_deg,
                     vertical.pitch_steering_command_deg);

    const AircraftState state = makeApproachState();
    const auto expect_changed_vertical_frame_to_lose_capture =
        [&](auto change_sample) {
            ApproachCaptureMonitor monitor;
            ASSERT_TRUE(monitor.update(state, updated_sample));
            auto changed_sample = *updated_sample;
            change_sample(changed_sample);
            EXPECT_FALSE(monitor.update(state, changed_sample));
            EXPECT_TRUE(monitor.lost());
        };
    expect_changed_vertical_frame_to_lose_capture([](ApproachGuidanceSample& sample) {
        sample.target_altitude_ft += 1.0;
    });
    expect_changed_vertical_frame_to_lose_capture([](ApproachGuidanceSample& sample) {
        sample.target_vertical_speed_fpm += 1.0;
    });
    expect_changed_vertical_frame_to_lose_capture([](ApproachGuidanceSample& sample) {
        sample.pitch_steering_command_deg += 0.1;
    });
}

TEST_F(FCCFMSExternalAcquisitionTest, FCCApproachReadRequiresAValidPairedRunwayFrame) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 FR-AFDM-02 FR-AFDM-03");
    sendPlan(makeApproachFlightPlan("BOUNDARY1"), 1);
    ASSERT_TRUE(waitForPlan("BOUNDARY1"));

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    auto vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 1, 1, 2);

    const auto sample = navigation_->tryGetApproachGuidance(TimePoint::max());
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->plan_version.revision, 1U);
    EXPECT_EQ(sample->plan_version.active_waypoint_index, 2U);
    EXPECT_TRUE(navigation_->isApproachGuidanceCurrent(
        sample->plan_version, sample->timestamp, TimePoint::max()));
    EXPECT_FALSE(navigation_->tryGetApproachGuidance(TimePoint::min()));
    EXPECT_FALSE(navigation_->isApproachGuidanceCurrent(
        sample->plan_version, sample->timestamp, TimePoint::min()));

    lateral.capture_mode = true;
    sendGuidance(lateral, vertical, 2, 1, 2);
    EXPECT_FALSE(navigation_->tryGetApproachGuidance(TimePoint::max()));
    EXPECT_FALSE(navigation_->isApproachGuidanceCurrent(
        sample->plan_version, sample->timestamp, TimePoint::max()));

    lateral.capture_mode = false;
    vertical.vnav_path_mode = false;
    sendGuidance(lateral, vertical, 3, 1, 2);
    EXPECT_FALSE(navigation_->tryGetApproachGuidance(TimePoint::max()));

    vertical = makeApproachVerticalGuidance();
    vertical.guidance_valid = false;
    sendGuidance(lateral, vertical, 4, 1, 2);
    EXPECT_FALSE(navigation_->tryGetApproachGuidance(TimePoint::max()));
}

TEST_F(FCCFMSExternalAcquisitionTest, ApproachCurrentnessKeepsTheOriginalSampleLifetime) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 FR-AFDM-02 FR-AFDM-03");
    sendPlan(makeApproachFlightPlan("BOUNDARY2"), 1);
    ASSERT_TRUE(waitForPlan("BOUNDARY2"));

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    const auto vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 1, 1, 2);
    const auto original = navigation_->tryGetApproachGuidance(TimePoint::max());
    ASSERT_TRUE(original);

    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    lateral.roll_steering_command_deg = 1.5;
    sendGuidance(lateral, vertical, 2, 1, 2);
    EXPECT_TRUE(navigation_->tryGetApproachGuidance(TimePoint::max()));
    EXPECT_TRUE(navigation_->isApproachGuidanceCurrent(
        original->plan_version, original->timestamp, TimePoint::max()));

    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const auto refreshed = navigation_->tryGetApproachGuidance(TimePoint::max());
    ASSERT_TRUE(refreshed);
    EXPECT_GT(refreshed->timestamp, original->timestamp);
    EXPECT_FALSE(navigation_->isApproachGuidanceCurrent(
        original->plan_version, original->timestamp, TimePoint::max()));

    sendPlan(makeApproachFlightPlan("BOUNDARY3"), 2);
    ASSERT_TRUE(waitForPlan("BOUNDARY3"));
    sendGuidance(lateral, vertical, 1, 2, 2);
    const auto new_leg = navigation_->tryGetApproachGuidance(TimePoint::max());
    ASSERT_TRUE(new_leg);
    EXPECT_NE(new_leg->plan_version, original->plan_version);
    EXPECT_FALSE(navigation_->isApproachGuidanceCurrent(
        original->plan_version, original->timestamp, TimePoint::max()));
}

TEST_F(FCCFMSExternalAcquisitionTest, RevertsWhenRunwayGuidanceBreaksBetweenModeCycles) {
    RecordProperty("requirements", "FR-AFDM-03 FR-AFDM-08 FR-FCC-04");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)),
              StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("REVERSION1"), 1);
    ASSERT_TRUE(waitForPlan("REVERSION1"));

    auto lateral = makeLateralGuidance(1.0);
    auto vertical = makeApproachVerticalGuidance();
    auto state = makeApproachState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    auto submit = [&] {
        state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
        return director.processInputs(state, {});
    };

    sendGuidance(lateral, vertical, 1, 1, 2);
    state.approach_captured = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    lateral.capture_mode = false;
    sendGuidance(lateral, vertical, 2, 1, 2);
    state.approach_captured = false;
    ASSERT_EQ(submit(), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);
    bool external_enabled = false;
    const auto captured = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(captured);

    vertical.vertical_deviation_ft = 125.0;
    sendGuidance(lateral, vertical, 3, 1, 2);
    const auto broken = fms_->getActivePlanVersion();
    ASSERT_TRUE(broken);
    EXPECT_GT(broken->generation, captured->plan_version.generation);

    vertical = makeApproachVerticalGuidance();
    sendGuidance(lateral, vertical, 4, 1, 2);
    const auto restored = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(restored);
    EXPECT_EQ(restored->plan_version.generation, broken->generation);
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = director.getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
}

TEST_F(FCCFMSExternalAcquisitionTest, RevertsAfterRunwayGuidanceExpiresBeforeItsNextReceipt) {
    RecordProperty("requirements", "FR-AFDM-03 FR-AFDM-08 FR-FCC-04");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)),
              StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("REVERSION2"), 1);
    ASSERT_TRUE(waitForPlan("REVERSION2"));

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    const auto vertical = makeApproachVerticalGuidance();
    auto state = makeApproachState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    sendGuidance(lateral, vertical, 1, 1, 2);
    state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);
    const auto captured = fms_->getActivePlanVersion();
    ASSERT_TRUE(captured);

    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    sendGuidance(lateral, vertical, 2, 1, 2);
    bool external_enabled = false;
    const auto restored = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(restored);
    EXPECT_GT(restored->plan_version.generation, captured->generation);
    state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = director.getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
}

TEST_F(FCCFMSExternalAcquisitionTest, RevertsWhenExternalGuidanceIsDisabledAfterCapture) {
    RecordProperty("requirements", "FR-AFDM-03 FR-AFDM-08 FR-FCC-04");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)),
              StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    sendPlan(makeApproachFlightPlan("REVERSION3"), 1);
    ASSERT_TRUE(waitForPlan("REVERSION3"));

    auto lateral = makeLateralGuidance(1.0);
    lateral.capture_mode = false;
    const auto vertical = makeApproachVerticalGuidance();
    auto state = makeApproachState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    sendGuidance(lateral, vertical, 1, 1, 2);
    state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);

    state.nav_valid = true;
    state.localizer_captured = true;
    state.glideslope_captured = true;
    ASSERT_EQ(fms_->configureExternalNavigationGuidance(
                  false, std::chrono::milliseconds(100)), StatusCode::OK);
    state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = director.getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
}

TEST_F(FCCFMSExternalAcquisitionTest, NonExternalILSReceiverStillCapturesApproach) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-04");
    ASSERT_EQ(fms_->configureExternalNavigationGuidance(
                  false, std::chrono::milliseconds(100)), StatusCode::OK);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initializeFMSIntegration(
                  fms_, std::make_shared<NavigationDatabaseManager>(aircraft_config_)),
              StatusCode::OK);
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                       FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase), StatusCode::OK);
    }
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    auto state = makeApproachState();
    state.nav_valid = true;
    state.localizer_captured = true;
    state.glideslope_captured = true;
    state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::APPROACH);
}

TEST_F(FCCFMSExternalAcquisitionTest, RejectsRegressingAndConflictingFramesAtOneTimestamp) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05");
    sendPlan(makeApproachFlightPlan("TIMESTAMP1"), 1);
    ASSERT_TRUE(waitForPlan("TIMESTAMP1"));

    LateralGuidanceCommand lateral;
    lateral.active_mode = FMSNavigationMode::LNAV;
    lateral.target_heading = 89.0;
    lateral.target_track = 91.0;
    lateral.cross_track_error_nm = 0.2;
    lateral.track_angle_error_deg = 1.5;
    lateral.guidance_valid = true;
    lateral.roll_steering_command_deg = 1.0;
    lateral.distance_to_waypoint_nm = 18.0;
    lateral.capture_mode = false;
    VerticalGuidanceCommand vertical;
    vertical.active_mode = FMSNavigationMode::VNAV;
    vertical.target_altitude = 1920.0;
    vertical.target_vertical_speed = -550.0;
    vertical.vertical_deviation_ft = 80.0;
    vertical.guidance_valid = true;
    vertical.distance_to_tod_nm = 28.0;
    vertical.flight_path_angle_deg = -3.0;
    vertical.pitch_steering_command_deg = 1.5;
    vertical.vnav_path_mode = true;

    const auto received_at = std::chrono::steady_clock::now();
    ASSERT_EQ(fms_->publishExternalNavigationGuidance(
                  lateral, vertical, 1, 2, received_at), StatusCode::OK);
    bool external_enabled = false;
    const auto accepted = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(accepted);
    EXPECT_TRUE(external_enabled);

    auto conflicting_lateral = lateral;
    conflicting_lateral.target_heading += 1.0;
    EXPECT_EQ(fms_->publishExternalNavigationGuidance(
                  conflicting_lateral, vertical, 1, 2, received_at),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(fms_->publishExternalNavigationGuidance(
                  lateral, vertical, 1, 2,
                  received_at - std::chrono::milliseconds(1)),
              StatusCode::ERROR_TIMING_VIOLATION);

    const auto current = fms_->getApproachGuidance(external_enabled);
    ASSERT_TRUE(current);
    EXPECT_EQ(current->timestamp, accepted->timestamp);
    EXPECT_EQ(current->target_heading_deg, accepted->target_heading_deg);
}

}
}
