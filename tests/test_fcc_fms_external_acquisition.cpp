#include <gtest/gtest.h>

#include "autopilot_flight_director.h"
#include "fcc_fms_arinc429_protocol.h"
#include "fcc_fms_navigation_interface.h"
#include "fms_interface.h"
#include "navigation_database.h"

#include <chrono>
#include <cmath>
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
    state.flight_phase = FlightPhase::CRUISE;
    return state;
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

    void sendPlan(const FlightPlan& plan, uint16_t revision) {
        const auto words = fcc_fms_arinc429::encodeFlightPlan(plan, revision);
        ASSERT_TRUE(words.has_value());
        bus_->deliver(*words);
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
        bus_->deliver(*words);
    }

    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<TestARINC429Bus> bus_;
    std::shared_ptr<FCCFMSNavigationInterface> navigation_;
};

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
}

TEST_F(FCCFMSExternalAcquisitionTest, RevisionCommitPreservesBusOrderAndRejectsOldGuidance) {
    const auto first_plan = makeFlightPlan("TEST06");
    sendPlan(first_plan, 1);
    ASSERT_TRUE(waitForPlan("TEST06"));

    sendGuidance(makeLateralGuidance(3.25), makeVerticalGuidance(), 1, 1);
    AircraftState state = makeAircraftState();
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    auto external_lateral = navigation_->getLateralGuidance();
    ASSERT_TRUE(external_lateral.has_value());
    EXPECT_NEAR(external_lateral->roll_steering_command_deg, 3.25, 0.001);
    EXPECT_TRUE(navigation_->hasFreshExternalGuidance());

    const auto second_plan = makeFlightPlan("TEST07");
    const auto second_words = fcc_fms_arinc429::encodeFlightPlan(second_plan, 2);
    ASSERT_TRUE(second_words.has_value());
    const size_t split = second_words->size() / 2;
    bus_->deliver(std::vector<avionics::ARINC429Word>(
        second_words->begin(), second_words->begin() + split));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    sendGuidance(makeLateralGuidance(4.5), makeVerticalGuidance(), 2, 1);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    external_lateral = navigation_->getLateralGuidance();
    ASSERT_TRUE(external_lateral.has_value());
    EXPECT_NEAR(external_lateral->roll_steering_command_deg, 4.5, 0.001);

    bus_->deliver(std::vector<avionics::ARINC429Word>(
        second_words->begin() + split, second_words->end()));
    ASSERT_TRUE(waitForPlan("TEST07"));
    EXPECT_FALSE(navigation_->hasFreshExternalGuidance());
    EXPECT_FALSE(navigation_->getLateralGuidance().has_value());
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    sendGuidance(makeLateralGuidance(6.75), makeVerticalGuidance(), 1, 2);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    external_lateral = navigation_->getLateralGuidance();
    ASSERT_TRUE(external_lateral.has_value());
    EXPECT_NEAR(external_lateral->roll_steering_command_deg, 6.75, 0.001);

    sendGuidance(makeLateralGuidance(-3.0), makeVerticalGuidance(), 3, 1);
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
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    const auto active = navigation_->getActiveWaypoint();
    ASSERT_TRUE(active);
    EXPECT_EQ(active->identifier, plan.waypoints[1].identifier);
    sendGuidance(makeLateralGuidance(5.0), makeVerticalGuidance(), 4, 1, 0);
    EXPECT_EQ(fms_->getActiveFlightPlan().active_waypoint_index, 1U);
    const auto guidance = navigation_->getLateralGuidance();
    ASSERT_TRUE(guidance);
    EXPECT_NEAR(guidance->roll_steering_command_deg, 4.0, 0.001);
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
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    ASSERT_TRUE(navigation_->getLateralGuidance().has_value());

    auto bad_guidance = fcc_fms_arinc429::encodeGuidance(
        makeLateralGuidance(5.0), makeVerticalGuidance(), 2, 1, 0);
    ASSERT_TRUE(bad_guidance.has_value());
    bad_guidance->back().setData(bad_guidance->back().getData() ^ 1U);
    bad_guidance->back().calculateParity();
    bus_->deliver(*bad_guidance);
    EXPECT_FALSE(navigation_->getLateralGuidance());
    EXPECT_FALSE(navigation_->getVerticalGuidance());
    navigation_->processNavigationData(state);
    EXPECT_EQ(navigation_->getDataStatus(), FCCFMSDataStatus::INVALID);
    EXPECT_FALSE(navigation_->getLateralGuidance().has_value());
    EXPECT_FALSE(fms_->computeLateralGuidance(state).guidance_valid);

    sendGuidance(makeLateralGuidance(4.25), makeVerticalGuidance(), 2, 1);
    ASSERT_EQ(navigation_->processNavigationData(state), StatusCode::OK);
    ASSERT_TRUE(navigation_->hasFreshExternalGuidance());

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
}

TEST(FCCFMSExternalAcquisitionDefaultsTest, ReceivesPlansAndGuidanceThroughTheBusWorkers) {
    RecordProperty("requirements", "IR-FCC-06 IR-AFDM-04");
    auto fms = std::make_shared<FMSInterface>(makeAircraftConfiguration());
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

        const auto update = fcc_fms_arinc429::encodeGuidance(
            makeLateralGuidance(2.0 * revision), makeVerticalGuidance(), 1, revision, 0);
        ASSERT_TRUE(update);
        for (const auto& word : *update) ASSERT_EQ(bus->transmitWord(word), StatusCode::OK);
        ASSERT_TRUE(waitFor([&] { return navigation.hasFreshExternalGuidance(); }));
        ASSERT_EQ(navigation.processNavigationData(makeAircraftState()), StatusCode::OK);
        const auto guidance = navigation.getLateralGuidance();
        ASSERT_TRUE(guidance);
        EXPECT_NEAR(guidance->roll_steering_command_deg, 2.0 * revision, 0.001);
    }

    ASSERT_EQ(navigation.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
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

}
}
