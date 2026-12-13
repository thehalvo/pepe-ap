#include <gtest/gtest.h>

#include "aircraft_configuration.h"
#include "control_laws.h"
#include "control_surface_mixer.h"
#include "flight_control_computer.h"
#include "redundancy_manager.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

namespace ap {
namespace {

AircraftState makeValidState() {
    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    state.attitude.pitch = 0.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 0.0;
    state.sideslip_angle = 1.0;
    state.vertical_speed = 0.0;
    return state;
}

std::filesystem::path makeConfigurationPath() {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    return std::filesystem::temp_directory_path() /
           ("ap_gain_configuration_" + std::to_string(timestamp) + ".json");
}

bool writeConfiguration(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path);
    if (!output.is_open()) {
        return false;
    }
    output << content;
    return output.good();
}

class AircraftSpecificGainConfigurationTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_TRUE(AircraftConfigurationManager::getInstance().loadConfiguration(
            AircraftType::GENERIC_NARROW_BODY));
    }

    void TearDown() override {
        EXPECT_TRUE(AircraftConfigurationManager::getInstance().loadConfiguration(
            AircraftType::GENERIC_NARROW_BODY));
    }
};

TEST_F(AircraftSpecificGainConfigurationTest, PitchLawUsesConfiguredAttitudeGains) {
    AircraftConfiguration low_config;
    low_config.control_law_params.pitch_attitude = {0.05, 0.0, 0.0};
    AircraftConfiguration high_config = low_config;
    high_config.control_law_params.pitch_attitude = {0.2, 0.0, 0.0};

    PitchControlLaw low_law(low_config);
    PitchControlLaw high_law(high_config);
    const AircraftState state = makeValidState();
    const ControlCommands low_command = low_law.execute(
        state, AutopilotMode::GO_AROUND, ControlLawFlightPhase::CRUISE, 0.1);
    const ControlCommands high_command = high_law.execute(
        state, AutopilotMode::GO_AROUND, ControlLawFlightPhase::CRUISE, 0.1);

    EXPECT_LT(high_command.elevator, low_command.elevator);
}

TEST_F(AircraftSpecificGainConfigurationTest, RollAndYawLawsUseConfiguredAxisGains) {
    AircraftConfiguration low_config;
    low_config.control_law_params.roll_attitude = {0.4, 0.0, 0.0};
    low_config.control_law_params.yaw_damper = {0.2, 0.0, 0.0};
    AircraftConfiguration high_config = low_config;
    high_config.control_law_params.roll_attitude = {1.8, 0.0, 0.0};
    high_config.control_law_params.yaw_damper = {0.6, 0.0, 0.0};

    RollControlLaw low_roll(low_config);
    RollControlLaw high_roll(high_config);
    low_roll.setTargetBankAngle(1.0);
    high_roll.setTargetBankAngle(1.0);

    YawControlLaw low_yaw(low_config);
    YawControlLaw high_yaw(high_config);
    low_yaw.setTurnCoordination(false);
    high_yaw.setTurnCoordination(false);
    low_yaw.setTargetSideslip(1.0);
    high_yaw.setTargetSideslip(1.0);

    AircraftState state = makeValidState();
    state.sideslip_angle = 0.0;
    const ControlCommands low_roll_command = low_roll.execute(
        state, AutopilotMode::NONE, ControlLawFlightPhase::CRUISE, 0.1);
    const ControlCommands high_roll_command = high_roll.execute(
        state, AutopilotMode::NONE, ControlLawFlightPhase::CRUISE, 0.1);
    const ControlCommands low_yaw_command = low_yaw.execute(
        state, AutopilotMode::NONE, ControlLawFlightPhase::CRUISE, 0.1);
    const ControlCommands high_yaw_command = high_yaw.execute(
        state, AutopilotMode::NONE, ControlLawFlightPhase::CRUISE, 0.1);

    EXPECT_GT(high_roll_command.aileron, low_roll_command.aileron);
    EXPECT_GT(high_yaw_command.rudder, low_yaw_command.rudder);
}

TEST_F(AircraftSpecificGainConfigurationTest, UsesConfiguredOuterLoopGains) {
    AircraftConfiguration low_config;
    low_config.control_law_params.altitude_hold = {0.1, 0.0, 0.0};
    AircraftConfiguration high_config = low_config;
    high_config.control_law_params.altitude_hold = {1.0, 0.0, 0.0};

    PitchControlLaw low_law(low_config);
    PitchControlLaw high_law(high_config);
    low_law.setTargetAltitude(10020.0);
    high_law.setTargetAltitude(10020.0);

    const AircraftState state = makeValidState();
    const ControlCommands low_command = low_law.execute(
        state, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.1);
    const ControlCommands high_command = high_law.execute(
        state, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.1);

    EXPECT_LT(high_command.elevator, low_command.elevator);
}

TEST_F(AircraftSpecificGainConfigurationTest, ControlLawManagerUpdatesAllAxisConfigurations) {
    AircraftConfiguration initial(AircraftType::GENERIC_NARROW_BODY);
    ControlLawManager manager(initial);

    AircraftConfiguration updated(AircraftType::GENERIC_WIDE_BODY);
    updated.control_law_params.pitch_attitude = {0.31, 0.0, 0.0};
    updated.control_law_params.roll_attitude = {0.42, 0.0, 0.0};
    updated.control_law_params.yaw_damper = {0.53, 0.0, 0.0};

    manager.setAircraftConfiguration(updated);

    EXPECT_EQ(manager.getAircraftConfiguration().type, AircraftType::GENERIC_WIDE_BODY);
    EXPECT_DOUBLE_EQ(
        manager.getPitchControlLaw().getAircraftConfiguration().control_law_params.pitch_attitude.p_gain,
        0.31);
    EXPECT_DOUBLE_EQ(
        manager.getRollControlLaw().getAircraftConfiguration().control_law_params.roll_attitude.p_gain,
        0.42);
    EXPECT_DOUBLE_EQ(
        manager.getYawControlLaw().getAircraftConfiguration().control_law_params.yaw_damper.p_gain,
        0.53);
}

TEST_F(AircraftSpecificGainConfigurationTest, RedundantChannelUsesItsAircraftConfiguration) {
    AircraftConfiguration low_config(AircraftType::GENERIC_NARROW_BODY);
    low_config.control_law_params.altitude_hold = {0.1, 0.0, 0.0};

    AircraftConfiguration high_config(AircraftType::GENERIC_WIDE_BODY);
    high_config.control_law_params.altitude_hold = {0.8, 0.0, 0.0};

    FCCChannel low_channel(0, low_config);
    FCCChannel high_channel(1, high_config);
    ASSERT_EQ(low_channel.initialize(), StatusCode::OK);
    ASSERT_EQ(high_channel.initialize(), StatusCode::OK);

    low_channel.setTargets(10100.0, 0.0, 0.0);
    high_channel.setTargets(10100.0, 0.0, 0.0);

    SensorData sensor_data;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.rates_valid = true;
    sensor_data.aoa_valid = true;
    sensor_data.state.airspeed = 200.0;
    sensor_data.state.altitude = 10000.0;

    const ControlCommands low_commands =
        low_channel.process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    const ControlCommands high_commands =
        high_channel.process(sensor_data, AutopilotMode::ALTITUDE_HOLD);

    EXPECT_EQ(low_channel.getAircraftConfiguration().type, AircraftType::GENERIC_NARROW_BODY);
    EXPECT_EQ(high_channel.getAircraftConfiguration().type, AircraftType::GENERIC_WIDE_BODY);
    EXPECT_GT(std::abs(high_commands.elevator), std::abs(low_commands.elevator));
}

TEST_F(AircraftSpecificGainConfigurationTest, FccPropagatesConfigurationToControlPaths) {
    FlightControlComputer fcc(50.0);
    AircraftConfiguration config(AircraftType::GENERIC_REGIONAL);
    config.control_law_params.pitch_attitude = {0.37, 0.0, 0.0};

    fcc.setAircraftConfiguration(config);

    ASSERT_NE(fcc.getControlLawManager(), nullptr);
    ASSERT_NE(fcc.getRedundancyManager(), nullptr);
    ASSERT_NE(fcc.getControlSurfaceMixer(), nullptr);
    EXPECT_EQ(fcc.getAircraftConfiguration().type, AircraftType::GENERIC_REGIONAL);
    EXPECT_EQ(fcc.getControlLawManager()->getAircraftConfiguration().type,
              AircraftType::GENERIC_REGIONAL);
    EXPECT_EQ(fcc.getRedundancyManager()->getAircraftConfiguration().type,
              AircraftType::GENERIC_REGIONAL);
    EXPECT_EQ(fcc.getControlSurfaceMixer()->getAircraftConfiguration().type,
              AircraftType::GENERIC_REGIONAL);

    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    EXPECT_EQ(fcc.getRedundancyManager()->getAircraftConfiguration().type,
              AircraftType::GENERIC_REGIONAL);
}

TEST_F(AircraftSpecificGainConfigurationTest, LoadsConventionalSurfaceProfileIntoFcc) {
    RecordProperty("requirements", "FR-FCC-07 PR-FCC-07 SR-FCC-09");
    const auto path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "CUSTOM",
        "aircraft_id": "SURFACE_TEST",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1}
        },
        "control_surfaces": {
            "elevator": {"min_deflection_deg": -18, "max_deflection_deg": 19,
                "coefficient_deg": 21, "max_rate_deg_per_sec": 12, "max_deflection_at_max_load_deg": 10},
            "aileron": {"min_deflection_deg": -12, "max_deflection_deg": 13,
                "coefficient_deg": 16, "max_rate_deg_per_sec": 14, "max_deflection_at_max_load_deg": 8},
            "rudder": {"min_deflection_deg": -17, "max_deflection_deg": 18,
                "coefficient_deg": 20, "max_rate_deg_per_sec": 10, "max_deflection_at_max_load_deg": 9},
            "aileron_pitch_roll_coupling_deg": 0.4
        }
    })json";
    auto& manager = AircraftConfigurationManager::getInstance();
    ASSERT_TRUE(writeConfiguration(path, content));
    const bool loaded = manager.loadConfigurationFromFile(path.string());
    std::filesystem::remove(path);
    ASSERT_TRUE(loaded) << manager.getLastError();

    FlightControlComputer fcc(manager.getConfiguration(), 50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    const auto report = fcc.generatePilotInputIntegrationReport();
    EXPECT_NE(report.find("Elevator travel -18 to 19 deg at up to 12 deg/s"), std::string::npos);
    EXPECT_NE(report.find("Aileron travel -12 to 13 deg at up to 14 deg/s"), std::string::npos);
    EXPECT_NE(report.find("Rudder travel -17 to 18 deg at up to 10 deg/s"), std::string::npos);
    auto* mixer = fcc.getControlSurfaceMixer();
    ASSERT_NE(mixer, nullptr);
    const auto state = makeValidState();
    ControlCommands command;
    command.valid = true;
    mixer->mix(command, state, 0.02);
    command.elevator = command.aileron = command.rudder = 0.5;
    auto frame = mixer->mix(command, state, 0.02);
    EXPECT_DOUBLE_EQ(frame.elevator_left, 0.24);
    EXPECT_DOUBLE_EQ(frame.elevator_right, 0.24);
    EXPECT_DOUBLE_EQ(frame.aileron_left, -0.28);
    EXPECT_DOUBLE_EQ(frame.aileron_right, 0.28);
    EXPECT_DOUBLE_EQ(frame.rudder_upper, 0.2);

    const auto settle = [&] {
        for (int i = 0; i < 200; ++i) frame = mixer->mix(command, state, 0.02);
    };
    settle();
    EXPECT_DOUBLE_EQ(frame.elevator_left, 10.5);
    EXPECT_DOUBLE_EQ(frame.elevator_right, 10.5);
    EXPECT_DOUBLE_EQ(frame.aileron_left, -7.9);
    EXPECT_DOUBLE_EQ(frame.aileron_right, 8.1);
    EXPECT_DOUBLE_EQ(frame.rudder_upper, 10.0);

    command.elevator = command.aileron = command.rudder = 1.0;
    settle();
    EXPECT_DOUBLE_EQ(frame.elevator_right, 19.0);
    EXPECT_DOUBLE_EQ(frame.aileron_left, -12.0);
    EXPECT_DOUBLE_EQ(frame.aileron_right, 13.0);
    EXPECT_DOUBLE_EQ(frame.rudder_upper, 18.0);
    EXPECT_TRUE(frame.elevator_saturated && frame.aileron_saturated && frame.rudder_saturated);
    command.elevator = command.aileron = command.rudder = -1.0;
    settle();
    EXPECT_DOUBLE_EQ(frame.elevator_left, -18.0);
    EXPECT_DOUBLE_EQ(frame.aileron_left, 13.0);
    EXPECT_DOUBLE_EQ(frame.aileron_right, -12.0);
    EXPECT_DOUBLE_EQ(frame.rudder_upper, -17.0);

    auto incomplete = content;
    const std::string field = R"("coefficient_deg": 21,)";
    incomplete.erase(incomplete.find(field), field.size());
    ASSERT_TRUE(writeConfiguration(path, incomplete));
    EXPECT_FALSE(manager.loadConfigurationFromFile(path.string()));
    std::filesystem::remove(path);
    EXPECT_NE(manager.getLastError().find("control_surfaces.elevator"), std::string::npos);
    EXPECT_DOUBLE_EQ(manager.getConfiguration().control_surfaces.elevator.coefficient_deg, 21.0);
}

TEST_F(AircraftSpecificGainConfigurationTest, SurfaceUpdatesPreserveHistoryTrimAndSafeTargets) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 SR-FCC-09");
    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto* mixer = fcc.getControlSurfaceMixer();
    ASSERT_NE(mixer, nullptr);
    auto state = makeValidState();
    ControlCommands command;
    command.valid = true;
    command.elevator = 0.2;
    ControlSurfaceDeflections frame;
    for (int i = 0; i < 30; ++i) frame = mixer->mix(command, state, 0.02);
    ASSERT_DOUBLE_EQ(frame.elevator_left, 5.0);
    ASSERT_EQ(mixer->setTrim(ControlSurfaceType::ELEVATOR_RIGHT, 1.0), StatusCode::OK);
    ASSERT_EQ(mixer->removeSurface(ControlSurfaceType::RUDDER_UPPER), StatusCode::OK);

    AircraftConfiguration next(AircraftType::GENERIC_BUSINESS);
    next.control_surfaces.elevator = {-17.0, 18.0, 16.0, 10.0, 9.0};
    next.control_surfaces.aileron.coefficient_deg = 15.0;
    next.control_surfaces.rudder.coefficient_deg = 18.0;
    ASSERT_EQ(fcc.setAircraftConfiguration(next), StatusCode::OK);
    frame = mixer->mix(command, state, 0.02);
    EXPECT_DOUBLE_EQ(frame.elevator_left, 4.8);
    EXPECT_DOUBLE_EQ(frame.elevator_right, 4.8);
    for (int i = 0; i < 20; ++i) frame = mixer->mix(command, state, 0.02);
    EXPECT_DOUBLE_EQ(frame.elevator_left, 3.2);
    EXPECT_DOUBLE_EQ(frame.elevator_right, 4.2);

    SafeStateControlCommands safe;
    safe.elevator_deg = 8.0;
    safe.aileron_deg = -7.5;
    safe.rudder_deg = 9.0;
    const auto normalized = mixer->convertSafeStateCommands(safe);
    ASSERT_TRUE(normalized.valid);
    EXPECT_DOUBLE_EQ(normalized.elevator, 0.5);
    EXPECT_DOUBLE_EQ(normalized.aileron, -0.5);
    EXPECT_DOUBLE_EQ(normalized.rudder, 0.5);

    command.elevator = 1.0;
    for (int i = 0; i < 50; ++i) frame = mixer->mix(command, state, 0.02, false);
    EXPECT_NEAR(frame.elevator_left, 6.4, 1e-9);
    EXPECT_NEAR(frame.elevator_right, 6.9, 1e-9);

    auto unsafe = next;
    unsafe.control_surfaces.elevator = {-4.0, 4.0, 4.0, 10.0, 3.0};
    EXPECT_EQ(fcc.setAircraftConfiguration(unsafe), StatusCode::ERROR_INVALID_STATE);
    EXPECT_DOUBLE_EQ(mixer->getAircraftConfiguration().control_surfaces.elevator.coefficient_deg, 16.0);
    EXPECT_DOUBLE_EQ(fcc.getAircraftConfiguration().control_surfaces.elevator.coefficient_deg, 16.0);
}

TEST_F(AircraftSpecificGainConfigurationTest, RejectsUnsafeProfilesBeforeAnyControlPathChanges) {
    RecordProperty("requirements", "FR-FCC-07 PR-FCC-07");
    FlightControlComputer fcc(50.0);
    AircraftConfiguration invalid(AircraftType::CUSTOM);
    ControlSurfaceConfig bad_surface;
    bad_surface.limits.max_deflection_at_max_load = -1.0;
    EXPECT_EQ(fcc.getControlSurfaceMixer()->addSurface(bad_surface), StatusCode::INVALID_PARAMETER);
    const auto reject = [&] {
        EXPECT_EQ(fcc.setAircraftConfiguration(invalid), StatusCode::INVALID_CONFIGURATION);
        EXPECT_EQ(fcc.getAircraftConfiguration().type, AircraftType::GENERIC_NARROW_BODY);
        EXPECT_EQ(fcc.getControlSurfaceMixer()->getAircraftConfiguration().type,
                  AircraftType::GENERIC_NARROW_BODY);
        EXPECT_EQ(fcc.getRedundancyManager()->getAircraftConfiguration().type,
                  AircraftType::GENERIC_NARROW_BODY);
        invalid.control_surfaces = {};
    };
    invalid.control_surfaces.elevator.max_deflection_deg = 25.1;
    reject();
    invalid.control_surfaces.aileron.min_deflection_deg = 2.0;
    reject();
    invalid.control_surfaces.rudder.min_deflection_deg = -18.06;
    reject();
    invalid.control_surfaces.rudder.max_rate_deg_per_sec = 15.1;
    reject();
    invalid.control_surfaces.elevator.max_rate_deg_per_sec = 0.0;
    reject();
    invalid.control_surfaces.aileron.coefficient_deg = std::numeric_limits<double>::quiet_NaN();
    reject();
    invalid.control_surfaces.aileron_pitch_roll_coupling_deg = 20.0;
    reject();
    invalid.control_surfaces.elevator.max_deflection_at_max_load_deg = 20.0;
    reject();

    invalid.control_surfaces.elevator.coefficient_deg = -1.0;
    FlightControlComputer malformed(invalid, 50.0);
    EXPECT_EQ(malformed.initialize(), StatusCode::INVALID_CONFIGURATION);
    ASSERT_EQ(malformed.setAircraftConfiguration(AircraftConfiguration{}), StatusCode::OK);
    EXPECT_EQ(malformed.initialize(), StatusCode::OK);
}

TEST_F(AircraftSpecificGainConfigurationTest, LoadsSpecificAircraftGainProfileFromJson) {
    const std::filesystem::path path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "BOEING_737_800",
        "name": "Boeing 737 800 Flight Test Profile",
        "aircraft_id": "B737800_TEST",
        "physical_parameters": {
            "mass_kg": 64100.0,
            "wing_area_m2": 124.6,
            "wing_span_m": 35.8,
            "mean_aerodynamic_chord_m": 4.29
        },
        "flight_envelope_params": {
            "mmo": 0.80,
            "mach_crossover_altitude_ft": 27000.0,
            "vle_knots": 270.0,
            "vlo_extend_knots": 240.0,
            "vlo_retract_knots": 230.0,
            "clean_max_lift_coefficient": 1.55,
            "max_bank_angle_with_flaps_deg": 23.0,
            "flap_aoa_increment_deg_per_flap_degree": 0.08,
            "flap_configurations": [
                {"position_deg": 0.0, "max_speed_knots": 340.0, "min_speed_knots": 200.0,
                 "lift_coefficient_mult": 1.0, "drag_coefficient_mult": 1.0, "name": "CLEAN"},
                {"position_deg": 10.0, "max_speed_knots": 250.0, "min_speed_knots": 160.0,
                 "lift_coefficient_mult": 1.3, "drag_coefficient_mult": 1.2, "name": "FLAPS 10"}
            ]
        },
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.173, "i_gain": 0.047, "d_gain": 0.286},
            "roll_attitude": {"p_gain": 1.684, "i_gain": 0.039, "d_gain": 0.331},
            "yaw_damper": {"p_gain": 0.913, "i_gain": 0.021, "d_gain": 0.247},
            "altitude_hold": {"p_gain": 0.462, "i_gain": 0.031, "d_gain": 0.086},
            "heading_hold": {"p_gain": 0.731, "i_gain": 0.028, "d_gain": 0.094},
            "phase_gains": {
                "cruise": {
                    "pitch_attitude": {"p_gain": 1.041, "i_gain": 0.032, "d_gain": 0.219},
                    "roll_attitude": {"p_gain": 1.492, "i_gain": 0.029, "d_gain": 0.274},
                    "yaw_damper": {"p_gain": 0.842, "i_gain": 0.017, "d_gain": 0.201}
                }
            }
        },
        "gain_calibration": {
            "aerodynamic_data_reference": "aero_database_revision_17",
            "flight_test_data_reference": "flight_test_campaign_42",
            "validation_report_reference": "control_law_validation_report_42",
            "configuration_revision": "cfg_2026_08_04_01",
            "flight_test_validated": true
        },
        "approach_envelope_margins": {
            "pitch_margin_percent": 3.0,
            "bank_margin_percent": 8.0,
            "roll_rate_margin_dps": 5.0,
            "speed_margin_kts": 8.0,
            "aircraft_data_validated": true,
            "aircraft_data_reference": "aircraft flight manual revision 17",
            "validation_report_reference": "approach margin validation report 42",
            "configuration_revision": "cfg_2026_08_04_01"
        }
    })json";

    ASSERT_TRUE(writeConfiguration(path, content));
    AircraftConfigurationManager& manager = AircraftConfigurationManager::getInstance();
    ASSERT_TRUE(manager.loadConfigurationFromFile(path.string())) << manager.getLastError();

    const AircraftConfiguration& loaded = manager.getConfiguration();
    EXPECT_EQ(loaded.type, AircraftType::CUSTOM);
    EXPECT_EQ(loaded.name, "Boeing 737 800 Flight Test Profile");
    EXPECT_EQ(loaded.aircraft_id, "B737800_TEST");
    EXPECT_DOUBLE_EQ(loaded.control_law_params.pitch_attitude.p_gain, 1.173);
    EXPECT_TRUE(loaded.control_law_params.phase_gains_valid);
    EXPECT_DOUBLE_EQ(
        loaded.control_law_params.phase_gains[2].pitch_attitude.p_gain, 1.041);
    EXPECT_TRUE(loaded.gain_calibration.flight_test_validated);
    EXPECT_EQ(loaded.gain_calibration.flight_test_data_reference, "flight_test_campaign_42");
    EXPECT_DOUBLE_EQ(loaded.flight_envelope_params.mmo, 0.80);
    EXPECT_DOUBLE_EQ(loaded.flight_envelope_params.vle, 270.0);
    EXPECT_DOUBLE_EQ(loaded.flight_envelope_params.vlo_extend, 240.0);
    EXPECT_DOUBLE_EQ(loaded.flight_envelope_params.vlo_retract, 230.0);
    ASSERT_EQ(2U, loaded.flight_envelope_params.flap_configurations.size());
    EXPECT_DOUBLE_EQ(
        loaded.flight_envelope_params.flap_configurations[1].max_speed_knots, 250.0);
    EXPECT_TRUE(loaded.approach_envelope_margins.configured);
    EXPECT_TRUE(loaded.approach_envelope_margins.aircraft_data_validated);
    EXPECT_DOUBLE_EQ(loaded.approach_envelope_margins.pitch_margin_percent, 3.0);
    EXPECT_DOUBLE_EQ(loaded.approach_envelope_margins.bank_margin_percent, 8.0);
    EXPECT_EQ(loaded.approach_envelope_margins.aircraft_data_reference,
              "aircraft flight manual revision 17");

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    EXPECT_FALSE(remove_error);
}

TEST_F(AircraftSpecificGainConfigurationTest, RejectsApproachMarginsWithoutValidationEvidence) {
    AircraftConfigurationManager& manager = AircraftConfigurationManager::getInstance();
    const AircraftConfiguration before = manager.getConfiguration();
    const std::filesystem::path path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "CUSTOM",
        "name": "Unvalidated Approach Profile",
        "aircraft_id": "UNVALIDATED_TEST",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1}
        },
        "approach_envelope_margins": {
            "pitch_margin_percent": 3.0,
            "bank_margin_percent": 8.0,
            "roll_rate_margin_dps": 5.0,
            "speed_margin_kts": 8.0,
            "aircraft_data_validated": false,
            "aircraft_data_reference": "aircraft flight manual revision 17",
            "validation_report_reference": "approach margin validation report 42",
            "configuration_revision": "cfg_2026_08_04_01"
        }
    })json";

    ASSERT_TRUE(writeConfiguration(path, content));
    EXPECT_FALSE(manager.loadConfigurationFromFile(path.string()));
    EXPECT_NE(manager.getLastError().find("validated aircraft data references"),
              std::string::npos);
    EXPECT_EQ(manager.getConfiguration().name, before.name);
    EXPECT_EQ(manager.getConfiguration().aircraft_id, before.aircraft_id);

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    EXPECT_FALSE(remove_error);
}

TEST_F(AircraftSpecificGainConfigurationTest, RejectsInvalidProfileWithoutChangingActiveConfiguration) {
    AircraftConfigurationManager& manager = AircraftConfigurationManager::getInstance();
    const AircraftConfiguration before = manager.getConfiguration();
    const std::filesystem::path path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "CUSTOM",
        "name": "Invalid Profile",
        "aircraft_id": "INVALID_TEST",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1001.0, "i_gain": 0.1, "d_gain": 0.1},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1}
        }
    })json";

    ASSERT_TRUE(writeConfiguration(path, content));
    EXPECT_FALSE(manager.loadConfigurationFromFile(path.string()));
    EXPECT_FALSE(manager.getLastError().empty());
    EXPECT_EQ(manager.getConfiguration().name, before.name);
    EXPECT_EQ(manager.getConfiguration().aircraft_id, before.aircraft_id);
    EXPECT_DOUBLE_EQ(manager.getConfiguration().control_law_params.pitch_attitude.p_gain,
                     before.control_law_params.pitch_attitude.p_gain);

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    EXPECT_FALSE(remove_error);
}

TEST_F(AircraftSpecificGainConfigurationTest, LoadsAngleOfAttackResponseParameters) {
    const std::filesystem::path path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "CUSTOM",
        "name": "Response Profile",
        "aircraft_id": "RESPONSE_TEST",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1}
        },
        "aoa_response": {
            "pitch_inertia_kg_m2": 8500000.0,
            "trim_aoa_deg": 4.0,
            "pitch_moment_aoa_per_rad": -1.2,
            "pitch_moment_elevator": -0.08,
            "pitch_damping_per_sec": 3.0,
            "lift_curve_slope_per_rad": 5.2,
            "prediction_horizon_sec": 0.8,
            "response_delay_sec": 0.04
        }
    })json";
    ASSERT_TRUE(writeConfiguration(path, content));
    AircraftConfigurationManager& manager = AircraftConfigurationManager::getInstance();
    ASSERT_TRUE(manager.loadConfigurationFromFile(path.string())) << manager.getLastError();
    const auto& response = manager.getConfiguration().aoa_response;
    EXPECT_DOUBLE_EQ(response.pitch_inertia_kg_m2, 8500000.0);
    EXPECT_DOUBLE_EQ(response.pitch_moment_elevator, -0.08);
    EXPECT_DOUBLE_EQ(response.prediction_horizon_sec, 0.8);
    EXPECT_DOUBLE_EQ(response.response_delay_sec, 0.04);
    std::error_code error;
    std::filesystem::remove(path, error);
    EXPECT_FALSE(error);
}

TEST_F(AircraftSpecificGainConfigurationTest, RejectsInvalidAngleOfAttackResponseParameters) {
    const std::filesystem::path path = makeConfigurationPath();
    const std::string content = R"json({
        "aircraft_type": "CUSTOM",
        "name": "Invalid Response Profile",
        "aircraft_id": "RESPONSE_INVALID",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.1, "d_gain": 0.1}
        },
        "aoa_response": {
            "pitch_inertia_kg_m2": 8500000.0,
            "trim_aoa_deg": 4.0,
            "pitch_moment_aoa_per_rad": -1.2,
            "pitch_moment_elevator": 0.08,
            "pitch_damping_per_sec": 3.0,
            "lift_curve_slope_per_rad": 5.2,
            "prediction_horizon_sec": 0.8,
            "response_delay_sec": 0.04
        }
    })json";
    ASSERT_TRUE(writeConfiguration(path, content));
    AircraftConfigurationManager& manager = AircraftConfigurationManager::getInstance();
    const auto previous = manager.getConfiguration();
    EXPECT_FALSE(manager.loadConfigurationFromFile(path.string()));
    EXPECT_NE(manager.getLastError().find("angle of attack response"), std::string::npos);
    EXPECT_EQ(manager.getConfiguration().aircraft_id, previous.aircraft_id);
    std::error_code error;
    std::filesystem::remove(path, error);
    EXPECT_FALSE(error);
}

}
}
