#include "control_laws.h"
#include "approach_guidance.h"
#include <iostream>
#include <limits>
#include <cmath>
#include <stdexcept>

namespace ap {

namespace {

const AircraftConfiguration& requireConfiguration(
    const std::shared_ptr<const AircraftConfiguration>& config) {
    if (!config) throw std::invalid_argument("Control law configuration is required");
    return *config;
}

}

ControlLawManager::ControlLawManager(const AircraftConfiguration& config)
    : aircraft_config_(std::make_shared<const AircraftConfiguration>(config))
    , pitch_control_law_(config)
    , roll_control_law_(config)
    , yaw_control_law_(config)
    , current_phase_(ControlLawFlightPhase::CRUISE)
    , last_execution_time_(std::chrono::steady_clock::now()) {
    pitch_control_law_.setAircraftConfigurationShared(aircraft_config_);
    roll_control_law_.setAircraftConfigurationShared(aircraft_config_);
    yaw_control_law_.setAircraftConfigurationShared(aircraft_config_);
}

ControlLawManager::ControlLawManager(
    std::shared_ptr<const AircraftConfiguration> config)
    : aircraft_config_(std::move(config))
    , pitch_control_law_(requireConfiguration(aircraft_config_))
    , roll_control_law_(requireConfiguration(aircraft_config_))
    , yaw_control_law_(requireConfiguration(aircraft_config_))
    , current_phase_(ControlLawFlightPhase::CRUISE)
    , last_execution_time_(std::chrono::steady_clock::now()) {
    pitch_control_law_.setAircraftConfigurationShared(aircraft_config_);
    roll_control_law_.setAircraftConfigurationShared(aircraft_config_);
    yaw_control_law_.setAircraftConfigurationShared(aircraft_config_);
}

void ControlLawManager::setAircraftConfiguration(const AircraftConfiguration& config) {
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);
    pitch_control_law_.setAircraftConfigurationShared(aircraft_config_);
    roll_control_law_.setAircraftConfigurationShared(aircraft_config_);
    yaw_control_law_.setAircraftConfigurationShared(aircraft_config_);
    previous_commands_ = ControlCommands{};
}

void ControlLawManager::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    aircraft_config_ = std::move(config);
    pitch_control_law_.setAircraftConfigurationShared(aircraft_config_);
    roll_control_law_.setAircraftConfigurationShared(aircraft_config_);
    yaw_control_law_.setAircraftConfigurationShared(aircraft_config_);
    previous_commands_ = ControlCommands{};
}

AircraftConfiguration ControlLawManager::getAircraftConfiguration() const {
    return *aircraft_config_;
}

bool FMSGuidanceTargets::hasValidApproachReference(
    const AircraftConfiguration& config) const noexcept {
    if (!approach || lateral_valid != vertical_valid) return false;
    const auto expected = lateral_valid ? basicApproachReference(config, *this)
                                        : limitApproachReference(config, *approach);
    return expected && expected->pitch_deg == approach->pitch_deg &&
           expected->bank_deg == approach->bank_deg;
}

void ControlLawManager::setFMSGuidance(const FMSGuidanceTargets& guidance) {
    const auto finite = [](double value) {
        return std::isfinite(value);
    };

    const bool lateral_valid = guidance.lateral_valid &&
        finite(guidance.target_heading_deg) &&
        finite(guidance.desired_track_deg) &&
        finite(guidance.cross_track_error_nm) &&
        finite(guidance.track_angle_error_deg) &&
        finite(guidance.roll_steering_command_deg);

    if (lateral_valid) {
        roll_control_law_.setTargetHeading(guidance.target_heading_deg);
        roll_control_law_.setTargetTrack(guidance.desired_track_deg);
        roll_control_law_.setFMSGuidance(
            guidance.roll_steering_command_deg,
            guidance.track_angle_error_deg);
    } else {
        roll_control_law_.clearFMSGuidance();
    }

    const bool vertical_valid = guidance.vertical_valid &&
        finite(guidance.target_altitude_ft) &&
        finite(guidance.target_vertical_speed_fpm) &&
        finite(guidance.vertical_deviation_ft) &&
        finite(guidance.flight_path_angle_deg) &&
        finite(guidance.pitch_steering_command_deg);

    if (vertical_valid) {
        pitch_control_law_.setTargetAltitude(guidance.target_altitude_ft);
        pitch_control_law_.setTargetVerticalSpeed(guidance.target_vertical_speed_fpm);
        pitch_control_law_.setFMSGuidance(
            guidance.flight_path_angle_deg,
            guidance.pitch_steering_command_deg);
    } else {
        pitch_control_law_.clearFMSGuidance();
    }
}

ControlCommands ControlLawManager::executeAll(const AircraftState& state, AutopilotMode mode,
                                               ControlLawFlightPhase phase, double dt,
                                               const FMSGuidanceTargets& guidance) {
    ControlCommands combined_commands;

    const bool go_around = mode == AutopilotMode::GO_AROUND;
    if (go_around) {
        phase = ControlLawFlightPhase::GO_AROUND;
        pitch_control_law_.setTargetPitch(guidance.go_around_pitch_deg);
        roll_control_law_.setTargetBankAngle(0.0);
    }
    current_phase_ = phase;
    const auto vertical_mode = !go_around && mode != AutopilotMode::NONE &&
        getAutopilotModeAxes(guidance.vertical_mode).vertical ? guidance.vertical_mode : mode;
    const auto lateral_mode = !go_around && mode != AutopilotMode::NONE &&
        getAutopilotModeAxes(guidance.lateral_mode).lateral ? guidance.lateral_mode : mode;
    // A live pair belongs to this invocation only. Retaining one axis could
    // steer a later mode with a reference from an earlier runway leg.
    const ApproachReference* approach = nullptr;
    if (mode == AutopilotMode::APPROACH &&
        (guidance.approach || guidance.lateral_valid || guidance.vertical_valid)) {
        if (lateral_mode != mode || vertical_mode != mode ||
            !guidance.hasValidApproachReference(*aircraft_config_) ||
            !std::isfinite(state.attitude.roll) || !std::isfinite(state.attitude.pitch)) {
            return {};
        }
        approach = &*guidance.approach;
    }
    ControlCommands pitch_commands = pitch_control_law_.execute(state, vertical_mode, phase, dt, approach);
    if (go_around && !pitch_commands.valid) {
        return {};
    }
    combined_commands.pitch = pitch_commands.pitch;
    combined_commands.pitch_angle_command = pitch_commands.pitch_angle_command;
    combined_commands.elevator = pitch_commands.elevator;

    ControlCommands roll_commands = roll_control_law_.execute(state, lateral_mode, phase, dt, approach);
    combined_commands.roll = roll_commands.roll;
    combined_commands.bank_angle_command = roll_commands.bank_angle_command;
    combined_commands.aileron = roll_commands.aileron;

    ControlCommands yaw_commands = yaw_control_law_.execute(state, mode, phase, dt);
    combined_commands.rudder = yaw_commands.rudder;

    applyCrossChannelCoordination(combined_commands, state, phase);

    combined_commands = validateCommands(combined_commands, state);
    if (fep_ && state.angle_of_attack > 12.0) {
        // Resume from the protected elevator when the incidence restriction clears.
        pitch_control_law_.previous_command_ = combined_commands.elevator;
    }

    previous_commands_ = combined_commands;
    last_execution_time_ = std::chrono::steady_clock::now();

    return combined_commands;
}

void ControlLawManager::resetAll() {
    pitch_control_law_.reset();
    roll_control_law_.reset();
    yaw_control_law_.reset();
    previous_commands_ = ControlCommands{};
}

void ControlLawManager::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void ControlLawManager::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void ControlLawManager::setFlightPhase(ControlLawFlightPhase phase) {
    current_phase_ = phase;
}

ControlLawFlightPhase ControlLawManager::getFlightPhase() const {
    return current_phase_;
}

ControlLawFlightPhase ControlLawManager::determineFlightPhase(const AircraftState& state, AutopilotMode mode) const {
    if (mode == AutopilotMode::GO_AROUND) {
        return ControlLawFlightPhase::GO_AROUND;
    }

    if (state.altitude < 100.0 && state.airspeed < 80.0) {
        return ControlLawFlightPhase::TAKEOFF;
    }

    if (state.altitude < 1500.0 && state.vertical_speed > 500.0) {
        return ControlLawFlightPhase::CLIMB;
    }

    if (state.vertical_speed > 100.0) {
        return ControlLawFlightPhase::CLIMB;
    }

    if (state.vertical_speed < -100.0) {
        return ControlLawFlightPhase::DESCENT;
    }

    if (mode == AutopilotMode::APPROACH || mode == AutopilotMode::APPROACH_LNAV || mode == AutopilotMode::APPROACH_VNAV) {
        return ControlLawFlightPhase::APPROACH;
    }

    if (mode == AutopilotMode::AUTOLAND) {
        if (state.altitude < 50.0) {
            return ControlLawFlightPhase::LANDING;
        }
        return ControlLawFlightPhase::APPROACH;
    }

    return ControlLawFlightPhase::CRUISE;
}

PitchControlLaw& ControlLawManager::getPitchControlLaw() {
    return pitch_control_law_;
}

RollControlLaw& ControlLawManager::getRollControlLaw() {
    return roll_control_law_;
}

YawControlLaw& ControlLawManager::getYawControlLaw() {
    return yaw_control_law_;
}

ControlCommands ControlLawManager::validateCommands(const ControlCommands& commands, const AircraftState& state) {
    ControlCommands validated = commands;

    validated.elevator = std::clamp(validated.elevator, -1.0, 1.0);
    validated.aileron = std::clamp(validated.aileron, -1.0, 1.0);
    validated.rudder = std::clamp(validated.rudder, -1.0, 1.0);
    validated.throttle = std::clamp(validated.throttle, 0.0, 1.0);

    if (fep_ && state.angle_of_attack > 12.0) {
        // Negative elevator increases pitch. Keep nose down recovery available.
        const double permitted_pitch_up = std::max(0.0, 1.0 - (state.angle_of_attack - 12.0) / 5.0);
        validated.elevator = std::max(validated.elevator, -permitted_pitch_up);
    }

    if (checkSaturation(validated)) {
        double scale = 0.95;
        if (std::abs(validated.elevator) > 0.95) {
            validated.elevator *= scale;
        }
        if (std::abs(validated.aileron) > 0.95) {
            validated.aileron *= scale;
        }
        if (std::abs(validated.rudder) > 0.95) {
            validated.rudder *= scale;
        }
    }

    validated.valid = true;

    return validated;
}

void ControlLawManager::applyCrossChannelCoordination(ControlCommands& commands, const AircraftState& state, ControlLawFlightPhase phase) {
    const double turn_coordination_gain = 0.3;

    if (std::abs(commands.aileron) > 0.1 && std::abs(state.attitude.roll) > 5.0) {
        double coordinated_rudder = turn_coordination_gain * commands.aileron;
        commands.rudder += coordinated_rudder;
        commands.rudder = std::clamp(commands.rudder, -1.0, 1.0);
    }

    if (phase == ControlLawFlightPhase::TAKEOFF || phase == ControlLawFlightPhase::LANDING) {
        if (std::abs(state.attitude.roll) > 3.0) {
            double roll_correction = -0.1 * state.attitude.roll / 3.0;
            commands.aileron += roll_correction;
            commands.aileron = std::clamp(commands.aileron, -1.0, 1.0);
        }
    }
}

bool ControlLawManager::checkSaturation(const ControlCommands& commands) const {
    const double saturation_threshold = 0.95;

    return std::abs(commands.elevator) >= saturation_threshold ||
           std::abs(commands.aileron) >= saturation_threshold ||
           std::abs(commands.rudder) >= saturation_threshold;
}

} // namespace ap
