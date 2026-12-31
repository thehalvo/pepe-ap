#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

PitchControlLaw::PitchControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(std::make_shared<const AircraftConfiguration>(config))
    , target_altitude_(0.0)
    , target_vertical_speed_(0.0)
    , target_pitch_(0.0)
    , glide_slope_(-3.0)
    , fms_guidance_active_(false)
    , fms_flight_path_angle_(0.0)
    , fms_pitch_steering_command_(0.0)
    , previous_error_(0.0)
    , error_integral_(0.0)
    , previous_command_(0.0)
    , previous_altitude_(0.0)
    , last_execution_time_(std::chrono::steady_clock::now())
    , filtered_altitude_error_(0.0)
    , filtered_vertical_speed_(0.0)
    , vertical_speed_estimator_initialized_(false) {

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].pitch_attitude
            : aircraft_config_->control_law_params.pitch_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 0.5;
    limits_.max_integral = 10.0;
}

void PitchControlLaw::setAircraftConfiguration(const AircraftConfiguration& config) {
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].pitch_attitude
            : aircraft_config_->control_law_params.pitch_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

void PitchControlLaw::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    aircraft_config_ = std::move(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].pitch_attitude
            : aircraft_config_->control_law_params.pitch_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

AircraftConfiguration PitchControlLaw::getAircraftConfiguration() const {
    return *aircraft_config_;
}

ControlCommands PitchControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                         ControlLawFlightPhase phase, double dt) {
    return execute(state, mode, phase, dt, nullptr);
}

ControlCommands PitchControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                         ControlLawFlightPhase phase, double dt,
                                         const ApproachReference* approach) {
    ControlCommands commands;

    if (dt > 0.1) {
        dt = 0.1;
    } else if (dt < 0.001) {
        dt = 0.001;
    }

    last_execution_time_ = std::chrono::steady_clock::now();

    double pitch_command = 0.0;

    const bool go_around = mode == AutopilotMode::GO_AROUND;
    if (go_around) {
        const auto reference = limitGoAroundReference(*aircraft_config_, {selected_pitch_deg_});
        if (!reference.valid() || !std::isfinite(state.attitude.pitch) ||
            !std::isfinite(state.pitch_rate) || !std::isfinite(dt)) {
            return {};
        }
        target_pitch_ = reference.pitch_deg;
        commands.pitch = commands.pitch_angle_command = target_pitch_;
        commands.valid = true;
    }
    if (go_around != go_around_active_) {
        // Discard errors from the previous objective but retain the actual elevator for slew limiting.
        previous_error_ = go_around ? target_pitch_ - state.attitude.pitch : 0.0;
        error_integral_ = 0.0;
        filtered_altitude_error_ = 0.0;
        vertical_speed_estimator_initialized_ = false;
        go_around_active_ = go_around;
        if (!go_around) {
            selected_pitch_deg_ = GO_AROUND_INITIAL_PITCH_DEG;
        }
    }

    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            pitch_command = calculateAltitudeHoldCommand(state, phase, dt);
            break;

        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
        case AutopilotMode::VERTICAL_SPEED:
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
            pitch_command = calculateVerticalSpeedCommand(state, phase, dt);
            break;

        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::AUTOLAND:
            if (approach) {
                target_pitch_ = approach->pitch_deg;
                commands.pitch = commands.pitch_angle_command = target_pitch_;
            } else if (fms_guidance_active_) {
                target_pitch_ = std::clamp(
                    fms_flight_path_angle_ + fms_pitch_steering_command_,
                    -15.0,
                    15.0);
            } else {
                target_pitch_ = glide_slope_;
            }
            pitch_command = calculatePitchAttitudeCommand(state, phase, dt);
            break;

        case AutopilotMode::GO_AROUND:
            pitch_command = calculatePitchAttitudeCommand(state, ControlLawFlightPhase::GO_AROUND, dt);
            break;

        default:
            target_pitch_ = 0.0;
            pitch_command = calculatePitchAttitudeCommand(state, phase, dt);
            break;
    }

    pitch_command = applyRateLimiting(pitch_command, dt);

    commands.elevator = std::clamp(pitch_command, limits_.min_command, limits_.max_command);
    previous_command_ = commands.elevator;
    previous_altitude_ = state.altitude;

    return commands;
}

void PitchControlLaw::reset() {
    go_around_active_ = false;
    selected_pitch_deg_ = GO_AROUND_INITIAL_PITCH_DEG;
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_altitude_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
    filtered_altitude_error_ = 0.0;
    filtered_vertical_speed_ = 0.0;
    vertical_speed_estimator_initialized_ = false;
    fms_guidance_active_ = false;
    fms_flight_path_angle_ = 0.0;
    fms_pitch_steering_command_ = 0.0;
}

bool PitchControlLaw::isValid(const AircraftState& state) const {
    if (state.airspeed < 60.0) {
        return false;
    }

    if (std::abs(state.attitude.pitch) > 30.0) {
        return false;
    }

    return true;
}

void PitchControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void PitchControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void PitchControlLaw::setTargetAltitude(Feet altitude) {
    target_altitude_ = altitude;
}

void PitchControlLaw::setTargetVerticalSpeed(double vertical_speed) {
    target_vertical_speed_ = std::clamp(vertical_speed, -3000.0, 3000.0);
}

void PitchControlLaw::setTargetPitch(Degrees pitch) {
    selected_pitch_deg_ = pitch;
}

void PitchControlLaw::setGlideSlope(Degrees glide_slope) {
    glide_slope_ = glide_slope;
}

void PitchControlLaw::setFMSGuidance(Degrees flight_path_angle,
                                     Degrees pitch_steering_command) {
    if (!std::isfinite(flight_path_angle) ||
        !std::isfinite(pitch_steering_command)) {
        clearFMSGuidance();
        return;
    }

    fms_guidance_active_ = true;
    fms_flight_path_angle_ = std::clamp(flight_path_angle, -15.0, 15.0);
    fms_pitch_steering_command_ = std::clamp(pitch_steering_command, -15.0, 15.0);
}

void PitchControlLaw::clearFMSGuidance() {
    fms_guidance_active_ = false;
    fms_flight_path_angle_ = 0.0;
    fms_pitch_steering_command_ = 0.0;
}

double PitchControlLaw::getEstimatedVerticalSpeed() const {
    return filtered_vertical_speed_;
}

double PitchControlLaw::getTargetVerticalSpeed() const {
    return target_vertical_speed_;
}

bool PitchControlLaw::isVerticalSpeedEstimatorInitialized() const {
    return vertical_speed_estimator_initialized_;
}

ControlGains PitchControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t idx = static_cast<size_t>(phase);
    if (idx < phase_gains_.size()) {
        return phase_gains_[idx];
    }
    return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
}

ControlGains PitchControlLaw::getAltitudeHoldGainsForPhase(ControlLawFlightPhase phase) const {
    size_t idx = static_cast<size_t>(phase);
    if (idx >= phase_gains_.size()) {
        idx = static_cast<size_t>(ControlLawFlightPhase::CRUISE);
    }

    if (aircraft_config_->control_law_params.phase_gains_valid) {
        return makeControlGains(
            aircraft_config_->control_law_params.phase_gains[idx].altitude_hold);
    }

    return makeControlGains(aircraft_config_->control_law_params.altitude_hold);
}

double PitchControlLaw::applyRateLimiting(double command, double dt) {
    double max_delta = limits_.max_rate * dt;
    double delta = command - previous_command_;
    delta = std::clamp(delta, -max_delta, max_delta);
    return previous_command_ + delta;
}

double PitchControlLaw::calculateAltitudeHoldCommand(const AircraftState& state,
                                                     ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getAltitudeHoldGainsForPhase(phase);

    double altitude_error = target_altitude_ - state.altitude;

    constexpr double FILTER_ALPHA = 0.2;
    filtered_altitude_error_ = FILTER_ALPHA * altitude_error + (1.0 - FILTER_ALPHA) * filtered_altitude_error_;

    double target_vs = std::clamp(filtered_altitude_error_ * 0.1, -2000.0, 2000.0);

    double vs_error = target_vs - state.vertical_speed;

    double p_term = gains.proportional * vs_error * 0.001;

    error_integral_ += vs_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.001;

    double error_derivative = (vs_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.0001;
    previous_error_ = vs_error;

    return -(p_term + i_term + d_term);
}

double PitchControlLaw::calculateVerticalSpeedCommand(const AircraftState& state,
                                                      ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getAltitudeHoldGainsForPhase(phase);

    if (!vertical_speed_estimator_initialized_) {
        filtered_vertical_speed_ = state.vertical_speed;
        vertical_speed_estimator_initialized_ = true;
    } else {
        double raw_vs = (state.altitude - previous_altitude_) / dt * 60.0;
        constexpr double FILTER_ALPHA = 0.2;
        raw_vs = std::clamp(raw_vs, -8000.0, 6000.0);
        filtered_vertical_speed_ = FILTER_ALPHA * raw_vs + (1.0 - FILTER_ALPHA) * filtered_vertical_speed_;
        filtered_vertical_speed_ = std::clamp(filtered_vertical_speed_, -8000.0, 6000.0);
    }

    double vs_error = target_vertical_speed_ - filtered_vertical_speed_;

    double p_term = gains.proportional * vs_error * 0.001;

    error_integral_ += vs_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.001;

    double error_derivative = (vs_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.0001;
    previous_error_ = vs_error;

    return -(p_term + i_term + d_term);
}

double PitchControlLaw::calculatePitchAttitudeCommand(const AircraftState& state,
                                                      ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);

    double pitch_error = target_pitch_ - state.attitude.pitch;

    double p_term = gains.proportional * pitch_error * 0.02;

    error_integral_ += pitch_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.02;

    // During Go Around the selected reference can change as energy guidance is
    // updated. Differentiate measured pitch instead of the error so a target
    // change cannot create a false damping command against the new cue.
    const double error_derivative = go_around_active_
        ? -state.pitch_rate
        : (pitch_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.01;
    previous_error_ = pitch_error;

    double ff_term = gains.feed_forward * target_pitch_ * 0.01;

    return -(p_term + i_term + d_term + ff_term);
}

} // namespace ap
