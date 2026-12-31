#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

RollControlLaw::RollControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(std::make_shared<const AircraftConfiguration>(config))
    , target_heading_(0.0)
    , target_bank_angle_(0.0)
    , target_track_(0.0)
    , localizer_deviation_(0.0)
    , fms_guidance_active_(false)
    , fms_roll_steering_command_(0.0)
    , fms_track_angle_error_(0.0)
    , previous_error_(0.0)
    , error_integral_(0.0)
    , previous_command_(0.0)
    , previous_heading_(0.0)
    , last_execution_time_(std::chrono::steady_clock::now())
    , filtered_heading_error_(0.0)
    , filtered_bank_angle_(0.0) {

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].roll_attitude
            : aircraft_config_->control_law_params.roll_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 0.6;
    limits_.max_integral = 10.0;
}

void RollControlLaw::setAircraftConfiguration(const AircraftConfiguration& config) {
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].roll_attitude
            : aircraft_config_->control_law_params.roll_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

void RollControlLaw::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    aircraft_config_ = std::move(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].roll_attitude
            : aircraft_config_->control_law_params.roll_attitude;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

AircraftConfiguration RollControlLaw::getAircraftConfiguration() const {
    return *aircraft_config_;
}

ControlCommands RollControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                        ControlLawFlightPhase phase, double dt) {
    return execute(state, mode, phase, dt, nullptr);
}

ControlCommands RollControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                        ControlLawFlightPhase phase, double dt,
                                        const ApproachReference* approach) {
    ControlCommands commands;

    if (dt > 0.1) {
        dt = 0.1;
    } else if (dt < 0.001) {
        dt = 0.001;
    }

    last_execution_time_ = std::chrono::steady_clock::now();

    double roll_command = 0.0;

    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::NAVIGATION:
        case AutopilotMode::LNAV:
        case AutopilotMode::LNAV_VNAV:
            roll_command = calculateHeadingHoldCommand(state, phase, dt);
            break;

        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::AUTOLAND:
            roll_command = calculateLocalizerCommand(state, phase, dt, approach);
            if (approach) commands.roll = commands.bank_angle_command = approach->bank_deg;
            break;

        default:
            roll_command = calculateBankAttitudeCommand(state, phase, dt);
            break;
    }

    roll_command = applyRateLimiting(roll_command, dt);

    commands.aileron = std::clamp(roll_command, limits_.min_command, limits_.max_command);
    previous_command_ = commands.aileron;
    previous_heading_ = state.attitude.yaw;

    return commands;
}

void RollControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_heading_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
    filtered_heading_error_ = 0.0;
    filtered_bank_angle_ = 0.0;
    fms_guidance_active_ = false;
    fms_roll_steering_command_ = 0.0;
    fms_track_angle_error_ = 0.0;
}

bool RollControlLaw::isValid(const AircraftState& state) const {
    if (state.airspeed < 60.0) {
        return false;
    }

    if (std::abs(state.attitude.roll) > 60.0) {
        return false;
    }

    return true;
}

void RollControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void RollControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void RollControlLaw::setTargetHeading(Degrees heading) {
    target_heading_ = heading;
}

void RollControlLaw::setTargetBankAngle(Degrees bank_angle) {
    target_bank_angle_ = bank_angle;
}

void RollControlLaw::setTargetTrack(Degrees track) {
    target_track_ = track;
}

void RollControlLaw::setLocalizerDeviation(Degrees deviation) {
    localizer_deviation_ = deviation;
}

void RollControlLaw::setFMSGuidance(Degrees roll_steering_command,
                                    Degrees track_angle_error) {
    if (!std::isfinite(roll_steering_command) ||
        !std::isfinite(track_angle_error)) {
        clearFMSGuidance();
        return;
    }

    fms_guidance_active_ = true;
    fms_roll_steering_command_ = std::clamp(roll_steering_command, -30.0, 30.0);
    fms_track_angle_error_ = std::clamp(track_angle_error, -180.0, 180.0);
}

void RollControlLaw::clearFMSGuidance() {
    fms_guidance_active_ = false;
    fms_roll_steering_command_ = 0.0;
    fms_track_angle_error_ = 0.0;
}

ControlGains RollControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t idx = static_cast<size_t>(phase);
    if (idx < phase_gains_.size()) {
        return phase_gains_[idx];
    }
    return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
}

ControlGains RollControlLaw::getHeadingHoldGainsForPhase(ControlLawFlightPhase phase) const {
    size_t idx = static_cast<size_t>(phase);
    if (idx >= phase_gains_.size()) {
        idx = static_cast<size_t>(ControlLawFlightPhase::CRUISE);
    }

    if (aircraft_config_->control_law_params.phase_gains_valid) {
        return makeControlGains(
            aircraft_config_->control_law_params.phase_gains[idx].heading_hold);
    }

    return makeControlGains(aircraft_config_->control_law_params.heading_hold);
}

double RollControlLaw::applyRateLimiting(double command, double dt) {
    double max_delta = limits_.max_rate * dt;
    double delta = command - previous_command_;
    delta = std::clamp(delta, -max_delta, max_delta);
    return previous_command_ + delta;
}

double RollControlLaw::calculateHeadingHoldCommand(const AircraftState& state,
                                                   ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getHeadingHoldGainsForPhase(phase);

    double heading_error = target_heading_ - state.attitude.yaw;

    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;

    constexpr double FILTER_ALPHA = 0.3;
    filtered_heading_error_ = FILTER_ALPHA * heading_error + (1.0 - FILTER_ALPHA) * filtered_heading_error_;

    const double heading_target_bank =
        std::clamp(filtered_heading_error_ * 1.5, -30.0, 30.0);
    double target_bank = heading_target_bank;
    if (fms_guidance_active_) {
        target_bank = std::clamp(
            heading_target_bank * 0.6 + fms_roll_steering_command_ * 0.4,
            -30.0,
            30.0);
    }

    double bank_error = target_bank - state.attitude.roll;

    double p_term = gains.proportional * bank_error * 0.02;

    error_integral_ += bank_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.02;

    double error_derivative = (bank_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.01;
    previous_error_ = bank_error;

    return p_term + i_term + d_term;
}

double RollControlLaw::calculateBankAttitudeCommand(const AircraftState& state,
                                                    ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);

    double bank_error = target_bank_angle_ - state.attitude.roll;

    double p_term = gains.proportional * bank_error * 0.02;

    error_integral_ += bank_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.02;

    double error_derivative = (bank_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.01;
    previous_error_ = bank_error;

    double ff_term = gains.feed_forward * target_bank_angle_ * 0.01;

    return p_term + i_term + d_term + ff_term;
}

double RollControlLaw::calculateLocalizerCommand(const AircraftState& state,
                                                 ControlLawFlightPhase phase, double dt,
                                                 const ApproachReference* approach) {
    ControlGains gains = getHeadingHoldGainsForPhase(phase);

    double target_bank = 0.0;
    if (approach) {
        target_bank = approach->bank_deg;
    } else if (fms_guidance_active_) {
        target_bank = std::clamp(
            fms_roll_steering_command_ * 0.5 + fms_track_angle_error_ * 0.5,
            -15.0,
            15.0);
    } else {
        target_bank = std::clamp(localizer_deviation_ * -10.0, -15.0, 15.0);
    }

    double bank_error = target_bank - state.attitude.roll;

    double p_term = gains.proportional * bank_error * 0.02;

    error_integral_ += bank_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.02;

    double error_derivative = (bank_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.01;
    previous_error_ = bank_error;

    return p_term + i_term + d_term;
}

} // namespace ap
