#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

YawControlLaw::YawControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(std::make_shared<const AircraftConfiguration>(config))
    , target_sideslip_(0.0)
    , turn_coordination_enabled_(true)
    , previous_error_(0.0)
    , error_integral_(0.0)
    , previous_command_(0.0)
    , previous_roll_rate_(0.0)
    , last_execution_time_(std::chrono::steady_clock::now())
    , filtered_sideslip_(0.0)
    , filtered_roll_rate_(0.0)
    , runway_heading_(0.0)
    , current_wind_yaw_compensation_(0.0)
    , wind_compensation_active_(false) {

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].yaw_damper
            : aircraft_config_->control_law_params.yaw_damper;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 0.4;
    limits_.max_integral = 10.0;
}

void YawControlLaw::setAircraftConfiguration(const AircraftConfiguration& config) {
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].yaw_damper
            : aircraft_config_->control_law_params.yaw_damper;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

void YawControlLaw::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    aircraft_config_ = std::move(config);

    for (size_t index = 0; index < phase_gains_.size(); ++index) {
        const PIDGains& configured_gains = aircraft_config_->control_law_params.phase_gains_valid
            ? aircraft_config_->control_law_params.phase_gains[index].yaw_damper
            : aircraft_config_->control_law_params.yaw_damper;
        phase_gains_[index] = makeControlGains(configured_gains);
    }

    reset();
}

AircraftConfiguration YawControlLaw::getAircraftConfiguration() const {
    return *aircraft_config_;
}

ControlCommands YawControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                       ControlLawFlightPhase phase, double dt) {
    ControlCommands commands;

    if (dt > 0.1) {
        dt = 0.1;
    } else if (dt < 0.001) {
        dt = 0.001;
    }

    last_execution_time_ = std::chrono::steady_clock::now();

    double yaw_command = 0.0;

    if (turn_coordination_enabled_) {
        yaw_command = calculateTurnCoordinationCommand(state, phase, dt);
    } else {
        yaw_command = calculateSideslipCommand(state, phase, dt);
    }

    if (wind_compensation_ && wind_compensation_active_) {
        yaw_command += current_wind_yaw_compensation_;
    }

    yaw_command = applyRateLimiting(yaw_command, dt);

    commands.rudder = std::clamp(yaw_command, limits_.min_command, limits_.max_command);
    previous_command_ = commands.rudder;
    previous_roll_rate_ = state.roll_rate;

    return commands;
}

void YawControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_roll_rate_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
    filtered_sideslip_ = 0.0;
    filtered_roll_rate_ = 0.0;
    current_wind_yaw_compensation_ = 0.0;
    wind_compensation_active_ = false;
}

bool YawControlLaw::isValid(const AircraftState& state) const {
    if (state.airspeed < 60.0) {
        return false;
    }

    if (std::abs(state.sideslip_angle) > 20.0) {
        return false;
    }

    return true;
}

void YawControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void YawControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void YawControlLaw::setTargetSideslip(Degrees sideslip) {
    target_sideslip_ = sideslip;
}

void YawControlLaw::setTurnCoordination(bool enabled) {
    turn_coordination_enabled_ = enabled;
}

void YawControlLaw::setWindCompensationSystem(std::shared_ptr<WindCompensationSystem> wind_compensation) {
    wind_compensation_ = wind_compensation;
}

void YawControlLaw::setRunwayHeading(Degrees heading) {
    runway_heading_ = heading;
}

bool YawControlLaw::isWindCompensationActive() const {
    return wind_compensation_active_;
}

double YawControlLaw::getWindCompensationYawCommand() const {
    return current_wind_yaw_compensation_;
}

ControlGains YawControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t idx = static_cast<size_t>(phase);
    if (idx < phase_gains_.size()) {
        return phase_gains_[idx];
    }
    return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
}

double YawControlLaw::applyRateLimiting(double command, double dt) {
    double max_delta = limits_.max_rate * dt;
    double delta = command - previous_command_;
    delta = std::clamp(delta, -max_delta, max_delta);
    return previous_command_ + delta;
}

double YawControlLaw::calculateTurnCoordinationCommand(const AircraftState& state,
                                                       ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);

    constexpr double FILTER_ALPHA = 0.3;
    filtered_roll_rate_ = FILTER_ALPHA * state.roll_rate + (1.0 - FILTER_ALPHA) * filtered_roll_rate_;

    double adverse_yaw_comp = -0.1 * filtered_roll_rate_;

    filtered_sideslip_ = FILTER_ALPHA * state.sideslip_angle + (1.0 - FILTER_ALPHA) * filtered_sideslip_;

    double sideslip_error = target_sideslip_ - filtered_sideslip_;

    double p_term = gains.proportional * sideslip_error * 0.05;

    error_integral_ += sideslip_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.05;

    double error_derivative = (sideslip_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.02;
    previous_error_ = sideslip_error;

    return p_term + i_term + d_term + adverse_yaw_comp;
}

double YawControlLaw::calculateSideslipCommand(const AircraftState& state,
                                               ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);

    constexpr double FILTER_ALPHA = 0.3;
    filtered_sideslip_ = FILTER_ALPHA * state.sideslip_angle + (1.0 - FILTER_ALPHA) * filtered_sideslip_;

    double sideslip_error = target_sideslip_ - filtered_sideslip_;

    double p_term = gains.proportional * sideslip_error * 0.05;

    error_integral_ += sideslip_error * dt;
    error_integral_ = std::clamp(error_integral_, -gains.max_integral, gains.max_integral);
    double i_term = gains.integral * error_integral_ * 0.05;

    double error_derivative = (sideslip_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative * 0.02;
    previous_error_ = sideslip_error;

    double ff_term = gains.feed_forward * target_sideslip_ * 0.02;

    return p_term + i_term + d_term + ff_term;
}

} // namespace ap
