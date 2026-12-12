#include "mode_specific_control_laws.h"
#include "logger.h"
#include <cmath>
#include <algorithm>
#include <sstream>

namespace ap {

// Helper function to normalize angle difference to [-180, 180]
static double normalizeAngle(double angle) {
    while (angle > 180.0) angle -= 360.0;
    while (angle < -180.0) angle += 360.0;
    return angle;
}

// Helper function to apply rate limiting
static double rateLimit(double value, double previous, double max_rate, double dt) {
    double rate = (value - previous) / dt;
    if (std::abs(rate) > max_rate) {
        return previous + (rate > 0 ? max_rate : -max_rate) * dt;
    }
    return value;
}

// Helper function for first-order filter
static double firstOrderFilter(double input, double previous, double time_constant, double dt) {
    double alpha = dt / (time_constant + dt);
    return alpha * input + (1.0 - alpha) * previous;
}

//=============================================================================
// AltitudeHoldMode Implementation
//=============================================================================

AltitudeHoldMode::AltitudeHoldMode(const ControlGains& gains)
    : gains_(gains),
      altitude_error_integral_(0.0),
      previous_altitude_error_(0.0),
      filtered_vertical_speed_(0.0) {
}

double AltitudeHoldMode::execute(const AircraftState& state,
                                const ModeControlParameters& params,
                                double dt) {
    // Calculate altitude error
    double altitude_error = params.target_altitude - state.altitude;

    // Limit altitude error to prevent aggressive corrections
    altitude_error = std::clamp(altitude_error, -200.0, 200.0);

    // Calculate vertical speed from altitude error (outer loop)
    double target_vs = gains_.proportional * altitude_error;
    target_vs = std::clamp(target_vs, -MAX_VERTICAL_SPEED, MAX_VERTICAL_SPEED);

    // Filter actual vertical speed for noise reduction
    double current_vs = (state.altitude - previous_altitude_error_) / dt * 60.0; // ft/min
    filtered_vertical_speed_ = firstOrderFilter(current_vs, filtered_vertical_speed_, 0.5, dt);

    // Vertical speed error (inner loop)
    double vs_error = target_vs - filtered_vertical_speed_;

    // Update integral term with anti-windup
    altitude_error_integral_ += altitude_error * dt;
    altitude_error_integral_ = std::clamp(altitude_error_integral_,
                                         -gains_.max_integral, gains_.max_integral);

    // Calculate pitch command
    double pitch_command = gains_.proportional * vs_error / 100.0 +
                          gains_.integral * altitude_error_integral_ / 1000.0 +
                          gains_.derivative * (vs_error - previous_altitude_error_) / dt / 100.0;

    // Apply pitch limits
    pitch_command = std::clamp(pitch_command, -PITCH_LIMIT, PITCH_LIMIT);

    // Convert pitch to elevator deflection (simplified model)
    // Assumes 1 degree pitch requires 0.1 elevator deflection
    double elevator_command = pitch_command * 0.1;
    elevator_command = std::clamp(elevator_command, -1.0, 1.0);

    // Update state for next iteration
    previous_altitude_error_ = vs_error;

    return elevator_command;
}

bool AltitudeHoldMode::isValid(const AircraftState& state,
                              const ModeControlParameters& params) const {
    // Check for valid altitude and airspeed
    return state.altitude > 0.0 &&
           state.airspeed > 60.0 &&  // Minimum airspeed for control
           std::abs(state.bank_angle) < 60.0;  // Not in extreme bank
}

void AltitudeHoldMode::reset() {
    altitude_error_integral_ = 0.0;
    previous_altitude_error_ = 0.0;
    filtered_vertical_speed_ = 0.0;
}

std::string AltitudeHoldMode::getStatus() const {
    std::stringstream ss;
    ss << "ALT HOLD: VS=" << static_cast<int>(filtered_vertical_speed_) << "fpm";
    return ss.str();
}

//=============================================================================
// VerticalSpeedMode Implementation
//=============================================================================

VerticalSpeedMode::VerticalSpeedMode(const ControlGains& gains)
    : gains_(gains),
      vs_error_integral_(0.0),
      previous_vs_error_(0.0),
      filtered_vertical_speed_(0.0) {
}

double VerticalSpeedMode::execute(const AircraftState& state,
                                 const ModeControlParameters& params,
                                 double dt) {
    // Calculate current vertical speed (simplified - would use baro rate in real system)
    double current_vs = state.vertical_speed * 60.0; // Convert to ft/min
    filtered_vertical_speed_ = firstOrderFilter(current_vs, filtered_vertical_speed_, 0.3, dt);

    // Calculate vertical speed error
    double vs_error = params.target_vertical_speed - filtered_vertical_speed_;

    // Update integral term with anti-windup
    vs_error_integral_ += vs_error * dt;
    vs_error_integral_ = std::clamp(vs_error_integral_,
                                    -gains_.max_integral * 100.0,
                                    gains_.max_integral * 100.0);

    // Calculate pitch rate command
    double pitch_rate_cmd = gains_.proportional * vs_error / 500.0 +
                           gains_.integral * vs_error_integral_ / 10000.0 +
                           gains_.derivative * (vs_error - previous_vs_error_) / dt / 500.0;

    // Apply pitch rate limits
    pitch_rate_cmd = std::clamp(pitch_rate_cmd, -MAX_PITCH_RATE, MAX_PITCH_RATE);

    // Convert pitch rate to elevator deflection
    // Assumes 1 deg/s pitch rate requires 0.2 elevator deflection
    double elevator_command = pitch_rate_cmd * 0.2;
    elevator_command = std::clamp(elevator_command, -1.0, 1.0);

    // Update state for next iteration
    previous_vs_error_ = vs_error;

    return elevator_command;
}

bool VerticalSpeedMode::isValid(const AircraftState& state,
                               const ModeControlParameters& params) const {
    // Check for valid conditions
    return state.airspeed > 60.0 &&
           std::abs(params.target_vertical_speed) < 6000.0 &&  // Reasonable VS limit
           std::abs(state.bank_angle) < 45.0;
}

void VerticalSpeedMode::reset() {
    vs_error_integral_ = 0.0;
    previous_vs_error_ = 0.0;
    filtered_vertical_speed_ = 0.0;
}

std::string VerticalSpeedMode::getStatus() const {
    std::stringstream ss;
    ss << "V/S: " << static_cast<int>(filtered_vertical_speed_) << "fpm";
    return ss.str();
}

//=============================================================================
// FlightPathAngleMode Implementation
//=============================================================================

FlightPathAngleMode::FlightPathAngleMode(const ControlGains& gains)
    : gains_(gains),
      fpa_error_integral_(0.0),
      previous_fpa_error_(0.0),
      current_fpa_(0.0) {
}

double FlightPathAngleMode::execute(const AircraftState& state,
                                   const ModeControlParameters& params,
                                   double dt) {
    // Calculate current flight path angle
    // FPA = arctan(vertical_speed / ground_speed)
    double ground_speed = state.ground_speed > 10.0 ? state.ground_speed : 10.0; // Prevent div by zero
    current_fpa_ = std::atan2(state.vertical_speed, ground_speed * 1.68781) * 57.2958; // Convert to degrees

    // Calculate FPA error
    double fpa_error = params.flight_path_angle - current_fpa_;

    // Update integral term
    fpa_error_integral_ += fpa_error * dt;
    fpa_error_integral_ = std::clamp(fpa_error_integral_,
                                     -gains_.max_integral * 10.0,
                                     gains_.max_integral * 10.0);

    // Calculate pitch command
    // Direct relationship between FPA and pitch angle, with speed compensation
    double speed_factor = state.airspeed / 150.0;  // Normalized around 150 kts
    speed_factor = std::clamp(speed_factor, 0.5, 2.0);

    double pitch_command = current_fpa_ +
                          gains_.proportional * fpa_error +
                          gains_.integral * fpa_error_integral_ / 10.0 +
                          gains_.derivative * (fpa_error - previous_fpa_error_) / dt;

    pitch_command *= speed_factor;

    // Convert pitch to elevator deflection
    double elevator_command = pitch_command * 0.08;
    elevator_command = std::clamp(elevator_command, -1.0, 1.0);

    // Update state
    previous_fpa_error_ = fpa_error;

    return elevator_command;
}

bool FlightPathAngleMode::isValid(const AircraftState& state,
                                 const ModeControlParameters& params) const {
    return state.airspeed > 80.0 &&
           params.flight_path_angle >= MIN_FPA &&
           params.flight_path_angle <= MAX_FPA &&
           std::abs(state.bank_angle) < 30.0;
}

void FlightPathAngleMode::reset() {
    fpa_error_integral_ = 0.0;
    previous_fpa_error_ = 0.0;
    current_fpa_ = 0.0;
}

std::string FlightPathAngleMode::getStatus() const {
    std::stringstream ss;
    ss << "FPA: " << std::fixed << std::setprecision(1) << current_fpa_ << "°";
    return ss.str();
}

//=============================================================================
// FlightLevelChangeMode Implementation
//=============================================================================

FlightLevelChangeMode::FlightLevelChangeMode(const ControlGains& gains)
    : gains_(gains),
      speed_error_integral_(0.0),
      previous_speed_error_(0.0),
      filtered_airspeed_(0.0),
      climbing_(true) {
}

double FlightLevelChangeMode::execute(const AircraftState& state,
                                     const ModeControlParameters& params,
                                     double dt) {
    // Filter airspeed
    filtered_airspeed_ = firstOrderFilter(state.airspeed, filtered_airspeed_, 0.5, dt);

    // Determine climb or descent based on altitude difference
    double altitude_diff = params.target_altitude - state.altitude;
    climbing_ = altitude_diff > 0;

    // Calculate speed error (reversed for climb vs descent)
    double speed_error;
    if (climbing_) {
        speed_error = filtered_airspeed_ - params.target_ias;  // Pitch up if too fast
    } else {
        speed_error = params.target_ias - filtered_airspeed_;  // Pitch down if too slow
    }

    // Update integral term
    speed_error_integral_ += speed_error * dt;
    speed_error_integral_ = std::clamp(speed_error_integral_,
                                      -gains_.max_integral * 50.0,
                                      gains_.max_integral * 50.0);

    // Calculate pitch command based on speed error
    double pitch_command = gains_.proportional * speed_error / 10.0 +
                          gains_.integral * speed_error_integral_ / 500.0 +
                          gains_.derivative * (speed_error - previous_speed_error_) / dt / 10.0;

    // Apply altitude capture logic
    if (std::abs(altitude_diff) < 1000.0) {
        // Start reducing pitch as we approach target altitude
        double capture_factor = std::abs(altitude_diff) / 1000.0;
        pitch_command *= capture_factor;
    }

    // Apply pitch limits based on climb/descent
    if (climbing_) {
        pitch_command = std::clamp(pitch_command, 0.0, 15.0);
    } else {
        pitch_command = std::clamp(pitch_command, -10.0, 0.0);
    }

    // Convert to elevator command
    double elevator_command = pitch_command * 0.1;
    elevator_command = std::clamp(elevator_command, -1.0, 1.0);

    // Update state
    previous_speed_error_ = speed_error;

    return elevator_command;
}

bool FlightLevelChangeMode::isValid(const AircraftState& state,
                                   const ModeControlParameters& params) const {
    return state.airspeed > 60.0 &&
           params.target_ias > 60.0 &&
           params.target_ias < 350.0 &&
           std::abs(state.bank_angle) < 25.0;
}

void FlightLevelChangeMode::reset() {
    speed_error_integral_ = 0.0;
    previous_speed_error_ = 0.0;
    filtered_airspeed_ = 0.0;
}

std::string FlightLevelChangeMode::getStatus() const {
    std::stringstream ss;
    ss << "FLCH " << (climbing_ ? "CLB" : "DES")
       << ": " << static_cast<int>(filtered_airspeed_) << "kt";
    return ss.str();
}

//=============================================================================
// VnavPathMode Implementation
//=============================================================================

VnavPathMode::VnavPathMode(const ControlGains& gains)
    : gains_(gains),
      path_error_integral_(0.0),
      previous_path_error_(0.0),
      filtered_path_deviation_(0.0) {
}

double VnavPathMode::execute(const AircraftState& state,
                            const ModeControlParameters& params,
                            double dt) {
    // Filter path deviation
    filtered_path_deviation_ = firstOrderFilter(params.vertical_deviation,
                                               filtered_path_deviation_, 1.0, dt);

    // Calculate path error (positive = above path)
    double path_error = filtered_path_deviation_;

    // Limit path error to prevent aggressive corrections
    path_error = std::clamp(path_error, -MAX_PATH_DEVIATION, MAX_PATH_DEVIATION);

    // Update integral term
    path_error_integral_ += path_error * dt;
    path_error_integral_ = std::clamp(path_error_integral_,
                                     -gains_.max_integral * 100.0,
                                     gains_.max_integral * 100.0);

    // Calculate required flight path angle change
    double fpa_correction = PATH_CAPTURE_GAIN * path_error +
                           gains_.integral * path_error_integral_ / 1000.0 +
                           gains_.derivative * (path_error - previous_path_error_) / dt;

    // Add base flight path angle from VNAV
    double target_fpa = params.flight_path_angle + fpa_correction;
    target_fpa = std::clamp(target_fpa, -6.0, 3.0);  // Reasonable FPA limits

    // Convert FPA to pitch command (simplified)
    double pitch_command = target_fpa + state.angle_of_attack;  // Approximate

    // Convert to elevator command
    double elevator_command = pitch_command * 0.08;
    elevator_command = std::clamp(elevator_command, -1.0, 1.0);

    // Update state
    previous_path_error_ = path_error;

    return elevator_command;
}

bool VnavPathMode::isValid(const AircraftState& state,
                          const ModeControlParameters& params) const {
    return state.airspeed > 100.0 &&  // Higher minimum speed for VNAV
           state.altitude > 1000.0 &&  // Not for low altitude
           std::abs(state.bank_angle) < 30.0;
}

void VnavPathMode::reset() {
    path_error_integral_ = 0.0;
    previous_path_error_ = 0.0;
    filtered_path_deviation_ = 0.0;
}

std::string VnavPathMode::getStatus() const {
    std::stringstream ss;
    ss << "VNAV PTH: " << std::showpos << static_cast<int>(filtered_path_deviation_) << "ft";
    return ss.str();
}

//=============================================================================
// HeadingSelectMode Implementation
//=============================================================================

HeadingSelectMode::HeadingSelectMode(const ControlGains& gains)
    : gains_(gains),
      heading_error_integral_(0.0),
      previous_heading_error_(0.0),
      filtered_bank_angle_(0.0) {
}

double HeadingSelectMode::execute(const AircraftState& state,
                                 const ModeControlParameters& params,
                                 double dt) {
    // Calculate heading error
    double heading_error = normalizeAngle(params.target_heading - state.heading);

    // Update integral term
    heading_error_integral_ += heading_error * dt;
    heading_error_integral_ = std::clamp(heading_error_integral_,
                                        -gains_.max_integral * 45.0,
                                        gains_.max_integral * 45.0);

    // Calculate target bank angle
    double target_bank = gains_.proportional * heading_error +
                        gains_.integral * heading_error_integral_ / 10.0 +
                        gains_.derivative * (heading_error - previous_heading_error_) / dt;

    // Limit bank angle
    target_bank = std::clamp(target_bank, -MAX_BANK_ANGLE, MAX_BANK_ANGLE);

    // Apply rate limiting
    target_bank = rateLimit(target_bank, filtered_bank_angle_, BANK_RATE_LIMIT, dt);

    // Filter bank angle
    filtered_bank_angle_ = firstOrderFilter(target_bank, filtered_bank_angle_, 0.3, dt);

    // Calculate bank angle error
    double bank_error = filtered_bank_angle_ - state.bank_angle;

    // Convert bank error to aileron command
    // Assumes 1 degree bank error requires 0.03 aileron deflection
    double aileron_command = bank_error * 0.03;
    aileron_command = std::clamp(aileron_command, -1.0, 1.0);

    // Update state
    previous_heading_error_ = heading_error;

    return aileron_command;
}

bool HeadingSelectMode::isValid(const AircraftState& state,
                               const ModeControlParameters& params) const {
    return state.airspeed > 60.0 &&
           std::abs(state.attitude.pitch) < 30.0;
}

void HeadingSelectMode::reset() {
    heading_error_integral_ = 0.0;
    previous_heading_error_ = 0.0;
    filtered_bank_angle_ = 0.0;
}

std::string HeadingSelectMode::getStatus() const {
    std::stringstream ss;
    ss << "HDG SEL: " << static_cast<int>(filtered_bank_angle_) << "° bank";
    return ss.str();
}

//=============================================================================
// LnavMode Implementation
//=============================================================================

LnavMode::LnavMode(const ControlGains& gains)
    : gains_(gains),
      track_error_integral_(0.0),
      previous_track_error_(0.0),
      filtered_cross_track_error_(0.0),
      intercept_angle_(0.0) {
}

double LnavMode::execute(const AircraftState& state,
                        const ModeControlParameters& params,
                        double dt) {
    // Filter cross track error
    filtered_cross_track_error_ = firstOrderFilter(params.cross_track_error,
                                                   filtered_cross_track_error_, 2.0, dt);

    // Calculate intercept angle based on distance from track
    if (std::abs(filtered_cross_track_error_) > TRACK_CAPTURE_DISTANCE) {
        // Large cross track error - use maximum intercept angle
        intercept_angle_ = (filtered_cross_track_error_ > 0) ?
                          MAX_INTERCEPT_ANGLE : -MAX_INTERCEPT_ANGLE;
    } else {
        // Proportional intercept angle
        intercept_angle_ = (filtered_cross_track_error_ / TRACK_CAPTURE_DISTANCE) *
                          MAX_INTERCEPT_ANGLE;
    }

    // Calculate target track with intercept
    double target_track = params.target_track - intercept_angle_;
    target_track = normalizeAngle(target_track);

    // Calculate track error
    double track_error = normalizeAngle(target_track - state.track);

    // Update integral term
    track_error_integral_ += track_error * dt;
    track_error_integral_ = std::clamp(track_error_integral_,
                                      -gains_.max_integral * 30.0,
                                      gains_.max_integral * 30.0);

    // Calculate target bank angle
    double target_bank = gains_.proportional * track_error * 0.8 +
                        gains_.integral * track_error_integral_ / 15.0 +
                        gains_.derivative * (track_error - previous_track_error_) / dt * 0.5;

    // Apply bank limits based on altitude
    double bank_limit = (state.altitude < 10000.0) ? 25.0 : 30.0;
    target_bank = std::clamp(target_bank, -bank_limit, bank_limit);

    // Calculate bank angle error
    double bank_error = target_bank - state.bank_angle;

    // Convert to aileron command
    double aileron_command = bank_error * 0.035;
    aileron_command = std::clamp(aileron_command, -1.0, 1.0);

    // Update state
    previous_track_error_ = track_error;

    return aileron_command;
}

bool LnavMode::isValid(const AircraftState& state,
                      const ModeControlParameters& params) const {
    return state.airspeed > 100.0 &&  // Higher speed required for LNAV
           state.altitude > 500.0;     // Not for very low altitude
}

void LnavMode::reset() {
    track_error_integral_ = 0.0;
    previous_track_error_ = 0.0;
    filtered_cross_track_error_ = 0.0;
    intercept_angle_ = 0.0;
}

std::string LnavMode::getStatus() const {
    std::stringstream ss;
    ss << "LNAV: XTK " << std::fixed << std::setprecision(2)
       << filtered_cross_track_error_ << "nm";
    return ss.str();
}

//=============================================================================
// AdvancedControlLawManager Implementation
//=============================================================================

AdvancedControlLawManager::AdvancedControlLawManager(const AircraftConfiguration& config)
    : ControlLawManager(config),
      previous_vertical_mode_(VerticalMode::NONE),
      previous_lateral_mode_(LateralMode::NONE),
      previous_speed_mode_(SpeedMode::NONE),
      mode_transition_time_(std::chrono::steady_clock::now()),
      in_transition_(false),
      transition_blend_factor_(0.0),
      last_vertical_command_(0.0),
      last_lateral_command_(0.0),
      last_speed_command_(0.0) {

    initializeModeControlLaws();
}

void AdvancedControlLawManager::initializeModeControlLaws() {
    // Initialize vertical modes with appropriate gains
    ControlGains alt_hold_gains = {1.5, 0.01, 0.8, 0.0, 50.0};
    vertical_modes_[VerticalMode::ALT_HOLD] =
        std::make_unique<AltitudeHoldMode>(alt_hold_gains);

    ControlGains vs_gains = {0.8, 0.005, 0.4, 0.0, 30.0};
    vertical_modes_[VerticalMode::VS] =
        std::make_unique<VerticalSpeedMode>(vs_gains);

    ControlGains fpa_gains = {1.2, 0.008, 0.6, 0.0, 40.0};
    vertical_modes_[VerticalMode::FPA] =
        std::make_unique<FlightPathAngleMode>(fpa_gains);

    ControlGains flch_gains = {0.5, 0.002, 0.3, 0.0, 20.0};
    vertical_modes_[VerticalMode::FLCH] =
        std::make_unique<FlightLevelChangeMode>(flch_gains);

    ControlGains vnav_gains = {1.0, 0.015, 0.5, 0.0, 35.0};
    vertical_modes_[VerticalMode::VNAV_PATH] =
        std::make_unique<VnavPathMode>(vnav_gains);

    // Initialize lateral modes
    ControlGains hdg_gains = {0.7, 0.003, 0.4, 0.0, 30.0};
    lateral_modes_[LateralMode::HDG_SEL] =
        std::make_unique<HeadingSelectMode>(hdg_gains);
    lateral_modes_[LateralMode::HDG_HOLD] =
        std::make_unique<HeadingSelectMode>(hdg_gains);

    ControlGains lnav_gains = {1.0, 0.01, 0.6, 0.0, 25.0};
    lateral_modes_[LateralMode::LNAV] =
        std::make_unique<LnavMode>(lnav_gains);
}

ControlCommands AdvancedControlLawManager::executeAll(const AircraftState& state,
                                                     AutopilotMode mode,
                                                     ControlLawFlightPhase phase,
                                                     double dt) {
    // Update control modes based on autopilot mode
    updateControlModes(mode, state);

    // Execute base control laws
    ControlCommands commands = ControlLawManager::executeAll(state, mode, phase, dt);
    if (mode == AutopilotMode::GO_AROUND) {
        // The base manager already ran the aircraft pitch and wings level laws.
        return commands;
    }

    // Override with mode-specific control if active
    if (mode_params_.vertical_mode != VerticalMode::NONE) {
        commands.elevator = executeVerticalMode(state, dt);
    }

    if (mode_params_.lateral_mode != LateralMode::NONE) {
        commands.aileron = executeLateralMode(state, dt);
    }

    if (mode_params_.speed_mode != SpeedMode::NONE) {
        commands.throttle = executeSpeedMode(state, dt);
    }

    // Set command validity
    commands.valid = true;

    // Log mode status
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, getModeStatus());

    return commands;
}

void AdvancedControlLawManager::updateControlModes(AutopilotMode mode,
                                                  const AircraftState& state) {
    if (mode != AutopilotMode::GO_AROUND && mode_params_.vertical_mode == VerticalMode::GA_PITCH) {
        mode_params_.vertical_mode = VerticalMode::NONE;
        mode_params_.lateral_mode = LateralMode::NONE;
        mode_params_.speed_mode = SpeedMode::NONE;
    }
    // Map high-level autopilot mode to specific control modes
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            mode_params_.vertical_mode = VerticalMode::ALT_HOLD;
            mode_params_.lateral_mode = LateralMode::HDG_HOLD;
            break;

        case AutopilotMode::HEADING_HOLD:
            mode_params_.lateral_mode = LateralMode::HDG_HOLD;
            break;

        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            if (mode_params_.vertical_mode == VerticalMode::NONE) {
                mode_params_.vertical_mode = VerticalMode::VS;
                mode_params_.target_vertical_speed = (mode == AutopilotMode::CLIMB) ?
                                                    1000.0 : -1000.0;
            }
            break;

        case AutopilotMode::LNAV:
            mode_params_.lateral_mode = LateralMode::LNAV;
            break;

        case AutopilotMode::VNAV:
            mode_params_.vertical_mode = VerticalMode::VNAV_PATH;
            break;

        case AutopilotMode::LNAV_VNAV:
            mode_params_.lateral_mode = LateralMode::LNAV;
            mode_params_.vertical_mode = VerticalMode::VNAV_PATH;
            break;

        case AutopilotMode::APPROACH:
            mode_params_.lateral_mode = LateralMode::LOC;
            mode_params_.vertical_mode = VerticalMode::GS_TRACK;
            break;

        case AutopilotMode::GO_AROUND:
            mode_params_.vertical_mode = VerticalMode::GA_PITCH;
            mode_params_.lateral_mode = LateralMode::GA_ROLL;
            mode_params_.speed_mode = SpeedMode::GA_THRUST;
            break;

        default:
            // Keep current modes
            break;
    }

    // Detect mode transitions
    if (mode_params_.vertical_mode != previous_vertical_mode_ ||
        mode_params_.lateral_mode != previous_lateral_mode_) {
        in_transition_ = true;
        mode_transition_time_ = std::chrono::steady_clock::now();
        transition_blend_factor_ = 0.0;
    }
}

double AdvancedControlLawManager::executeVerticalMode(const AircraftState& state,
                                                     double dt) {
    auto it = vertical_modes_.find(mode_params_.vertical_mode);
    if (it == vertical_modes_.end() || !it->second) {
        return 0.0;
    }

    auto& mode_law = it->second;

    // Check validity
    if (!mode_law->isValid(state, mode_params_)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Vertical mode invalid - reverting to basic control");
        return 0.0;
    }

    // Execute mode
    double command = mode_law->execute(state, mode_params_, dt);

    // Handle mode transitions with blending
    if (in_transition_ && previous_vertical_mode_ != mode_params_.vertical_mode) {
        transition_blend_factor_ += dt / 2.0;  // 2 second transition
        if (transition_blend_factor_ >= 1.0) {
            transition_blend_factor_ = 1.0;
            in_transition_ = false;
            previous_vertical_mode_ = mode_params_.vertical_mode;
        }

        // Blend with previous command
        command = last_vertical_command_ * (1.0 - transition_blend_factor_) +
                 command * transition_blend_factor_;
    }

    last_vertical_command_ = command;
    return command;
}

double AdvancedControlLawManager::executeLateralMode(const AircraftState& state,
                                                    double dt) {
    auto it = lateral_modes_.find(mode_params_.lateral_mode);
    if (it == lateral_modes_.end() || !it->second) {
        return 0.0;
    }

    auto& mode_law = it->second;

    // Check validity
    if (!mode_law->isValid(state, mode_params_)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Lateral mode invalid - reverting to basic control");
        return 0.0;
    }

    // Execute mode
    double command = mode_law->execute(state, mode_params_, dt);

    // Handle transitions
    if (in_transition_ && previous_lateral_mode_ != mode_params_.lateral_mode) {
        command = last_lateral_command_ * (1.0 - transition_blend_factor_) +
                 command * transition_blend_factor_;
    }

    last_lateral_command_ = command;
    return command;
}

double AdvancedControlLawManager::executeSpeedMode(const AircraftState& state,
                                                  double dt) {
    // Speed modes would interface with autothrottle system
    // For now, return neutral throttle
    return 0.0;
}

void AdvancedControlLawManager::setModeParameters(const ModeControlParameters& params) {
    mode_params_ = params;
}

ModeControlParameters AdvancedControlLawManager::getModeParameters() const {
    return mode_params_;
}

std::string AdvancedControlLawManager::getModeStatus() const {
    std::stringstream ss;

    // Vertical mode status
    if (mode_params_.vertical_mode != VerticalMode::NONE) {
        auto it = vertical_modes_.find(mode_params_.vertical_mode);
        if (it != vertical_modes_.end() && it->second) {
            ss << it->second->getStatus() << " | ";
        }
    }

    // Lateral mode status
    if (mode_params_.lateral_mode != LateralMode::NONE) {
        auto it = lateral_modes_.find(mode_params_.lateral_mode);
        if (it != lateral_modes_.end() && it->second) {
            ss << it->second->getStatus() << " | ";
        }
    }

    // Speed mode status
    switch (mode_params_.speed_mode) {
        case SpeedMode::IAS:
            ss << "IAS " << static_cast<int>(mode_params_.target_ias) << "kt";
            break;
        case SpeedMode::MACH:
            ss << "MACH " << std::fixed << std::setprecision(3) << mode_params_.target_mach;
            break;
        default:
            break;
    }

    return ss.str();
}

ControlGains AdvancedControlLawManager::getPhaseGains(ControlLawFlightPhase phase, bool vertical) const {
    // Return phase-specific gains
    ControlGains gains;

    switch (phase) {
        case ControlLawFlightPhase::TAKEOFF:
            gains = vertical ? ControlGains{1.8, 0.02, 1.0, 0.1, 40.0} :
                              ControlGains{0.9, 0.01, 0.5, 0.0, 25.0};
            break;

        case ControlLawFlightPhase::CLIMB:
            gains = vertical ? ControlGains{1.5, 0.015, 0.8, 0.0, 50.0} :
                              ControlGains{0.8, 0.008, 0.4, 0.0, 30.0};
            break;

        case ControlLawFlightPhase::CRUISE:
            gains = vertical ? ControlGains{1.2, 0.01, 0.6, 0.0, 60.0} :
                              ControlGains{0.7, 0.005, 0.3, 0.0, 35.0};
            break;

        case ControlLawFlightPhase::DESCENT:
            gains = vertical ? ControlGains{1.3, 0.012, 0.7, 0.0, 55.0} :
                              ControlGains{0.7, 0.006, 0.35, 0.0, 30.0};
            break;

        case ControlLawFlightPhase::APPROACH:
            gains = vertical ? ControlGains{1.6, 0.018, 0.9, 0.05, 45.0} :
                              ControlGains{1.0, 0.012, 0.6, 0.0, 20.0};
            break;

        case ControlLawFlightPhase::LANDING:
            gains = vertical ? ControlGains{2.0, 0.025, 1.2, 0.1, 30.0} :
                              ControlGains{1.2, 0.015, 0.7, 0.0, 15.0};
            break;

        case ControlLawFlightPhase::GO_AROUND:
            gains = vertical ? ControlGains{2.2, 0.03, 1.5, 0.2, 35.0} :
                              ControlGains{1.0, 0.01, 0.6, 0.0, 25.0};
            break;
    }

    return gains;
}

} // namespace ap
