#include "autoland_system.h"
#include "automatic_go_around_trigger.h"
#include "coupled_go_around_system.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <iostream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ap {
namespace {

std::optional<double> approachSinkRate(const AircraftState& state, Degrees angle,
                                       double maximum_sink_rate_fpm) {
    if (!std::isfinite(angle) || angle <= 0.0 || angle >= 90.0 ||
        !std::isfinite(state.ground_speed) || state.ground_speed < 0.0 ||
        (state.ground_speed == 0.0 && !state.on_ground) ||
        !std::isfinite(maximum_sink_rate_fpm) || maximum_sink_rate_fpm <= 0.0) {
        return std::nullopt;
    }
    // The descent path is measured over the ground. Sink is positive down.
    constexpr double feet_per_minute_per_knot = 1852.0 / (0.3048 * 60.0);
    const double sink_fpm = state.ground_speed * feet_per_minute_per_knot *
                            std::tan(angle * M_PI / 180.0);
    if (!std::isfinite(sink_fpm) || sink_fpm > maximum_sink_rate_fpm) {
        return std::nullopt;
    }
    return sink_fpm;
}

}

// AutolandGuidanceSystem Implementation

AutolandGuidanceSystem::AutolandGuidanceSystem(const AutolandConfiguration& config)
    : config_(config)
    , current_phase_(AutolandPhase::DISABLED)
    , current_mode_(AutolandMode::NONE)
    , autoland_active_(false)
    , initialized_(false)
    , last_update_time_(std::chrono::steady_clock::now())
    , phase_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize guidance commands
    guidance_commands_.lateral_command = 0.0;
    guidance_commands_.vertical_command = 0.0;
    guidance_commands_.throttle_command = 0.0;
    guidance_commands_.rudder_command = 0.0;
    guidance_commands_.guidance_valid = false;
    guidance_commands_.current_phase = AutolandPhase::DISABLED;
    guidance_commands_.approach_speed = 0.0;
    guidance_commands_.sink_rate = 0.0;
    guidance_commands_.timestamp = std::chrono::steady_clock::now();
    
    // Initialize performance metrics
    performance_metrics_.lateral_tracking_error = 0.0;
    performance_metrics_.vertical_tracking_error = 0.0;
    performance_metrics_.touchdown_rate = 0.0;
    performance_metrics_.touchdown_deviation = 0.0;
    performance_metrics_.approach_speed_deviation = 0.0;
    performance_metrics_.flare_initiation_height = 0.0;
    performance_metrics_.flare_rate = 0.0;
    performance_metrics_.performance_acceptable = false;
    performance_metrics_.landing_time = std::chrono::steady_clock::now();
    performance_metrics_.performance_category = "UNINITIALIZED";
}

AutolandGuidanceSystem::~AutolandGuidanceSystem() {
    disengageAutoland();
}

StatusCode AutolandGuidanceSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    // Initialize guidance system components
    try {
        // Reset all state variables
        current_phase_ = AutolandPhase::DISABLED;
        current_mode_ = AutolandMode::NONE;
        autoland_active_ = false;
        
        // Initialize timing
        last_update_time_ = std::chrono::steady_clock::now();
        phase_start_time_ = std::chrono::steady_clock::now();
        
        // Initialize guidance commands with safe defaults
        guidance_commands_.lateral_command = 0.0;
        guidance_commands_.vertical_command = 0.0;
        guidance_commands_.throttle_command = 0.0;
        guidance_commands_.rudder_command = 0.0;
        guidance_commands_.guidance_valid = false;
        guidance_commands_.current_phase = AutolandPhase::DISABLED;
        guidance_commands_.approach_speed = 0.0;
        guidance_commands_.sink_rate = 0.0;
        guidance_commands_.timestamp = std::chrono::steady_clock::now();
        
        initialized_ = true;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandGuidanceSystem::initialize() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandGuidanceSystem::updateGuidance(const AircraftState& aircraft_state,
                                                 const ILSSignalData& ils_data,
                                                 const GPSApproachData& gps_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    try {
        // Update timing
        auto now = std::chrono::steady_clock::now();
        auto update_interval = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_time_);
        last_update_time_ = now;
        
        // Check if autoland is active
        if (!autoland_active_) {
            guidance_commands_.guidance_valid = false;
            return StatusCode::SUCCESS;
        }
        
        // Update autoland phase based on current conditions
        StatusCode phase_result = updateAutolandPhase(aircraft_state);
        if (phase_result != StatusCode::SUCCESS) {
            return phase_result;
        }
        
        // Process guidance based on current mode
        StatusCode guidance_result = StatusCode::SUCCESS;
        
        switch (current_mode_) {
            case AutolandMode::ILS_APPROACH:
                guidance_result = processILSGuidance(ils_data, aircraft_state);
                break;
                
            case AutolandMode::GPS_APPROACH:
                guidance_result = processGPSGuidance(gps_data, aircraft_state);
                break;
                
            case AutolandMode::RNAV_APPROACH:
                guidance_result = processGPSGuidance(gps_data, aircraft_state);
                break;
                
            case AutolandMode::COUPLED_APPROACH:
                // Use both ILS and GPS for coupled approach
                guidance_result = processILSGuidance(ils_data, aircraft_state);
                if (guidance_result == StatusCode::SUCCESS) {
                    guidance_result = processGPSGuidance(gps_data, aircraft_state);
                }
                break;
                
            case AutolandMode::AUTOLAND:
                // Full autoland mode - use best available guidance
                if (validateSignalQuality(ils_data, gps_data)) {
                    guidance_result = processILSGuidance(ils_data, aircraft_state);
                } else {
                    guidance_result = processGPSGuidance(gps_data, aircraft_state);
                }
                break;
                
            default:
                guidance_commands_.guidance_valid = false;
                return StatusCode::INVALID_MODE;
        }
        
        // Update guidance commands timestamp
        guidance_commands_.timestamp = now;
        guidance_commands_.current_phase = current_phase_;
        
        // Update performance metrics
        updatePerformanceMetrics(aircraft_state);
        
        return guidance_result;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandGuidanceSystem::updateGuidance() failed: " << e.what() << std::endl;
        guidance_commands_.guidance_valid = false;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandGuidanceSystem::processILSGuidance(const ILSSignalData& ils_data,
                                                     const AircraftState& aircraft_state) {
    
    // Validate ILS signal quality
    if (!ils_data.localizer_valid || !ils_data.glideslope_valid) {
        guidance_commands_.guidance_valid = false;
        return StatusCode::INVALID_DATA;
    }
    
    // Check signal strength thresholds
    if (ils_data.localizer_signal_strength < 0.1 || ils_data.glideslope_signal_strength < 0.1) {
        guidance_commands_.guidance_valid = false;
        return StatusCode::SIGNAL_WEAK;
    }
    
    const auto sink_rate = approachSinkRate(aircraft_state, active_runway_.glideslope_angle,
                                            config_.maximum_sink_rate_fpm);
    if (!sink_rate) {
        guidance_commands_.guidance_valid = false;
        return StatusCode::INVALID_DATA;
    }

    // Generate lateral guidance from localizer
    double lateral_deviation = ils_data.localizer_deviation; // Degrees
    guidance_commands_.lateral_command = generateLateralGuidance(lateral_deviation, aircraft_state);
    
    // Generate vertical guidance from glideslope
    double vertical_deviation = ils_data.glideslope_deviation; // Degrees
    guidance_commands_.vertical_command = generateVerticalGuidance(vertical_deviation, aircraft_state);
    
    // Calculate approach speed based on aircraft configuration
    double vref = aircraft_state.airspeed_reference; // Reference airspeed
    guidance_commands_.approach_speed = vref + config_.approach_speed_vref_offset;
    
    // Generate throttle command for speed control
    double speed_error = guidance_commands_.approach_speed - aircraft_state.airspeed;
    guidance_commands_.throttle_command = generateThrottleGuidance(speed_error, aircraft_state);
    
    // Generate rudder command for lateral track maintenance
    double track_error = aircraft_state.track - active_runway_.runway_heading;
    guidance_commands_.rudder_command = -track_error * 0.1; // Simple proportional control
    
    guidance_commands_.sink_rate = *sink_rate;
    
    // Mark guidance as valid
    guidance_commands_.guidance_valid = true;
    
    return StatusCode::SUCCESS;
}

StatusCode AutolandGuidanceSystem::processGPSGuidance(const GPSApproachData& gps_data,
                                                     const AircraftState& aircraft_state) {
    
    // Validate GPS signal quality
    if (!gps_data.lateral_guidance_valid || !gps_data.vertical_guidance_valid) {
        guidance_commands_.guidance_valid = false;
        return StatusCode::INVALID_DATA;
    }
    
    const auto sink_rate = approachSinkRate(aircraft_state, gps_data.vertical_angle,
                                            config_.maximum_sink_rate_fpm);
    if (!sink_rate) {
        guidance_commands_.guidance_valid = false;
        return StatusCode::INVALID_DATA;
    }

    // Generate lateral guidance from GPS track
    double lateral_deviation = gps_data.lateral_deviation; // Meters
    double lateral_deviation_degrees = lateral_deviation * 0.00001; // Convert to approximate degrees
    guidance_commands_.lateral_command = generateLateralGuidance(lateral_deviation_degrees, aircraft_state);
    
    // Generate vertical guidance from GPS path
    double vertical_deviation = gps_data.vertical_deviation; // Meters
    double vertical_deviation_degrees = vertical_deviation * 0.00001; // Convert to approximate degrees
    guidance_commands_.vertical_command = generateVerticalGuidance(vertical_deviation_degrees, aircraft_state);
    
    // Calculate approach speed
    double vref = aircraft_state.airspeed_reference;
    guidance_commands_.approach_speed = vref + config_.approach_speed_vref_offset;
    
    // Generate throttle command for speed control
    double speed_error = guidance_commands_.approach_speed - aircraft_state.airspeed;
    guidance_commands_.throttle_command = generateThrottleGuidance(speed_error, aircraft_state);
    
    // Generate rudder command for course tracking
    double course_error = aircraft_state.track - gps_data.approach_course;
    guidance_commands_.rudder_command = -course_error * 0.1;
    
    guidance_commands_.sink_rate = *sink_rate;
    
    // Mark guidance as valid
    guidance_commands_.guidance_valid = true;
    
    return StatusCode::SUCCESS;
}

StatusCode AutolandGuidanceSystem::updateAutolandPhase(const AircraftState& aircraft_state) {
    
    AutolandPhase new_phase = current_phase_;
    
    // Phase transition logic based on aircraft state and configuration
    switch (current_phase_) {
        case AutolandPhase::DISABLED:
            if (autoland_active_) {
                new_phase = AutolandPhase::ARMED;
            }
            break;
            
        case AutolandPhase::ARMED:
            // Check for approach capture conditions
            if (aircraft_state.altitude <= (active_runway_.runway_elevation + 2000.0)) {
                new_phase = AutolandPhase::CAPTURE;
            }
            break;
            
        case AutolandPhase::CAPTURE:
            // Transition to track when on approach path
            if (aircraft_state.altitude <= (active_runway_.runway_elevation + 1000.0)) {
                new_phase = AutolandPhase::TRACK;
            }
            break;
            
        case AutolandPhase::TRACK:
            // Transition to final approach
            if (aircraft_state.altitude <= (active_runway_.runway_elevation + 500.0)) {
                new_phase = AutolandPhase::FINAL_APPROACH;
            }
            break;
            
        case AutolandPhase::FINAL_APPROACH:
            // Transition to flare at configured height
            if (aircraft_state.radar_altitude <= config_.flare_height_ft) {
                new_phase = AutolandPhase::FLARE;
            }
            break;
            
        case AutolandPhase::FLARE:
            // Transition to touchdown when on ground
            if (aircraft_state.on_ground) {
                new_phase = AutolandPhase::TOUCHDOWN;
            }
            break;
            
        case AutolandPhase::TOUCHDOWN:
            // Transition to rollout when ground speed is established
            if (aircraft_state.ground_speed > 10.0) {
                new_phase = AutolandPhase::ROLLOUT;
            }
            break;
            
        case AutolandPhase::ROLLOUT:
            // Transition to complete when stopped
            if (aircraft_state.ground_speed < 5.0) {
                new_phase = AutolandPhase::COMPLETE;
            }
            break;
            
        case AutolandPhase::COMPLETE:
            // Autoland complete - remain in this phase
            break;
            
        case AutolandPhase::ABORT:
            // Abort phase - remain until reset
            break;
    }
    
    // Update phase if changed
    if (new_phase != current_phase_) {
        current_phase_ = new_phase;
        phase_start_time_ = std::chrono::steady_clock::now();
    }
    
    return StatusCode::SUCCESS;
}

double AutolandGuidanceSystem::generateLateralGuidance(double lateral_deviation,
                                                      const AircraftState& aircraft_state) {
    
    // Proportional-Integral-Derivative (PID) control for lateral guidance
    static double integral_error = 0.0;
    static double previous_error = 0.0;
    
    // PID gains (tuned for autoland performance)
    const double kp = 2.0;  // Proportional gain
    const double ki = 0.1;  // Integral gain
    const double kd = 0.5;  // Derivative gain
    
    // Calculate error terms
    double error = lateral_deviation;
    integral_error += error;
    double derivative_error = error - previous_error;
    previous_error = error;
    
    // Calculate PID output
    double output = kp * error + ki * integral_error + kd * derivative_error;
    
    // Limit output to reasonable bank angle limits
    output = std::max(-25.0, std::min(25.0, output));
    
    return output;
}

double AutolandGuidanceSystem::generateVerticalGuidance(double vertical_deviation,
                                                       const AircraftState& aircraft_state) {
    
    // PID control for vertical guidance
    static double integral_error = 0.0;
    static double previous_error = 0.0;
    
    // PID gains
    const double kp = 1.5;
    const double ki = 0.05;
    const double kd = 0.3;
    
    // Calculate error terms
    double error = vertical_deviation;
    integral_error += error;
    double derivative_error = error - previous_error;
    previous_error = error;
    
    // Calculate PID output
    double output = kp * error + ki * integral_error + kd * derivative_error;
    
    // Limit output to reasonable pitch angle limits
    output = std::max(-10.0, std::min(10.0, output));
    
    return output;
}

double AutolandGuidanceSystem::generateThrottleGuidance(double speed_error,
                                                       const AircraftState& aircraft_state) {
    
    // PID control for throttle/speed
    static double integral_error = 0.0;
    static double previous_error = 0.0;
    
    // PID gains
    const double kp = 0.1;
    const double ki = 0.01;
    const double kd = 0.05;
    
    // Calculate error terms
    double error = speed_error;
    integral_error += error;
    double derivative_error = error - previous_error;
    previous_error = error;
    
    // Calculate PID output
    double output = kp * error + ki * integral_error + kd * derivative_error;
    
    // Limit output to throttle range [0.0, 1.0]
    output = std::max(0.0, std::min(1.0, output));
    
    return output;
}

bool AutolandGuidanceSystem::validateSignalQuality(const ILSSignalData& ils_data,
                                                  const GPSApproachData& gps_data) const {
    
    // Check ILS signal quality
    bool ils_quality_ok = ils_data.localizer_valid && ils_data.glideslope_valid &&
                         ils_data.localizer_signal_strength >= 0.1 &&
                         ils_data.glideslope_signal_strength >= 0.1;
    
    // Check GPS signal quality
    bool gps_quality_ok = gps_data.lateral_guidance_valid && gps_data.vertical_guidance_valid &&
                         gps_data.approach_active;
    
    // Check signal age
    auto now = std::chrono::steady_clock::now();
    auto ils_age = std::chrono::duration_cast<std::chrono::milliseconds>(now - ils_data.last_update);
    auto gps_age = std::chrono::duration_cast<std::chrono::milliseconds>(now - gps_data.last_update);
    
    bool signals_current = ils_age.count() < 200 && gps_age.count() < 200; // 200ms max age
    
    return (ils_quality_ok || gps_quality_ok) && signals_current;
}

void AutolandGuidanceSystem::updatePerformanceMetrics(const AircraftState& aircraft_state) {
    
    // Update lateral tracking error
    // This would typically be calculated from the deviation from approach path
    performance_metrics_.lateral_tracking_error = std::abs(guidance_commands_.lateral_command) * 0.1;
    
    // Update vertical tracking error
    performance_metrics_.vertical_tracking_error = std::abs(guidance_commands_.vertical_command) * 0.1;
    
    // Update approach speed deviation
    performance_metrics_.approach_speed_deviation = std::abs(guidance_commands_.approach_speed - aircraft_state.airspeed);
    
    // Update sink rate
    performance_metrics_.sink_rate = aircraft_state.vertical_speed;
    
    // Update performance category based on tracking errors
    if (performance_metrics_.lateral_tracking_error < 1.0 && 
        performance_metrics_.vertical_tracking_error < 1.0) {
        performance_metrics_.performance_category = "EXCELLENT";
        performance_metrics_.performance_acceptable = true;
    } else if (performance_metrics_.lateral_tracking_error < 2.0 && 
               performance_metrics_.vertical_tracking_error < 2.0) {
        performance_metrics_.performance_category = "GOOD";
        performance_metrics_.performance_acceptable = true;
    } else if (performance_metrics_.lateral_tracking_error < 5.0 && 
               performance_metrics_.vertical_tracking_error < 5.0) {
        performance_metrics_.performance_category = "ACCEPTABLE";
        performance_metrics_.performance_acceptable = true;
    } else {
        performance_metrics_.performance_category = "POOR";
        performance_metrics_.performance_acceptable = false;
    }
}

AutolandGuidanceCommands AutolandGuidanceSystem::getGuidanceCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return guidance_commands_;
}

StatusCode AutolandGuidanceSystem::setActiveRunway(const RunwayApproachData& runway_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    active_runway_ = runway_data;
    return StatusCode::SUCCESS;
}

StatusCode AutolandGuidanceSystem::engageAutoland(AutolandMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    current_mode_ = mode;
    autoland_active_ = true;
    current_phase_ = AutolandPhase::ARMED;
    phase_start_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

StatusCode AutolandGuidanceSystem::disengageAutoland() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    autoland_active_ = false;
    current_mode_ = AutolandMode::NONE;
    current_phase_ = AutolandPhase::DISABLED;
    guidance_commands_.guidance_valid = false;
    
    return StatusCode::SUCCESS;
}

AutolandPhase AutolandGuidanceSystem::getCurrentPhase() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_phase_;
}

AutolandMode AutolandGuidanceSystem::getAutolandMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_mode_;
}

bool AutolandGuidanceSystem::isAutolandActive() const {
    return autoland_active_;
}

bool AutolandGuidanceSystem::validateApproachConditions(const AircraftState& aircraft_state) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check altitude is appropriate for approach
    if (aircraft_state.altitude < (active_runway_.runway_elevation + 200.0) ||
        aircraft_state.altitude > (active_runway_.runway_elevation + 5000.0)) {
        return false;
    }
    
    // Check airspeed is in reasonable range
    if (aircraft_state.airspeed < 80.0 || aircraft_state.airspeed > 250.0) {
        return false;
    }
    
    // Check aircraft is configured for approach
    if (!aircraft_state.gear_down || !aircraft_state.flaps_configured) {
        return false;
    }
    
    return true;
}

AutolandPerformanceMetrics AutolandGuidanceSystem::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_metrics_;
}

// AutolandFlareController Implementation

AutolandFlareController::AutolandFlareController(const AutolandConfiguration& config)
    : config_(config)
    , flare_active_(false)
    , initialized_(false)
    , flare_initiation_height_(config.flare_height_ft)
    , flare_start_time_(std::chrono::steady_clock::now())
    , initial_sink_rate_(0.0)
    , target_touchdown_rate_(200.0) { // 200 fpm target touchdown rate
    
    // Initialize flare commands
    flare_commands_.pitch = 0.0;
    flare_commands_.roll = 0.0;
    flare_commands_.yaw = 0.0;
    flare_commands_.throttle = 0.0;
    flare_commands_.valid = false;
    
    // Initialize flare metrics
    flare_metrics_.flare_initiation_height = config.flare_height_ft;
    flare_metrics_.flare_rate = 0.0;
    flare_metrics_.touchdown_rate = 0.0;
    flare_metrics_.performance_acceptable = false;
    flare_metrics_.performance_category = "UNINITIALIZED";
}

AutolandFlareController::~AutolandFlareController() {
    // Clean up flare controller
}

StatusCode AutolandFlareController::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Initialize flare controller state
        flare_active_ = false;
        flare_initiation_height_ = config_.flare_height_ft;
        target_touchdown_rate_ = 200.0; // 200 fpm
        
        // Initialize flare commands with safe defaults
        flare_commands_.pitch = 0.0;
        flare_commands_.roll = 0.0;
        flare_commands_.yaw = 0.0;
        flare_commands_.throttle = 0.0;
        flare_commands_.valid = false;
        
        initialized_ = true;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandFlareController::initialize() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandFlareController::updateFlareControl(const AircraftState& aircraft_state,
                                                      Feet radar_altitude) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    try {
        // Check if flare should be activated
        if (!flare_active_ && radar_altitude <= flare_initiation_height_) {
            flare_active_ = true;
            flare_start_time_ = std::chrono::steady_clock::now();
            initial_sink_rate_ = aircraft_state.vertical_speed;
            
            // Record flare initiation metrics
            flare_metrics_.flare_initiation_height = radar_altitude;
        }
        
        // If flare is active, calculate flare commands
        if (flare_active_) {
            // Calculate exponential flare trajectory
            double target_pitch = calculateFlareTrajectory(radar_altitude, aircraft_state.airspeed);
            
            // Apply ground effect compensation
            target_pitch = applyGroundEffectCompensation(radar_altitude, target_pitch);
            
            // Control touchdown rate
            double sink_rate_adjustment = controlTouchdownRate(aircraft_state.vertical_speed, -target_touchdown_rate_);
            target_pitch += sink_rate_adjustment;
            
            // Set flare commands
            flare_commands_.pitch = target_pitch;
            flare_commands_.roll = 0.0; // Maintain wings level
            flare_commands_.yaw = 0.0;  // Maintain heading
            
            // Reduce throttle during flare
            flare_commands_.throttle = std::max(0.0, flare_commands_.throttle - 0.1);
            
            flare_commands_.valid = true;
            
            // Update flare metrics
            auto flare_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - flare_start_time_);
            flare_metrics_.flare_rate = target_pitch / (flare_duration.count() / 1000.0);
            flare_metrics_.touchdown_rate = aircraft_state.vertical_speed;
            
            // Check if on ground
            if (aircraft_state.on_ground) {
                flare_metrics_.performance_acceptable = (std::abs(aircraft_state.vertical_speed) <= config_.maximum_sink_rate_fpm);
                flare_metrics_.performance_category = flare_metrics_.performance_acceptable ? "GOOD" : "HARD";
            }
        } else {
            flare_commands_.valid = false;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandFlareController::updateFlareControl() failed: " << e.what() << std::endl;
        flare_commands_.valid = false;
        return StatusCode::FAILURE;
    }
}

double AutolandFlareController::calculateFlareTrajectory(Feet radar_altitude, Knots airspeed) {
    
    // Exponential flare law: pitch = A * exp(-B * h) + C
    // Where h is radar altitude, A, B, C are constants
    
    const double A = 8.0;   // Maximum pitch change (degrees)
    const double B = 0.1;   // Exponential decay rate
    const double C = 2.0;   // Minimum pitch attitude (degrees)
    
    // Calculate exponential flare pitch
    double pitch = A * exp(-B * radar_altitude) + C;
    
    // Adjust for airspeed - higher speed requires more aggressive flare
    double speed_factor = airspeed / 140.0; // Normalize to typical approach speed
    pitch *= speed_factor;
    
    // Limit pitch to reasonable values
    pitch = std::max(0.0, std::min(15.0, pitch));
    
    return pitch;
}

double AutolandFlareController::applyGroundEffectCompensation(Feet radar_altitude,
                                                            double base_pitch_command) {
    
    // Ground effect becomes significant below 50 feet
    if (radar_altitude > 50.0) {
        return base_pitch_command;
    }
    
    // Ground effect reduces required pitch as aircraft approaches ground
    double ground_effect_factor = 1.0 - (50.0 - radar_altitude) / 50.0 * 0.2; // 20% reduction at ground
    
    return base_pitch_command * ground_effect_factor;
}

double AutolandFlareController::controlTouchdownRate(double current_sink_rate,
                                                   double target_sink_rate) {
    
    // PID control for touchdown rate
    static double integral_error = 0.0;
    static double previous_error = 0.0;
    
    // PID gains
    const double kp = 0.1;
    const double ki = 0.01;
    const double kd = 0.05;
    
    // Calculate error (negative because sink rate is negative)
    double error = target_sink_rate - current_sink_rate;
    integral_error += error;
    double derivative_error = error - previous_error;
    previous_error = error;
    
    // Calculate PID output
    double output = kp * error + ki * integral_error + kd * derivative_error;
    
    // Limit output
    output = std::max(-5.0, std::min(5.0, output));
    
    return output;
}

ControlCommands AutolandFlareController::getFlareCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return flare_commands_;
}

bool AutolandFlareController::isFlareActive() const {
    return flare_active_;
}

AutolandPerformanceMetrics AutolandFlareController::getFlareMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return flare_metrics_;
}

// AutolandSafetyMonitor Implementation

AutolandSafetyMonitor::AutolandSafetyMonitor(const AutolandConfiguration& config)
    : config_(config)
    , abort_required_(false)
    , initialized_(false)
    , abort_reason_("")
    , last_safety_check_(std::chrono::steady_clock::now()) {
    
    // Initialize safety status
    safety_status_.wind_within_limits = false;
    safety_status_.visibility_within_limits = false;
    safety_status_.runway_conditions_acceptable = false;
    safety_status_.ils_signal_quality_acceptable = false;
    safety_status_.gps_signal_quality_acceptable = false;
    safety_status_.aircraft_configuration_valid = false;
    safety_status_.flight_envelope_protection_active = false;
    safety_status_.emergency_abort_capability = false;
    safety_status_.safety_status = AutolandSafetyStatus::CRITICAL;
    safety_status_.last_safety_check = std::chrono::steady_clock::now();
}

AutolandSafetyMonitor::~AutolandSafetyMonitor() {
    // Clean up safety monitor
}

StatusCode AutolandSafetyMonitor::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Initialize safety monitor state
        abort_required_ = false;
        abort_reason_ = "";
        last_safety_check_ = std::chrono::steady_clock::now();
        
        // Initialize safety status
        safety_status_.safety_status = AutolandSafetyStatus::NORMAL;
        safety_status_.active_warnings.clear();
        safety_status_.active_cautions.clear();
        safety_status_.last_safety_check = std::chrono::steady_clock::now();
        
        initialized_ = true;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSafetyMonitor::initialize() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandSafetyMonitor::updateSafetyMonitoring(const AircraftState& aircraft_state,
                                                        const WeatherData& weather_data,
                                                        const ILSSignalData& ils_data,
                                                        const GPSApproachData& gps_data,
                                                        const AutolandPerformanceMetrics& performance_metrics) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    try {
        // Update safety check timestamp
        last_safety_check_ = std::chrono::steady_clock::now();
        safety_status_.last_safety_check = last_safety_check_;
        
        // Clear previous warnings and cautions
        safety_status_.active_warnings.clear();
        safety_status_.active_cautions.clear();
        
        // Monitor weather conditions
        AutolandSafetyStatus weather_status = monitorWeatherConditions(weather_data);
        
        // Monitor signal quality
        AutolandSafetyStatus signal_status = monitorSignalQuality(ils_data, gps_data);
        
        // Monitor performance trends
        AutolandSafetyStatus performance_status = monitorPerformanceTrends(performance_metrics);
        
        // Determine overall safety status
        safety_status_.safety_status = std::max({weather_status, signal_status, performance_status});
        
        // Autoland latches the abort for this approach. The monitor reports the current sample.
        abort_reason_.clear();
        abort_required_ = evaluateAbortConditions(aircraft_state);
        if (abort_required_) {
            safety_status_.safety_status = AutolandSafetyStatus::ABORT_REQUIRED;
            safety_status_.active_warnings.push_back("AUTOLAND ABORT REQUIRED");
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSafetyMonitor::updateSafetyMonitoring() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

AutolandSafetyStatus AutolandSafetyMonitor::monitorWeatherConditions(const WeatherData& weather_data) {
    
    AutolandSafetyStatus status = AutolandSafetyStatus::NORMAL;
    
    // Check wind conditions
    if (weather_data.crosswind_component > config_.maximum_crosswind_knots) {
        safety_status_.active_warnings.push_back("CROSSWIND EXCEEDS LIMITS");
        status = AutolandSafetyStatus::CRITICAL;
        safety_status_.wind_within_limits = false;
    } else if (weather_data.crosswind_component > config_.maximum_crosswind_knots * 0.8) {
        safety_status_.active_cautions.push_back("CROSSWIND APPROACHING LIMITS");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
        safety_status_.wind_within_limits = true;
    } else {
        safety_status_.wind_within_limits = true;
    }
    
    // Check tailwind conditions
    if (weather_data.tailwind_component > config_.maximum_tailwind_knots) {
        safety_status_.active_warnings.push_back("TAILWIND EXCEEDS LIMITS");
        status = AutolandSafetyStatus::CRITICAL;
    } else if (weather_data.tailwind_component > config_.maximum_tailwind_knots * 0.8) {
        safety_status_.active_cautions.push_back("TAILWIND APPROACHING LIMITS");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
    }
    
    // Check visibility conditions
    if (weather_data.visibility < 1000.0) { // Less than 1000m visibility
        safety_status_.active_warnings.push_back("VISIBILITY BELOW MINIMUMS");
        status = AutolandSafetyStatus::CRITICAL;
        safety_status_.visibility_within_limits = false;
    } else if (weather_data.visibility < 1500.0) {
        safety_status_.active_cautions.push_back("VISIBILITY APPROACHING MINIMUMS");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
        safety_status_.visibility_within_limits = true;
    } else {
        safety_status_.visibility_within_limits = true;
    }
    
    // Check runway conditions
    if (weather_data.runway_contamination > 0.5) { // 50% contamination
        safety_status_.active_warnings.push_back("RUNWAY CONDITIONS POOR");
        status = AutolandSafetyStatus::CRITICAL;
        safety_status_.runway_conditions_acceptable = false;
    } else if (weather_data.runway_contamination > 0.3) {
        safety_status_.active_cautions.push_back("RUNWAY CONDITIONS MARGINAL");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
        safety_status_.runway_conditions_acceptable = true;
    } else {
        safety_status_.runway_conditions_acceptable = true;
    }
    
    return status;
}

AutolandSafetyStatus AutolandSafetyMonitor::monitorSignalQuality(const ILSSignalData& ils_data,
                                                                const GPSApproachData& gps_data) {
    
    AutolandSafetyStatus status = AutolandSafetyStatus::NORMAL;
    
    // Check ILS signal quality
    if (ils_data.localizer_valid && ils_data.glideslope_valid) {
        if (ils_data.localizer_signal_strength < 0.3 || ils_data.glideslope_signal_strength < 0.3) {
            safety_status_.active_warnings.push_back("ILS SIGNAL STRENGTH LOW");
            status = AutolandSafetyStatus::WARNING;
            safety_status_.ils_signal_quality_acceptable = false;
        } else if (ils_data.localizer_signal_strength < 0.5 || ils_data.glideslope_signal_strength < 0.5) {
            safety_status_.active_cautions.push_back("ILS SIGNAL STRENGTH MARGINAL");
            status = std::max(status, AutolandSafetyStatus::CAUTION);
            safety_status_.ils_signal_quality_acceptable = true;
        } else {
            safety_status_.ils_signal_quality_acceptable = true;
        }
    } else {
        safety_status_.active_warnings.push_back("ILS SIGNAL INVALID");
        status = AutolandSafetyStatus::CRITICAL;
        safety_status_.ils_signal_quality_acceptable = false;
    }
    
    // Check GPS signal quality
    if (gps_data.lateral_guidance_valid && gps_data.vertical_guidance_valid) {
        safety_status_.gps_signal_quality_acceptable = true;
    } else {
        safety_status_.active_cautions.push_back("GPS GUIDANCE DEGRADED");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
        safety_status_.gps_signal_quality_acceptable = false;
    }
    
    return status;
}

AutolandSafetyStatus AutolandSafetyMonitor::monitorPerformanceTrends(const AutolandPerformanceMetrics& performance_metrics) {
    
    AutolandSafetyStatus status = AutolandSafetyStatus::NORMAL;
    
    // Add current metrics to history
    performance_history_.push_back(performance_metrics);
    
    // Keep only last 10 entries
    if (performance_history_.size() > 10) {
        performance_history_.erase(performance_history_.begin());
    }
    
    // Check current performance
    if (!performance_metrics.performance_acceptable) {
        safety_status_.active_warnings.push_back("APPROACH PERFORMANCE DEGRADED");
        status = AutolandSafetyStatus::WARNING;
    }
    
    // Check lateral tracking error
    if (performance_metrics.lateral_tracking_error > 5.0) {
        safety_status_.active_warnings.push_back("LATERAL TRACKING ERROR EXCESSIVE");
        status = AutolandSafetyStatus::CRITICAL;
    } else if (performance_metrics.lateral_tracking_error > 3.0) {
        safety_status_.active_cautions.push_back("LATERAL TRACKING ERROR HIGH");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
    }
    
    // Check vertical tracking error
    if (performance_metrics.vertical_tracking_error > 5.0) {
        safety_status_.active_warnings.push_back("VERTICAL TRACKING ERROR EXCESSIVE");
        status = AutolandSafetyStatus::CRITICAL;
    } else if (performance_metrics.vertical_tracking_error > 3.0) {
        safety_status_.active_cautions.push_back("VERTICAL TRACKING ERROR HIGH");
        status = std::max(status, AutolandSafetyStatus::CAUTION);
    }
    
    return status;
}

bool AutolandSafetyMonitor::evaluateAbortConditions(const AircraftState& aircraft_state) {
    
    // Check for critical abort conditions
    
    // Sink rate too high
    if (aircraft_state.vertical_speed < -config_.maximum_sink_rate_fpm) {
        abort_reason_ = "EXCESSIVE SINK RATE";
        return true;
    }
    
    // Airspeed too low
    if (aircraft_state.airspeed < 80.0) {
        abort_reason_ = "AIRSPEED TOO LOW";
        return true;
    }
    
    // Airspeed too high
    if (aircraft_state.airspeed > 200.0) {
        abort_reason_ = "AIRSPEED TOO HIGH";
        return true;
    }
    
    // Bank angle too high
    if (std::abs(aircraft_state.attitude.roll) > 30.0) {
        abort_reason_ = "EXCESSIVE BANK ANGLE";
        return true;
    }
    
    // Pitch angle too high
    if (aircraft_state.attitude.pitch > 20.0 || aircraft_state.attitude.pitch < -10.0) {
        abort_reason_ = "EXCESSIVE PITCH ANGLE";
        return true;
    }
    
    return false;
}

AutolandSafetyMonitoring AutolandSafetyMonitor::getSafetyStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return safety_status_;
}

bool AutolandSafetyMonitor::isAbortRequired() const {
    return abort_required_;
}

std::string AutolandSafetyMonitor::getAbortReason() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return abort_reason_;
}

bool AutolandSafetyMonitor::validateLandingConditions(const AircraftState& aircraft_state,
                                                     const WeatherData& weather_data) const {
    
    // Check weather conditions
    if (weather_data.crosswind_component > config_.maximum_crosswind_knots) {
        return false;
    }
    
    if (weather_data.tailwind_component > config_.maximum_tailwind_knots) {
        return false;
    }
    
    if (weather_data.visibility < 1000.0) {
        return false;
    }
    
    // Check aircraft configuration
    if (!aircraft_state.gear_down || !aircraft_state.flaps_configured) {
        return false;
    }
    
    // Check approach parameters
    if (aircraft_state.airspeed < 80.0 || aircraft_state.airspeed > 200.0) {
        return false;
    }
    
    if (aircraft_state.vertical_speed < -config_.maximum_sink_rate_fpm) {
        return false;
    }
    
    return true;
}

// AutolandSystem Implementation

AutolandSystem::AutolandSystem(const AutolandConfiguration& config,
                              std::shared_ptr<FlightControlComputer> fcc,
                              std::shared_ptr<AutopilotFlightDirector> afd)
    : config_(config)
    , fcc_(fcc)
    , afd_(afd)
    , autoland_active_(false)
    , initialized_(false)
    , current_phase_(AutolandPhase::DISABLED)
    , current_mode_(AutolandMode::NONE)
    , engagement_time_(std::chrono::steady_clock::now())
    , last_update_time_(std::chrono::steady_clock::now()) {
    
    // Create autoland subsystems
    guidance_system_ = std::make_unique<AutolandGuidanceSystem>(config);
    flare_controller_ = std::make_unique<AutolandFlareController>(config);
    safety_monitor_ = std::make_unique<AutolandSafetyMonitor>(config);
}

AutolandSystem::~AutolandSystem() {
    disengageAutoland();
}

StatusCode AutolandSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Initialize subsystems
        StatusCode guidance_result = guidance_system_->initialize();
        if (guidance_result != StatusCode::SUCCESS) {
            return guidance_result;
        }
        
        StatusCode flare_result = flare_controller_->initialize();
        if (flare_result != StatusCode::SUCCESS) {
            return flare_result;
        }
        
        StatusCode safety_result = safety_monitor_->initialize();
        if (safety_result != StatusCode::SUCCESS) {
            return safety_result;
        }
        
        // Initialize autoland system state
        autoland_active_ = false;
        current_phase_ = AutolandPhase::DISABLED;
        current_mode_ = AutolandMode::NONE;
        
        // Initialize certification evidence
        certification_evidence_["System"] = "Autoland System";
        certification_evidence_["DAL"] = "A";
        certification_evidence_["Initialization"] = "SUCCESS";
        certification_evidence_["Timestamp"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        
        initialized_ = true;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::initialize() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandSystem::update(const AircraftState& aircraft_state,
                                 const WeatherData& weather_data,
                                 const ILSSignalData& ils_data,
                                 const GPSApproachData& gps_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (current_phase_ == AutolandPhase::ABORT) {
        return abort_result_;
    }

    try {
        // Update timestamp
        last_update_time_ = std::chrono::steady_clock::now();
        if (autoland_active_ && goAroundActiveUnlocked()) {
            return abortUnlocked("GO AROUND ACTIVE", nullptr, StatusCode::OK);
        }
        
        // Update safety monitoring first
        auto performance_metrics = guidance_system_->getPerformanceMetrics();
        StatusCode safety_result = safety_monitor_->updateSafetyMonitoring(
            aircraft_state, weather_data, ils_data, gps_data, performance_metrics);
        
        if (safety_result != StatusCode::SUCCESS) {
            return safety_result;
        }
        
        SensorData sensors{};
        sensors.state = aircraft_state;
        sensors.timestamp = aircraft_state.timestamp;
        sensors.origin = aircraft_state.origin;
        sensors.airspeed_knots = aircraft_state.airspeed;
        sensors.altitude_ft = aircraft_state.altitude;
        sensors.attitude = aircraft_state.attitude;
        const auto& sources = aircraft_state.sensor_status;
        const bool available = aircraft_state.sensor_validity_flags != 0U;
        sensors.airspeed_valid = available && sources.any_airspeed_valid &&
            (sources.airspeed_primary_valid || sources.airspeed_secondary_valid ||
             sources.hasValidStandbyAirspeed()) && std::isfinite(aircraft_state.airspeed);
        sensors.altitude_valid = available && std::isfinite(aircraft_state.altitude);
        sensors.attitude_valid = available && std::isfinite(aircraft_state.attitude.pitch) &&
            std::isfinite(aircraft_state.attitude.roll) && std::isfinite(aircraft_state.attitude.yaw);
        if (safety_monitor_->isAbortRequired()) {
            return abortUnlocked(safety_monitor_->getAbortReason(), &sensors, std::nullopt);
        }

        if (automatic_go_around_trigger_) {
            const auto activation = automatic_go_around_trigger_->update(aircraft_state, sensors);
            if (automatic_go_around_trigger_->shouldTriggerGoAround()) {
                std::string trigger_reason;
                switch (automatic_go_around_trigger_->getTriggerReason()) {
                    case GoAroundTriggerReason::UNSTABLE_APPROACH:
                        trigger_reason = "UNSTABLE APPROACH";
                        break;
                    case GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE:
                        trigger_reason = "EXCESSIVE DESCENT RATE";
                        break;
                    case GoAroundTriggerReason::LOW_ENERGY_STATE:
                        trigger_reason = "LOW ENERGY STATE";
                        break;
                    default:
                        trigger_reason = "AUTOMATIC GO AROUND";
                        break;
                }
                return abortUnlocked(trigger_reason, nullptr, activation);
            }
            if (activation != StatusCode::OK && activation != StatusCode::ERROR_TOO_FREQUENT) {
                return activation;
            }
        }
        
        // Update guidance system if autoland is active
        if (autoland_active_) {
            StatusCode guidance_result = guidance_system_->updateGuidance(aircraft_state, ils_data, gps_data);
            if (guidance_result != StatusCode::SUCCESS) {
                return guidance_result;
            }
            
            // Update phase
            current_phase_ = guidance_system_->getCurrentPhase();
            
            // Update flare controller if in flare phase
            if (current_phase_ == AutolandPhase::FLARE) {
                StatusCode flare_result = flare_controller_->updateFlareControl(aircraft_state, aircraft_state.radar_altitude);
                if (flare_result != StatusCode::SUCCESS) {
                    return flare_result;
                }
            }
            
            // Integrate guidance commands with FCC
            auto guidance_commands = guidance_system_->getGuidanceCommands();
            StatusCode integration_result = integrateWithFCC(guidance_commands);
            if (integration_result != StatusCode::SUCCESS) {
                return integration_result;
            }
        }
        
        // Monitor system health
        StatusCode health_result = monitorSystemHealth();
        if (health_result != StatusCode::SUCCESS) {
            return health_result;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::update() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandSystem::engageAutoland(const RunwayApproachData& runway_data,
                                         AutolandMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !fcc_) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (goAroundActiveUnlocked()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    try {
        // Set active runway
        StatusCode runway_result = guidance_system_->setActiveRunway(runway_data);
        if (runway_result != StatusCode::SUCCESS) {
            return runway_result;
        }
        
        // Engage autoland mode
        StatusCode engage_result = guidance_system_->engageAutoland(mode);
        if (engage_result != StatusCode::SUCCESS) {
            return engage_result;
        }
        
        // A new approach must evaluate its own descent before requesting another climb.
        if (!autoland_active_ && automatic_go_around_trigger_) {
            automatic_go_around_trigger_->resetTriggerState();
        }
        abort_result_ = StatusCode::OK;
        autoland_active_ = true;
        current_mode_ = mode;
        current_phase_ = AutolandPhase::ARMED;
        active_runway_ = runway_data;
        engagement_time_ = std::chrono::steady_clock::now();
        
        // Update certification evidence
        certification_evidence_["Engagement"] = "SUCCESS";
        certification_evidence_["Mode"] = std::to_string(static_cast<int>(mode));
        certification_evidence_["Runway"] = runway_data.runway_id;
        certification_evidence_["Engagement_Time"] = std::to_string(engagement_time_.time_since_epoch().count());
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::engageAutoland() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandSystem::disengageAutoland() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Disengage guidance system
        guidance_system_->disengageAutoland();
        
        // Update system state
        autoland_active_ = false;
        current_mode_ = AutolandMode::NONE;
        current_phase_ = AutolandPhase::DISABLED;
        
        // Update certification evidence
        certification_evidence_["Disengagement"] = "SUCCESS";
        certification_evidence_["Disengagement_Time"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::disengageAutoland() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

bool AutolandSystem::goAroundActiveUnlocked() const {
    return (coupled_go_around_ && coupled_go_around_->isActive()) ||
           (afd_ && afd_->getCurrentMode() == AutopilotMode::GO_AROUND) ||
           (fcc_ && fcc_->getMode() == AutopilotMode::GO_AROUND);
}

StatusCode AutolandSystem::executeAbort(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    return abortUnlocked(reason, nullptr, std::nullopt);
}

StatusCode AutolandSystem::abortUnlocked(const std::string& reason, const SensorData* sample,
                                         std::optional<StatusCode> activation) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (current_phase_ == AutolandPhase::ABORT) {
        return abort_result_;
    }
    try {
        current_phase_ = AutolandPhase::ABORT;
        current_mode_ = AutolandMode::NONE;
        autoland_active_ = false;
        abort_result_ = guidance_system_->disengageAutoland();
        // A trigger has already requested coupling. Never retry its rejected command here.
        if (!activation && coupled_go_around_ && !goAroundActiveUnlocked()) {
            activation = sample
                ? coupled_go_around_->activateAutomaticGoAround(sample->state, *sample)
                : coupled_go_around_->activateGoAround(false);
        }
        const bool engaged = goAroundActiveUnlocked();
        if (activation && *activation != StatusCode::OK) {
            abort_result_ = *activation;
        } else if (coupled_go_around_ && !engaged) {
            abort_result_ = StatusCode::ERROR_INVALID_STATE;
        }
        certification_evidence_["Abort"] = "EXECUTED";
        certification_evidence_["Abort_Reason"] = reason;
        certification_evidence_["Abort_Time"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        certification_evidence_["Go_Around_Triggered"] = engaged ? "YES" : "NO";
        certification_evidence_["Go_Around_Status"] = std::to_string(static_cast<int>(abort_result_));
        return abort_result_;
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::executeAbort() failed: " << e.what() << std::endl;
        abort_result_ = StatusCode::FAILURE;
        return abort_result_;
    }
}

StatusCode AutolandSystem::integrateWithFCC(const AutolandGuidanceCommands& guidance_commands) {
    
    if (!guidance_commands.guidance_valid) {
        return StatusCode::INVALID_DATA;
    }
    
    try {
        // Convert autoland commands to FCC commands
        // This would integrate with the existing FCC interface
        
        // Set autopilot mode based on autoland phase
        AutopilotMode ap_mode = AutopilotMode::APPROACH;
        
        if (current_phase_ == AutolandPhase::FLARE) {
            ap_mode = AutopilotMode::LANDING; // Assuming LANDING mode exists
        }
        
        // Request mode changes through the AFDM when it is configured.
        StatusCode mode_result = afd_
            ? afd_->requestModeChange(ap_mode)
            : fcc_->setMode(ap_mode);
        if (mode_result != StatusCode::SUCCESS) {
            return mode_result;
        }
        
        // Set target values
        fcc_->setTargets(
            active_runway_.runway_elevation, // Target altitude
            active_runway_.runway_heading,   // Target heading
            -guidance_commands.sink_rate     // FCC vertical speed is positive up
        );
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        std::cerr << "AutolandSystem::integrateWithFCC() failed: " << e.what() << std::endl;
        return StatusCode::FAILURE;
    }
}

StatusCode AutolandSystem::handlePhaseTransition(AutolandPhase new_phase) {
    
    if (new_phase == current_phase_) {
        return StatusCode::SUCCESS;
    }
    
    // Handle phase-specific transitions
    switch (new_phase) {
        case AutolandPhase::FLARE:
            // Transition to flare mode
            certification_evidence_["Flare_Entry"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            break;
            
        case AutolandPhase::TOUCHDOWN:
            // Transition to touchdown
            certification_evidence_["Touchdown"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            break;
            
        case AutolandPhase::COMPLETE:
            // Autoland complete
            certification_evidence_["Completion"] = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            break;
            
        default:
            break;
    }
    
    current_phase_ = new_phase;
    return StatusCode::SUCCESS;
}

StatusCode AutolandSystem::monitorSystemHealth() {
    
    // Check FCC health
    if (!fcc_ || !fcc_->isHealthy()) {
        return StatusCode::SYSTEM_FAULT;
    }
    
    // Check subsystem health
    if (!guidance_system_->isAutolandActive() && autoland_active_) {
        return StatusCode::SYSTEM_FAULT;
    }
    
    return StatusCode::SUCCESS;
}

AutolandPhase AutolandSystem::getAutolandStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_phase_;
}

AutolandSafetyMonitoring AutolandSystem::getSafetyStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return safety_monitor_->getSafetyStatus();
}

AutolandPerformanceMetrics AutolandSystem::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return guidance_system_->getPerformanceMetrics();
}

std::map<std::string, std::string> AutolandSystem::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return certification_evidence_;
}

bool AutolandSystem::validateAutolandCapability(const RunwayApproachData& runway_data,
                                               const AircraftState& aircraft_state,
                                               const WeatherData& weather_data) const {

    // Check if autoland is enabled
    if (!config_.enable_autoland) {
        return false;
    }

    // Check runway autoland certification
    if (!runway_data.autoland_certified) {
        return false;
    }

    // Check approach conditions
    if (!guidance_system_->validateApproachConditions(aircraft_state)) {
        return false;
    }

    // Check landing conditions
    if (!safety_monitor_->validateLandingConditions(aircraft_state, weather_data)) {
        return false;
    }

    return true;
}

void AutolandSystem::setAutomaticGoAroundTrigger(
    std::shared_ptr<AutomaticGoAroundTrigger> trigger) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (automatic_go_around_trigger_ && automatic_go_around_trigger_ != trigger) {
        automatic_go_around_trigger_->setCoupledGoAroundSystem(nullptr);
    }
    automatic_go_around_trigger_ = trigger;
    if (trigger) {
        trigger->setCoupledGoAroundSystem(coupled_go_around_);
    }
}

void AutolandSystem::setCoupledGoAroundSystem(
    std::shared_ptr<CoupledGoAroundSystem> go_around) {
    std::lock_guard<std::mutex> lock(mutex_);
    coupled_go_around_ = go_around;
    if (coupled_go_around_ && afd_) {
        coupled_go_around_->setAutopilotInterface(afd_);
    }

    // Update the automatic trigger with the new go-around system
    if (automatic_go_around_trigger_) {
        automatic_go_around_trigger_->setCoupledGoAroundSystem(go_around);
    }
}

// Helper functions for CAT III autoland enhancements

double calculateApproachSpeed(const AircraftState& aircraft_state) {
    // Base approach speed calculation
    double weight_factor = 1.0; // Would use actual weight
    double base_vref = 130.0 + weight_factor * 10.0;
    return base_vref;
}

double calculateCATIIIApproachSpeed(const AircraftState& aircraft_state) {
    // CAT III approach speed with wind compensation
    double base_speed = calculateApproachSpeed(aircraft_state);
    double wind_correction = 0.0;
    double gust_factor = 5.0;

    return base_speed + wind_correction + gust_factor;
}

double calculateBeamBendCompensation(double radio_altitude) {
    // ILS beam bending compensation for low altitude
    if (radio_altitude > 200.0) {
        return 0.0;
    }
    
    // Beam bending increases near ground
    double bend_factor = (200.0 - radio_altitude) / 200.0;
    return bend_factor * 0.5; // Maximum 0.5 degree compensation
}

double calculateRudderCommand(const AircraftState& aircraft_state, const ILSSignalData& ils_data) {
    (void)ils_data;
    double crosswind_component = 0.0;
    double crab_angle = std::atan2(crosswind_component, aircraft_state.airspeed) * 180.0 / M_PI;

    if (aircraft_state.radio_altitude < 50.0) {
        return -crab_angle * 0.5;
    }

    return 0.0;
}

StatusCode processInertialGuidance(const AircraftState& aircraft_state) {
    // Inertial-only guidance for CAT III when ILS degraded
    // Uses last known good state and inertial sensors
    static AircraftState last_good_state;
    static bool inertial_mode = false;
    
    if (!inertial_mode) {
        last_good_state = aircraft_state;
        inertial_mode = true;
    }
    
    // Dead reckoning based on inertial data
    // This is simplified - real implementation would use Kalman filtering
    
    return StatusCode::SUCCESS;
}

AutolandGuidanceCommands generateRolloutGuidance(const AircraftState& aircraft_state, 
                                                const ILSSignalData& ils_data) {
    AutolandGuidanceCommands rollout_commands;
    
    // Use localizer for runway centerline tracking during rollout
    if (ils_data.localizer_valid) {
        double centerline_error = ils_data.localizer_deviation * 100.0; // Convert to feet
        
        // Proportional steering control
        double steering_gain = 0.1;
        rollout_commands.rudder_command = -centerline_error * steering_gain;
        
        // Limit steering authority at high speed
        double speed_factor = std::max(0.2, 1.0 - aircraft_state.ground_speed / 100.0);
        rollout_commands.rudder_command *= speed_factor;
    }
    
    // No pitch or roll during rollout
    rollout_commands.lateral_command = 0.0;
    rollout_commands.vertical_command = 0.0;
    rollout_commands.throttle_command = 0.0; // Idle
    
    rollout_commands.guidance_valid = true;
    rollout_commands.current_phase = AutolandPhase::ROLLOUT;
    rollout_commands.timestamp = std::chrono::steady_clock::now();
    
    return rollout_commands;
}

double calculateAutoBrakeCommand(const AircraftState& aircraft_state) {
    double target_deceleration = 5.0;
    double current_deceleration = aircraft_state.vertical_acceleration;

    double error = target_deceleration - current_deceleration;
    double brake_command = error * 0.1;

    if (aircraft_state.ground_speed > 80.0) {
        brake_command *= 0.5;
    } else if (aircraft_state.ground_speed < 30.0) {
        brake_command *= 1.5;
    }

    brake_command = std::max(0.0, std::min(1.0, brake_command));

    return brake_command;
}

} // namespace ap
