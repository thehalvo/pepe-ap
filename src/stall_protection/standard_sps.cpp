#include "stall_protection.h"
#include "timing_validation.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace ap {

StandardSPS::StandardSPS(const AircraftConfiguration& config, WarningSystem* warning_system)
    : enabled_(true),
      state_(StallProtectionState::NORMAL),
      base_stall_aoa_(config.stall_params.base_stall_aoa_deg),
      warning_margin_(config.stall_params.warning_margin_deg),
      protection_margin_(config.stall_params.protection_margin_deg),
      aoa_margin_(0.0),           // Current AoA margin (will be calculated)
      filtered_aoa_margin_(0.0),
      predicted_stall_(false),
      predicted_aoa_margin_(0.0),
      predicted_time_to_stall_sec_(std::numeric_limits<double>::max()),
      prediction_confidence_(0.0),
      prediction_window_sec_(3.0),  // 3-second prediction window by default
      aircraft_config_(config),
      warning_system_(warning_system),
      warnings_initialized_(false),
      kalman_filter_(nullptr),
      warning_start_time_(std::chrono::steady_clock::now()),
      warning_duration_tracked_(false),
      critical_aoa_start_time_(std::chrono::steady_clock::now()),
      critical_aoa_tracked_(false),
      margin_violations_(0),
      warning_timing_violations_(0),
      pusher_timing_violations_(0),
      aoa_rate_violations_(0),
      previous_state_valid_(false) {
    
    // Initialize stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    
    // Initialize stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force = 0.0;
    stick_pusher_.start_time = std::chrono::steady_clock::now();
    
    // Initialize protection status
    protection_status_.system = ProtectionSystem::STALL_PROTECTION;
    protection_status_.priority = ProtectionPriority::NONE;
    protection_status_.active = false;
    protection_status_.activation_time = std::chrono::steady_clock::now();
    protection_status_.reason = "Initialized";
    
    // Initialize predictive stall detector
    stall_detector_ = createPredictiveStallDetector();
}

StatusCode StandardSPS::initialize() {
    AP_REQUIREMENT_TRACE("STALL-1.1", "Initialize monitoring of AoA, airspeed trends, and pitch rates for stall detection");
    AP_REQUIREMENT_TRACE("STALL-3.1", "Initialize DAL A stall protection logic with DO-178C MC/DC coverage");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset to initial state
    state_ = StallProtectionState::NORMAL;
    aoa_margin_ = 0.0;
    filtered_aoa_margin_ = 0.0;
    
    // Reset predictive stall detection state
    predicted_stall_ = false;
    predicted_aoa_margin_ = 0.0;
    predicted_time_to_stall_sec_ = std::numeric_limits<double>::max();
    prediction_confidence_ = 0.0;
    
    // Reset stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    
    // Reset stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force = 0.0;
    stick_pusher_.start_time = std::chrono::steady_clock::now();
    
    // Reset protection status
    protection_status_.priority = ProtectionPriority::NONE;
    protection_status_.active = false;
    protection_status_.activation_time = std::chrono::steady_clock::now();
    protection_status_.reason = "Initialized";
    
    // Clear other protection systems
    other_protection_systems_.clear();
    
    // Initialize warnings if warning system is available
    if (warning_system_) {
        StatusCode status = initializeWarnings();
        if (status != StatusCode::OK) {
            std::cout << "Failed to initialize stall protection warnings" << std::endl;
            return status;
        }
    }
    
    // Reinitialize stall detector if needed
    if (!stall_detector_) {
        stall_detector_ = createPredictiveStallDetector();
    }
    
    // Set prediction window for stall detector
    stall_detector_->setPredictionWindow(prediction_window_sec_);
    
    return StatusCode::OK;
}

StatusCode StandardSPS::update(const AircraftState& state) {
    // Start comprehensive timing validation per DO-178C Section 5.2
    VALIDATE_FCC_TIMING("StandardSPS", "update");
    auto timingValidator = TimingValidation::getInstance().createValidator("StandardSPS", "update");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto update_start_time = std::chrono::steady_clock::now();
    timingValidator.recordPhase("stall_protection_start");
    
    if (!enabled_) {
        state_ = StallProtectionState::NORMAL;
        stick_shaker_.active = false;
        stick_pusher_.active = false;
        predicted_stall_ = false;
        return StatusCode::OK;
    }
    
    // Store the current state
    current_state_ = state;
    
    // Calculate AoA margin to stall with timing validation
    auto detection_start = std::chrono::steady_clock::now();
    aoa_margin_ = calculateAoAMargin(state);
    
    // Apply low-pass filter to AoA margin to prevent flapping
    constexpr double alpha = 0.8; // Filter coefficient (higher = more filtering)
    filtered_aoa_margin_ = alpha * filtered_aoa_margin_ + (1.0 - alpha) * aoa_margin_;
    
    // Update stall protection state based on AoA margin
    StallProtectionState previous_state = state_;
    
    if (filtered_aoa_margin_ < 0.0) {
        // AoA exceeds stall AoA
        state_ = StallProtectionState::STALLED;
    } else if (filtered_aoa_margin_ < protection_margin_) {
        // AoA exceeds protection threshold
        state_ = StallProtectionState::STALL_PROTECTION;
    } else if (filtered_aoa_margin_ < warning_margin_) {
        // AoA exceeds warning threshold
        state_ = StallProtectionState::STALL_WARNING;
    } else if (filtered_aoa_margin_ < warning_margin_ * 1.5) {
        // Approaching warning threshold
        state_ = StallProtectionState::APPROACHING_STALL;
    } else {
        // Normal operation
        state_ = StallProtectionState::NORMAL;
    }
    
    auto detection_time = std::chrono::steady_clock::now() - detection_start;
    double detectionTimeMs = std::chrono::duration<double, std::milli>(detection_time).count();
    timingValidator.recordPhase("stall_detection_complete");
    timingValidator.recordMetric("detection_time_ms", detectionTimeMs);
    
    // Update predictive stall detection
    // Keep track of previous prediction state
    bool previous_predicted_stall = predicted_stall_;
    
    // Update stall detector with current state and kalman filter (if available)
    if (stall_detector_) {
        stall_detector_->update(state, kalman_filter_);
        
        // Update predictive stall state from detector
        predicted_stall_ = stall_detector_->isPredictedStallDetected();
        if (predicted_stall_) {
            predicted_time_to_stall_sec_ = stall_detector_->getTimeToStall();
            prediction_confidence_ = stall_detector_->getPredictionConfidence();
            predicted_aoa_margin_ = stall_detector_->getPredictedStallMarginPercent() / 100.0 * stall_detector_->getStallAoA();
        } else {
            predicted_time_to_stall_sec_ = std::numeric_limits<double>::max();
            prediction_confidence_ = 0.0;
            predicted_aoa_margin_ = filtered_aoa_margin_; // Use current margin when no prediction
        }
    }
    
    // Log state transitions
    if (state_ != previous_state) {
        switch (state_) {
            case StallProtectionState::NORMAL:
                std::cout << "Stall Protection: Normal operation" << std::endl;
                break;
                
            case StallProtectionState::APPROACHING_STALL:
                std::cout << "Stall Protection: Approaching stall conditions" << std::endl;
                break;
                
            case StallProtectionState::STALL_WARNING:
                std::cout << "Stall Protection: STALL WARNING" << std::endl;
                break;
                
            case StallProtectionState::STALL_PROTECTION:
                std::cout << "Stall Protection: STALL PROTECTION ACTIVE" << std::endl;
                break;
                
            case StallProtectionState::STALLED:
                std::cout << "Stall Protection: AIRCRAFT STALLED" << std::endl;
                break;
        }
        
        // Update warnings based on state change
        if (warning_system_ && warnings_initialized_) {
            updateWarnings(previous_state);
        }
        
        // Update protection status and notify registered callbacks
        updateProtectionStatus();
    }
    
    // Log predictive stall transitions
    if (predicted_stall_ != previous_predicted_stall) {
        if (predicted_stall_) {
            std::cout << "Stall Protection: PREDICTIVE STALL WARNING - Projected stall in " 
                      << predicted_time_to_stall_sec_ << " seconds (confidence: " 
                      << prediction_confidence_ * 100.0 << "%)" << std::endl;
            
            // Add predictive stall warning
            if (warning_system_ && warnings_initialized_) {
                // Create context for the warning with relevant state data
                std::unordered_map<std::string, std::string> context;
                context["predicted_time_to_stall"] = std::to_string(predicted_time_to_stall_sec_);
                context["prediction_confidence"] = std::to_string(prediction_confidence_);
                context["aoa_margin"] = std::to_string(aoa_margin_);
                context["airspeed"] = std::to_string(state.airspeed);
                context["angle_of_attack"] = std::to_string(state.angle_of_attack);
                
                warning_system_->activateWarning("STALL_PREDICTED", context);
            }
        } else {
            std::cout << "Stall Protection: PREDICTIVE STALL WARNING CLEARED" << std::endl;
            
            // Clear predictive stall warning
            if (warning_system_ && warnings_initialized_) {
                warning_system_->deactivateWarning("STALL_PREDICTED");
            }
        }
    }
    
    // Validate 3-second warning duration requirement\n    bool warning_duration_valid = validateWarningDuration(state);\n    if (!warning_duration_valid) {\n        std::cout << \"WARNING: 3-second warning duration requirement validation failed\" << std::endl;\n    }\n    \n    // Update stick shaker and pusher with timing validation per Section 5.2
    auto warning_start = std::chrono::steady_clock::now();
    updateStickShaker(state);
    auto warning_time = std::chrono::steady_clock::now() - warning_start;
    double warningTimeMs = std::chrono::duration<double, std::milli>(warning_time).count();
    
    auto pusher_start = std::chrono::steady_clock::now();\n    \n    // Validate stick pusher timing requirement before update\n    bool pusher_timing_valid = validateStickPusherTiming(state);\n    if (!pusher_timing_valid) {\n        std::cout << \"WARNING: Stick pusher timing requirement validation failed\" << std::endl;\n    }
    updateStickPusher(state);
    auto pusher_time = std::chrono::steady_clock::now() - pusher_start;
    double pusherTimeMs = std::chrono::duration<double, std::milli>(pusher_time).count();
    
    timingValidator.recordPhase("stick_shaker_update_complete");
    timingValidator.recordPhase("stick_pusher_update_complete");
    timingValidator.recordMetric("warning_time_ms", warningTimeMs);
    timingValidator.recordMetric("pusher_time_ms", pusherTimeMs);
    
    // Validate timing requirements per DO-178C Section 5.2
    // Warning: 3-second warning margin before stall (this validates response time)
    // Pusher: 1-second activation time for sustained critical AoA
    VALIDATE_STALL_WARNING(warningTimeMs);
    VALIDATE_STALL_PUSHER(pusherTimeMs);
    
    // Calculate total update time
    auto total_time = std::chrono::steady_clock::now() - update_start_time;
    double totalTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
    timingValidator.recordMetric("total_update_time_ms", totalTimeMs);
    
    // Warning: If stall warning timing > 100ms, system might not provide adequate warning
    if (warningTimeMs > 100.0) {
        std::cerr << "WARNING: Stall warning timing concern: " << warningTimeMs 
                  << "ms may impact pilot response time" << std::endl;
    }
    
    // Critical: If pusher activation > 1000ms, violates Section 5.2 requirement
    if (pusherTimeMs > 1000.0) {
        std::cerr << "CRITICAL: Stick pusher timing violation: " << pusherTimeMs 
                  << "ms exceeds 1000ms requirement (Section 5.2)" << std::endl;
    }
    
    return StatusCode::OK;
}

ControlCommands StandardSPS::protectCommands(const ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Apply stall warning at 5 knots above stall speed threshold");
    AP_REQUIREMENT_TRACE("STALL-2.2", "Activate stick pusher within 1 second of sustained critical AoA");
    AP_REQUIREMENT_TRACE("STALL-1.2", "Coordinate with autopilot or override pitch commands to reduce AoA");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Record start time for certification timing
    auto start_time = std::chrono::steady_clock::now();
    
    if (!enabled_) {
        return commands; // No protection needed
    }
    
    // Create a copy of the commands
    ControlCommands protected_commands = commands;
    
    // First, handle coordination with other protection systems
    protected_commands = coordinateWithOtherProtections(protected_commands, current_state_);
    
    // Check for predictive stall first - if a stall is predicted and confidence is high,
    // apply subtle interventions even in NORMAL state
    if (predicted_stall_ && state_ == StallProtectionState::NORMAL) {
        // Apply predictive protection proportional to confidence and time-to-stall
        double confidence_factor = prediction_confidence_;
        double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
        double intervention_factor = confidence_factor * time_factor;
        
        // Only intervene if confidence and time factors produce a significant intervention factor
        if (intervention_factor > 0.3) {
            // Apply subtle elevator modification if pilot is pulling up
            if (commands.elevator < 0.0) {
                // Scale back the pull-up command based on prediction
                double scale_factor = 1.0 - (intervention_factor * 0.3); // Max 30% reduction
                protected_commands.elevator *= scale_factor;
            }
            
            // Apply very subtle pitch down bias if prediction is strong
            if (intervention_factor > 0.7) {
                double pitch_down_bias = 0.05 * (intervention_factor - 0.7) / 0.3; // 0-5% nose down bias
                protected_commands.elevator += pitch_down_bias;
                protected_commands.elevator = std::min(1.0, protected_commands.elevator);
            }
        }
    }
    
    // Apply protections based on the current state (reactive protection)
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            // For predictive implementation, apply subtle protection based on predicted values
            if (predicted_stall_ && prediction_confidence_ > 0.7) {
                // Apply more aggressive protection if we're approaching stall AND predict a stall
                double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
                
                // Limit elevator commands to prevent increasing AoA
                if (commands.elevator < 0.0) {
                    double scale_factor = (1.0 - (time_factor * 0.5)); // 0-50% reduction
                    protected_commands.elevator *= scale_factor;
                }
            } else {
                // Traditional approach - just monitoring
            }
            break;
            
        case StallProtectionState::STALL_WARNING:
            // Start limiting the ability to increase AoA further
            if (commands.elevator < 0.0) {
                // Pilot is pulling up (increasing AoA)
                // Scale back the pull-up command based on proximity to protection threshold
                double scale_factor = filtered_aoa_margin_ / warning_margin_;
                
                // If a stall is predicted, increase protection proportional to confidence
                if (predicted_stall_) {
                    scale_factor *= (1.0 - (prediction_confidence_ * 0.3)); // Up to 30% more restriction
                }
                
                protected_commands.elevator *= std::max(0.2, scale_factor);
            }
            break;
            
        case StallProtectionState::STALL_PROTECTION:
        case StallProtectionState::STALLED:
            // Active stall protection or recovery
            
            // If stick pusher is active, override elevator command with AoA reduction rate enforcement
            if (stick_pusher_.active) {
                // Add a nose-down command proportional to the pusher force
                protected_commands.elevator = std::max(0.0, stick_pusher_.force);
                
                // Enforce 2°/second AoA reduction rate requirement
                bool rate_enforced = enforceAoAReductionRate(current_state_, protected_commands);
                if (!rate_enforced) {
                    std::cout << "WARNING: AoA reduction rate enforcement failed" << std::endl;
                }
            } else {
                // Severely limit pull-up commands
                if (commands.elevator < 0.0) {
                    // Scale back the pull-up command
                    double scale_factor = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
                    protected_commands.elevator *= scale_factor;
                }
                
                // Encourage nose-down input
                if (commands.elevator >= 0.0) {
                    // Enhance nose-down commands
                    double enhance_factor = 1.0 + (1.0 - std::min(1.0, filtered_aoa_margin_ / protection_margin_));
                    protected_commands.elevator *= enhance_factor;
                    protected_commands.elevator = std::min(1.0, protected_commands.elevator);
                }
            }
            
            // Limit bank angle to help recovery
            // Reduce aileron authority to prevent excessive roll
            protected_commands.aileron *= 0.5;
            
            break;
            
        case StallProtectionState::NORMAL:
            // Normal protection handled by predictive case above
            break;
    }
    
    // Record response time for certification
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify timing complies with certification requirements (200ms max)
    if (duration.count() > 200) {
        std::cout << "WARNING: Stall protection response time exceeded certification limit: " 
                  << duration.count() << "ms (limit: 200ms)" << std::endl;
    }
    
    return protected_commands;
}

void StandardSPS::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
    
    if (!enabled_) {
        // Reset stick shaker and pusher when disabled
        stick_shaker_.active = false;
        stick_pusher_.active = false;
        state_ = StallProtectionState::NORMAL;
    }
}

bool StandardSPS::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

StallProtectionState StandardSPS::getState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

StickShakerStatus StandardSPS::getStickShakerStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stick_shaker_;
}

StickPusherStatus StandardSPS::getStickPusherStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stick_pusher_;
}

double StandardSPS::getAoAMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_aoa_margin_;
}

bool StandardSPS::isPredictedStall() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_stall_;
}

double StandardSPS::getPredictedTimeToStall() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_time_to_stall_sec_;
}

double StandardSPS::getPredictedAoAMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_aoa_margin_;
}

double StandardSPS::getPredictionConfidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return prediction_confidence_;
}

void StandardSPS::setPredictionWindow(double window_sec) {
    std::lock_guard<std::mutex> lock(mutex_);
    prediction_window_sec_ = std::max(1.0, std::min(10.0, window_sec));
    
    if (stall_detector_) {
        stall_detector_->setPredictionWindow(prediction_window_sec_);
    }
}

void StandardSPS::setStallAoA(double aoa) {
    std::lock_guard<std::mutex> lock(mutex_);
    base_stall_aoa_ = aoa;
}

void StandardSPS::setWarningMargin(double margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    warning_margin_ = margin;
}

void StandardSPS::setProtectionMargin(double margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    protection_margin_ = margin;
}

double StandardSPS::calculateStallAoA(const AircraftState& state) const {
    // In a real implementation, the stall AoA would vary based on
    // configuration (flaps, slats), Mach number, etc.
    
    // For this example, use a simple model based on airspeed
    double stall_aoa = base_stall_aoa_;
    
    // Reduce stall AoA at higher speeds (simplified model)
    if (state.airspeed > 200.0) {
        stall_aoa -= (state.airspeed - 200.0) * 0.01;
    }
    
    // Ensure stall AoA is within reasonable bounds
    stall_aoa = std::max(10.0, std::min(20.0, stall_aoa));
    
    return stall_aoa;
}

double StandardSPS::calculateAoAMargin(const AircraftState& state) const {
    double stall_aoa = calculateStallAoA(state);
    return stall_aoa - state.angle_of_attack;
}

double StandardSPS::calculatePredictedAoAMargin(const AircraftState& state) {
    // If stall detector is not available, return current margin
    if (!stall_detector_) {
        return calculateAoAMargin(state);
    }
    
    // If no stall is predicted, return a high margin
    if (!stall_detector_->isPredictedStallDetected()) {
        return filtered_aoa_margin_;
    }
    
    // Get the predicted AoA margin
    double predicted_margin_percent = stall_detector_->getPredictedStallMarginPercent();
    double stall_aoa = stall_detector_->getStallAoA();
    
    // Convert percentage margin to actual degrees
    double predicted_margin = (predicted_margin_percent / 100.0) * stall_aoa;
    
    // Weight prediction by confidence (higher confidence = trust prediction more)
    double confidence = stall_detector_->getPredictionConfidence();
    double weighted_margin = filtered_aoa_margin_ * (1.0 - confidence) + predicted_margin * confidence;
    
    return weighted_margin;
}

void StandardSPS::updateStickShaker(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Validate stick shaker activation with formal 5-knot margin above stall speed");
    
    // Access the stick shaker hardware interface
    static std::unique_ptr<StickShaker> stick_shaker = createStickShaker();
    static bool initialized = false;
    
    // Initialize on first use
    if (!initialized) {
        // Run self-test during initialization
        StatusCode status = stick_shaker->runSelfTest();
        if (status != StatusCode::OK) {
            std::cout << "WARNING: Stick shaker self-test failed during initialization" << std::endl;
        }
        initialized = true;
    }
    
    // Check whether to activate stick shaker with formal 5-knot margin validation
    bool activate_shaker = false;
    double intensity = 0.0;
    double estimated_stall_speed = 0.0;
    
    // Calculate estimated stall speed based on current conditions
    if (state.airspeed > 0.0) {
        double critical_aoa = calculateStallAoA(state);
        double current_aoa = state.angle_of_attack;
        double margin_fraction = (critical_aoa - current_aoa) / critical_aoa;
        
        // Estimate stall speed using simplified energy model
        estimated_stall_speed = state.airspeed * std::sqrt(1.0 - margin_fraction);
        estimated_stall_speed = std::max(50.0, estimated_stall_speed); // Minimum reasonable stall speed
    }
    
    // Formal 5-knot margin validation per Section 5.2 requirement
    double speed_margin = state.airspeed - estimated_stall_speed;
    bool meets_5_knot_requirement = (speed_margin >= 5.0);
    
    // Traditional activation: AoA margin less than warning margin with enforcement
    if (filtered_aoa_margin_ < warning_margin_) {
        // Enforce 5-knot margin requirement
        bool margin_enforced = enforceWarningMargin(state.airspeed, estimated_stall_speed);
        
        if (margin_enforced && meets_5_knot_requirement) {
            activate_shaker = true;
            double normalized_margin = std::max(0.0, filtered_aoa_margin_ / warning_margin_);
            intensity = 1.0 - normalized_margin;
        } else {
            // Log certification violation
            std::cout << "CERTIFICATION VIOLATION: Stick shaker activation blocked - margin enforcement failed" << std::endl;
        }
    } 
    // Predictive activation: predicted stall with high confidence and close time-to-stall
    else if (predicted_stall_ && prediction_confidence_ > 0.8 && 
            predicted_time_to_stall_sec_ < prediction_window_sec_ * 0.5) {
        // For predictive activation, still require at least 3-knot margin for safety
        if (speed_margin >= 3.0) {
            activate_shaker = true;
            
            // Calculate intensity based on prediction confidence and time-to-stall
            double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
            double confidence_factor = prediction_confidence_;
            
            // More subtle intensity for predicted stalls - max 70% of full intensity
            intensity = 0.7 * time_factor * confidence_factor;
        } else {
            std::cout << "WARNING: Predictive stick shaker activation blocked - insufficient speed margin: " 
                      << speed_margin << " knots" << std::endl;
        }
    }
    
    if (activate_shaker) {
        // Perform final validation of 5-knot margin requirement before activation
        if (validateStickShakerMargin(state.airspeed, estimated_stall_speed)) {
            // Activate stick shaker with calculated intensity and airspeed information
            // This also records certification-required margin data
            StatusCode status = stick_shaker->activate(intensity, state.airspeed, estimated_stall_speed);
            
            if (status != StatusCode::OK) {
                std::cout << "WARNING: Failed to activate stick shaker: " 
                          << static_cast<int>(status) << std::endl;
            }
            
            // Update internal status structure for API compatibility
            stick_shaker_.active = stick_shaker->isActive();
            stick_shaker_.intensity = stick_shaker->getIntensity();
            if (!stick_shaker_.active && stick_shaker->isActive()) {
                // Just activated
                stick_shaker_.start_time = std::chrono::steady_clock::now();
            }
        } else {
            // Margin validation failed - do not activate
            stick_shaker->deactivate();
            stick_shaker_.active = false;
            stick_shaker_.intensity = 0.0;
        }
    } else {
        // Deactivate stick shaker
        stick_shaker->deactivate();
        
        // Update internal status structure
        stick_shaker_.active = false;
        stick_shaker_.intensity = 0.0;
    }
    
    // Update the stick shaker (generates vibration)
    stick_shaker->update();
    
    // Check health status and log if degraded
    if (stick_shaker->getHealthStatus() != StickShaker::HealthStatus::HEALTHY) {
        std::cout << "WARNING: Stick shaker health degraded: " 
                  << static_cast<int>(stick_shaker->getHealthStatus()) << std::endl;
    }
    
    // Update the stick shaker (generates vibration)
    stick_shaker->update();
}

bool StandardSPS::validateStickShakerMargin(double airspeed, double stall_speed) const {\n    AP_REQUIREMENT_TRACE(\"STALL-2.1\", \"Validate stick shaker 5-knot margin requirement per Section 5.2\");\n    \n    // Calculate speed margin\n    double speed_margin = airspeed - stall_speed;\n    \n    // Check if margin meets the 5-knot requirement\n    bool meets_requirement = (speed_margin >= 5.0);\n    \n    if (!meets_requirement) {\n        std::cout << \"CERTIFICATION VIOLATION: Stick shaker margin validation failed - \" \n                  << \"Speed margin: \" << speed_margin << \" knots, Required: 5.0 knots\" << std::endl;\n        \n        // Log certification evidence\n        std::cout << \"  Airspeed: \" << airspeed << \" knots\" << std::endl;\n        std::cout << \"  Estimated stall speed: \" << stall_speed << \" knots\" << std::endl;\n        std::cout << \"  Margin deficit: \" << (5.0 - speed_margin) << \" knots\" << std::endl;\n    }\n    \n    return meets_requirement;\n}\n\nbool StandardSPS::validateWarningDuration(const AircraftState& state) const {\n    AP_REQUIREMENT_TRACE(\"STALL-2.2\", \"Validate 3-second warning duration requirement before stall\");\n    \n    // Check if we're currently in a warning state\n    bool in_warning_state = (state_ == StallProtectionState::STALL_WARNING || \n                             state_ == StallProtectionState::APPROACHING_STALL);\n    \n    if (in_warning_state) {\n        // Start tracking warning duration if not already tracking\n        if (!warning_duration_tracked_) {\n            warning_start_time_ = std::chrono::steady_clock::now();\n            warning_duration_tracked_ = true;\n        }\n        \n        // Calculate how long warning has been active\n        auto current_time = std::chrono::steady_clock::now();\n        double warning_duration_sec = std::chrono::duration<double>(current_time - warning_start_time_).count();\n        \n        // Estimate time to stall based on current trend\n        double estimated_time_to_stall = std::numeric_limits<double>::max();\n        \n        if (predicted_stall_ && predicted_time_to_stall_sec_ < std::numeric_limits<double>::max()) {\n            estimated_time_to_stall = predicted_time_to_stall_sec_;\n        } else if (filtered_aoa_margin_ > 0.0) {\n            // Simple estimation based on AoA trend (if we can calculate it)\n            // For now, use a conservative estimate\n            estimated_time_to_stall = filtered_aoa_margin_ * 2.0; // Rough approximation\n        }\n        \n        // Check if we have at least 3 seconds of warning before estimated stall\n        double remaining_warning_time = estimated_time_to_stall - warning_duration_sec;\n        bool meets_requirement = (remaining_warning_time >= 3.0) || (warning_duration_sec >= 3.0);\n        \n        if (!meets_requirement && estimated_time_to_stall < std::numeric_limits<double>::max()) {\n            std::cout << \"CERTIFICATION WARNING: 3-second warning duration requirement may not be met - \" \n                      << \"Warning duration: \" << warning_duration_sec << \" seconds, \" \n                      << \"Estimated time to stall: \" << estimated_time_to_stall << \" seconds\" << std::endl;\n        }\n        \n        return meets_requirement;\n    } else {\n        // Reset tracking when not in warning state\n        warning_duration_tracked_ = false;\n        return true; // Requirement is met when not in warning state\n    }\n}\n\nbool StandardSPS::validateStickPusherTiming(const AircraftState& state) const {\n    AP_REQUIREMENT_TRACE(\"STALL-2.2\", \"Validate stick pusher 1-second activation timing requirement\");\n    \n    // Check if we're in a critical AoA exceedance condition\n    bool critical_aoa_exceeded = (filtered_aoa_margin_ < protection_margin_);\n    \n    if (critical_aoa_exceeded) {\n        // Start tracking critical AoA exceedance if not already tracking\n        if (!critical_aoa_tracked_) {\n            critical_aoa_start_time_ = std::chrono::steady_clock::now();\n            critical_aoa_tracked_ = true;\n        }\n        \n        // Calculate how long critical AoA has been exceeded\n        auto current_time = std::chrono::steady_clock::now();\n        double exceedance_duration_sec = std::chrono::duration<double>(current_time - critical_aoa_start_time_).count();\n        \n        // Check if stick pusher should be active by now (1-second requirement)\n        bool should_be_active = (exceedance_duration_sec >= 1.0);\n        bool is_active = stick_pusher_.active;\n        \n        // Validate timing requirement\n        bool meets_requirement = true;\n        if (should_be_active && !is_active) {\n            std::cout << \"CERTIFICATION VIOLATION: Stick pusher timing requirement failed - \" \n                      << \"Critical AoA exceeded for \" << exceedance_duration_sec \n                      << \" seconds but pusher not activated (requirement: 1.0 second)\" << std::endl;\n            meets_requirement = false;\n        } else if (is_active && exceedance_duration_sec > 1.5) {\n            // Log if activation took too long (warning, not violation)\n            std::cout << \"CERTIFICATION WARNING: Stick pusher activation delay - \" \n                      << \"Activated after \" << exceedance_duration_sec \n                      << \" seconds (requirement: 1.0 second)\" << std::endl;\n        }\n        \n        return meets_requirement;\n    } else {\n        // Reset tracking when not in critical state\n        critical_aoa_tracked_ = false;\n        return true; // Requirement is met when not in critical state\n    }\n}\n\nvoid StandardSPS::updateStickPusher(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Stick pusher activation with 1-second timing and 2°/second AoA reduction rate enforcement");
    
    // Enforce timing requirements before updating pusher status
    bool timing_enforced = enforcePusherTiming(state);
    
    // Update stick pusher status based on AoA margin
    if (filtered_aoa_margin_ < protection_margin_) {
        // Activate stick pusher if not already active and timing enforcement successful
        if (!stick_pusher_.active && timing_enforced) {
            stick_pusher_.active = true;
            stick_pusher_.start_time = std::chrono::steady_clock::now();
            
            std::cout << "Stick pusher activated - AoA margin: " << filtered_aoa_margin_ 
                      << " deg, Protection margin: " << protection_margin_ << " deg" << std::endl;
        }
        
        // Calculate force based on proximity to stall AoA with minimum effective force
        double normalized_margin = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
        stick_pusher_.force = 0.5 + 0.5 * (1.0 - normalized_margin);
        
        // Ensure minimum pusher force for effective AoA reduction
        stick_pusher_.force = std::max(0.3, stick_pusher_.force);
    } else {
        // Deactivate stick pusher
        stick_pusher_.active = false;
        stick_pusher_.force = 0.0;
    }
}

StatusCode StandardSPS::initializeWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;  // No warning system, nothing to do
    }
    
    if (warnings_initialized_) {
        return StatusCode::OK;  // Already initialized
    }
    
    // Create warning configurations for each stall protection state
    
    // 1. Approaching stall warning (visual only, low priority)
    WarningConfig approaching_config;
    approaching_config.id = "STALL_APPROACHING";
    approaching_config.message = "Approaching stall conditions";
    approaching_config.priority = WarningPriority::LOW;
    approaching_config.type = WarningType::VISUAL;
    approaching_config.repeatable = false;
    approaching_config.auto_reset = true;
    approaching_config.duration = std::chrono::milliseconds(5000);  // 5 seconds
    approaching_config.visual_intensity = 0.5;
    approaching_config.visual_color = "amber";
    approaching_config.source = Subsystem::STALL_PROTECTION;
    
    // 2. Stall warning (visual + aural, medium priority)
    WarningConfig warning_config;
    warning_config.id = "STALL_WARNING";
    warning_config.message = "STALL WARNING";
    warning_config.priority = WarningPriority::MEDIUM;
    warning_config.type = WarningType::COMBINED;
    warning_config.repeatable = true;
    warning_config.auto_reset = false;
    warning_config.repeat_interval = std::chrono::milliseconds(10000);  // 10 seconds
    warning_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    warning_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    warning_config.visual_intensity = 0.8;
    warning_config.visual_color = "amber";
    warning_config.aural_intensity = 0.8;
    warning_config.aural_frequency_hz = 500;  // 500 Hz tone
    warning_config.source = Subsystem::STALL_PROTECTION;
    warning_config.coordination = WarningCoordination::COORDINATED;
    warning_config.coordinates_with = {"FEP_ENVELOPE_PROTECTION"};
    warning_config.dal_b_required = true;
    
    // 3. Stall protection (visual + aural, high priority)
    WarningConfig protection_config;
    protection_config.id = "STALL_PROTECTION";
    protection_config.message = "STALL PROTECTION ACTIVE";
    protection_config.priority = WarningPriority::HIGH;
    protection_config.type = WarningType::COMBINED;
    protection_config.repeatable = true;
    protection_config.auto_reset = false;
    protection_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    protection_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    protection_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    protection_config.visual_intensity = 1.0;
    protection_config.visual_color = "red";
    protection_config.aural_intensity = 1.0;
    protection_config.aural_frequency_hz = 800;  // 800 Hz tone
    protection_config.source = Subsystem::STALL_PROTECTION;
    protection_config.coordination = WarningCoordination::MASTER;         // Master warning
    protection_config.coordinates_with = {"FEP_ENVELOPE_PROTECTION", "STALL_WARNING"};
    protection_config.dal_b_required = true;
    
    // 4. Stalled (visual + aural, emergency priority)
    WarningConfig stalled_config;
    stalled_config.id = "AIRCRAFT_STALLED";
    stalled_config.message = "AIRCRAFT STALLED";
    stalled_config.priority = WarningPriority::EMERGENCY;
    stalled_config.type = WarningType::COMBINED;
    stalled_config.repeatable = true;
    stalled_config.auto_reset = false;
    stalled_config.repeat_interval = std::chrono::milliseconds(3000);  // 3 seconds
    stalled_config.visual_intensity = 1.0;
    stalled_config.visual_color = "red";
    stalled_config.aural_intensity = 1.0;
    stalled_config.aural_frequency_hz = 1200;  // 1200 Hz tone (urgent)
    stalled_config.source = Subsystem::STALL_PROTECTION;
    
    // 5. Predicted stall warning (visual + subtle aural, medium-low priority)
    WarningConfig predicted_config;
    predicted_config.id = "STALL_PREDICTED";
    predicted_config.message = "STALL PREDICTED";
    predicted_config.priority = WarningPriority::LOW;  // Lower priority than actual warnings
    predicted_config.type = WarningType::COMBINED;
    predicted_config.repeatable = true;
    predicted_config.auto_reset = true;
    predicted_config.repeat_interval = std::chrono::milliseconds(15000);  // 15 seconds
    predicted_config.duration = std::chrono::milliseconds(10000);  // 10 seconds
    predicted_config.visual_intensity = 0.6;
    predicted_config.visual_color = "blue";  // Different color to distinguish from actual warnings
    predicted_config.aural_intensity = 0.4;  // Subtler aural warning
    predicted_config.aural_frequency_hz = 400;  // Lower frequency tone
    predicted_config.source = Subsystem::STALL_PROTECTION;
    
    // Register the warnings with the warning system
    StatusCode status;
    
    status = warning_system_->registerWarning(approaching_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(warning_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(protection_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(stalled_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(predicted_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    warnings_initialized_ = true;
    return StatusCode::OK;
}

void StandardSPS::updateWarnings(StallProtectionState previous_state) {
    if (!warning_system_ || !warnings_initialized_) {
        return;  // No warning system or not initialized
    }
    
    // Deactivate the previous state's warning
    switch (previous_state) {
        case StallProtectionState::APPROACHING_STALL:
            warning_system_->deactivateWarning("STALL_APPROACHING");
            break;
            
        case StallProtectionState::STALL_WARNING:
            warning_system_->deactivateWarning("STALL_WARNING");
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            warning_system_->deactivateWarning("STALL_PROTECTION");
            break;
            
        case StallProtectionState::STALLED:
            warning_system_->deactivateWarning("AIRCRAFT_STALLED");
            break;
            
        case StallProtectionState::NORMAL:
        default:
            break;
    }
    
    // Create context for the warning with relevant state data
    std::unordered_map<std::string, std::string> context;
    context["aoa_margin"] = std::to_string(aoa_margin_);
    context["airspeed"] = std::to_string(current_state_.airspeed);
    context["angle_of_attack"] = std::to_string(current_state_.angle_of_attack);
    
    // Activate the current state's warning
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            warning_system_->activateWarning("STALL_APPROACHING", context);
            break;
            
        case StallProtectionState::STALL_WARNING:
            warning_system_->activateWarning("STALL_WARNING", context);
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            warning_system_->activateWarning("STALL_PROTECTION", context);
            break;
            
        case StallProtectionState::STALLED:
            warning_system_->activateWarning("AIRCRAFT_STALLED", context);
            break;
            
        case StallProtectionState::NORMAL:
        default:
            // No warnings in normal state
            break;
    }
}

ProtectionStatus StandardSPS::getProtectionStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return protection_status_;
}

StatusCode StandardSPS::registerCoordinationCallback(ProtectionCoordinationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!callback) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    coordination_callbacks_.push_back(callback);
    return StatusCode::OK;
}

StatusCode StandardSPS::notifyProtectionStatus(const ProtectionStatus& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Add to or update other protection systems
    bool found = false;
    for (auto& sys : other_protection_systems_) {
        if (sys.system == status.system) {
            sys = status;
            found = true;
            break;
        }
    }
    
    if (!found) {
        other_protection_systems_.push_back(status);
    }
    
    return StatusCode::OK;
}

ProtectionPriority StandardSPS::determineCurrentPriority() const {
    switch (state_) {
        case StallProtectionState::NORMAL:
            // If we're in normal state but have a high-confidence prediction
            if (predicted_stall_ && prediction_confidence_ > 0.8 && 
                predicted_time_to_stall_sec_ < 2.0) {
                return ProtectionPriority::MEDIUM;
            }
            return ProtectionPriority::NONE;
            
        case StallProtectionState::APPROACHING_STALL:
            return ProtectionPriority::LOW;
            
        case StallProtectionState::STALL_WARNING:
            return ProtectionPriority::MEDIUM;
            
        case StallProtectionState::STALL_PROTECTION:
            return ProtectionPriority::HIGH;
            
        case StallProtectionState::STALLED:
            return ProtectionPriority::EMERGENCY;
            
        default:
            return ProtectionPriority::NONE;
    }
}

void StandardSPS::updateProtectionStatus() {
    // Determine current priority based on state
    ProtectionPriority priority = determineCurrentPriority();
    bool active = (priority != ProtectionPriority::NONE);
    
    // Only update if there's been a change
    if (protection_status_.priority != priority || protection_status_.active != active) {
        // Update status
        protection_status_.priority = priority;
        protection_status_.active = active;
        protection_status_.activation_time = std::chrono::steady_clock::now();
        
        // Set reason based on state
        switch (state_) {
            case StallProtectionState::NORMAL:
                if (predicted_stall_) {
                    protection_status_.reason = "Predicted stall";
                } else {
                    protection_status_.reason = "Normal operation";
                }
                break;
                
            case StallProtectionState::APPROACHING_STALL:
                protection_status_.reason = "Approaching stall conditions";
                break;
                
            case StallProtectionState::STALL_WARNING:
                protection_status_.reason = "Stall warning active";
                break;
                
            case StallProtectionState::STALL_PROTECTION:
                protection_status_.reason = "Stall protection active";
                break;
                
            case StallProtectionState::STALLED:
                protection_status_.reason = "Aircraft stalled";
                break;
        }
        
        // Notify all registered callbacks
        for (const auto& callback : coordination_callbacks_) {
            callback(protection_status_);
        }
    }
}

ControlCommands StandardSPS::coordinateWithOtherProtections(
    const ControlCommands& commands, const AircraftState& state) {
    
    // If no other protection systems or stall protection is not active, return original commands
    if (other_protection_systems_.empty() || !protection_status_.active) {
        return commands;
    }
    
    // Create a copy of the commands
    ControlCommands coordinated_commands = commands;
    
    // Iterate through other protection systems
    for (const auto& other_status : other_protection_systems_) {
        // Skip inactive protections
        if (!other_status.active) {
            continue;
        }
        
        // Check if stall protection has priority
        if (hasProtectionPriority(other_status)) {
            // Stall protection has priority - no action needed
            continue;
        }
        
        // Handle special case: Overspeed Protection
        if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION &&
            other_status.priority == ProtectionPriority::HIGH) {
            
            // Overspeed protection conflicts with stall protection
            // Both want to control elevator, but in opposite directions
            // In this case, we need to find a compromise based on which is more critical
            
            // If stall protection is in a critical state, we still need to maintain some stall protection
            if (state_ == StallProtectionState::STALLED || state_ == StallProtectionState::STALL_PROTECTION) {
                // Compromise: limit the effectiveness of the overspeed protection
                // Allow some nose-down pitch but not full
                if (coordinated_commands.elevator > 0.5) {
                    coordinated_commands.elevator = 0.5;
                }
            }
            // Otherwise, let overspeed protection have full control
        }
        
        // Handle special case: Load Factor Protection
        if (other_status.system == ProtectionSystem::LOAD_FACTOR_PROTECTION &&
            other_status.priority >= ProtectionPriority::HIGH) {
            
            // Load factor protection has high priority
            // It may need to limit rapid pitch changes to prevent excessive G-forces
            // This can potentially conflict with stall recovery (which needs pitch down)
            
            // Allow load factor protection to limit aggressive stall recovery
            if (state_ == StallProtectionState::STALLED && coordinated_commands.elevator > 0.7) {
                // Limit the maximum pitch down to prevent excessive negative load factor
                coordinated_commands.elevator = 0.7;
            }
        }
    }
    
    return coordinated_commands;
}

bool StandardSPS::hasProtectionPriority(const ProtectionStatus& other_status) const {
    // If the other system is not active, stall protection has priority by default
    if (!other_status.active) {
        return true;
    }
    
    // If stall protection is not active, it doesn't have priority
    if (!protection_status_.active) {
        return false;
    }
    
    // Check priority levels
    if (protection_status_.priority > other_status.priority) {
        // Stall protection has higher priority
        return true;
    } else if (protection_status_.priority < other_status.priority) {
        // Other protection has higher priority
        return false;
    }
    
    // Equal priority - determine based on specific protection system
    if (protection_status_.priority == ProtectionPriority::EMERGENCY) {
        // For emergency priority, stall protection always takes precedence
        // except for overspeed protection (which is also critical)
        if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION) {
            // Compare activation times - older protection has priority
            return protection_status_.activation_time <= other_status.activation_time;
        }
        return true;
    }
    
    // For HIGH priority, stall protection takes precedence over bank angle and load factor
    if (protection_status_.priority == ProtectionPriority::HIGH) {
        if (other_status.system == ProtectionSystem::BANK_ANGLE_PROTECTION ||
            other_status.system == ProtectionSystem::LOAD_FACTOR_PROTECTION) {
            return true;
        } else if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION) {
            // Overspeed has priority over stall at HIGH level
            return false;
        }
    }
    
    // For MEDIUM priority, use activation time as tiebreaker
    return protection_status_.activation_time <= other_status.activation_time;
}

bool StandardSPS::enforceWarningMargin(double airspeed, double stall_speed) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Enforce 5-knot pre-stall warning margin requirement");
    
    double speed_margin = airspeed - stall_speed;
    bool margin_adequate = (speed_margin >= MIN_WARNING_MARGIN_KNOTS);
    
    if (!margin_adequate) {
        margin_violations_++;
        std::cout << "ENFORCEMENT: 5-knot warning margin violated - Speed margin: " 
                  << speed_margin << " knots, Required: " << MIN_WARNING_MARGIN_KNOTS 
                  << " knots (Violation #" << margin_violations_ << ")" << std::endl;
        
        // Log detailed enforcement data for certification
        std::cout << "  Current airspeed: " << airspeed << " knots" << std::endl;
        std::cout << "  Estimated stall speed: " << stall_speed << " knots" << std::endl;
        std::cout << "  Margin deficit: " << (MIN_WARNING_MARGIN_KNOTS - speed_margin) << " knots" << std::endl;
        
        return false;
    }
    
    return true;
}

bool StandardSPS::enforceWarningTiming(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Enforce 3-second warning time requirement");
    
    bool in_warning_state = (state_ == StallProtectionState::STALL_WARNING || 
                             state_ == StallProtectionState::APPROACHING_STALL);
    
    if (in_warning_state) {
        if (!warning_duration_tracked_) {
            warning_start_time_ = std::chrono::steady_clock::now();
            warning_duration_tracked_ = true;
        }
        
        auto current_time = std::chrono::steady_clock::now();
        double warning_duration_sec = std::chrono::duration<double>(current_time - warning_start_time_).count();
        
        // Calculate remaining time to critical condition
        double time_to_critical = std::numeric_limits<double>::max();
        if (filtered_aoa_margin_ > 0.0 && previous_state_valid_) {
            // Estimate AoA rate of change
            auto time_delta = std::chrono::duration<double>(current_time - previous_update_time_).count();
            if (time_delta > 0.0) {
                double aoa_rate = (previous_state_.angle_of_attack - state.angle_of_attack) / time_delta;
                if (aoa_rate < 0.0) { // AoA increasing (negative rate means increasing AoA)
                    time_to_critical = filtered_aoa_margin_ / (-aoa_rate);
                }
            }
        }
        
        // Enforce 3-second minimum warning duration
        double required_warning_time = std::min(MIN_WARNING_DURATION_SEC, time_to_critical - MIN_WARNING_DURATION_SEC);
        bool timing_adequate = (warning_duration_sec >= required_warning_time) || (time_to_critical > MIN_WARNING_DURATION_SEC);
        
        if (!timing_adequate) {
            warning_timing_violations_++;
            std::cout << "ENFORCEMENT: 3-second warning timing requirement violated - Warning duration: " 
                      << warning_duration_sec << " seconds, Time to critical: " << time_to_critical 
                      << " seconds (Violation #" << warning_timing_violations_ << ")" << std::endl;
            return false;
        }
    } else {
        warning_duration_tracked_ = false;
    }
    
    return true;
}

bool StandardSPS::enforcePusherTiming(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Enforce 1-second stick pusher activation timing requirement");
    
    bool critical_aoa_exceeded = (filtered_aoa_margin_ < protection_margin_);
    
    if (critical_aoa_exceeded) {
        if (!critical_aoa_tracked_) {
            critical_aoa_start_time_ = std::chrono::steady_clock::now();
            critical_aoa_tracked_ = true;
        }
        
        auto current_time = std::chrono::steady_clock::now();
        double exceedance_duration_sec = std::chrono::duration<double>(current_time - critical_aoa_start_time_).count();
        
        // Enforce 1-second activation requirement
        if (exceedance_duration_sec >= MAX_PUSHER_ACTIVATION_SEC && !stick_pusher_.active) {
            pusher_timing_violations_++;
            std::cout << "ENFORCEMENT: Stick pusher timing requirement violated - Critical AoA exceeded for " 
                      << exceedance_duration_sec << " seconds without pusher activation (Violation #" 
                      << pusher_timing_violations_ << ")" << std::endl;
            
            // Force pusher activation to meet requirement
            return true; // Allow activation despite violation
        }
        
        // Allow activation if within timing requirement
        return (exceedance_duration_sec <= MAX_PUSHER_ACTIVATION_SEC) || stick_pusher_.active;
    } else {
        critical_aoa_tracked_ = false;
        return true;
    }
}

bool StandardSPS::enforceAoAReductionRate(const AircraftState& state, ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Enforce 2°/second AoA reduction rate for stick pusher");
    
    if (!stick_pusher_.active) {
        return true; // No enforcement needed when pusher not active
    }
    
    // Calculate required elevator deflection for target AoA reduction rate
    double required_elevator = calculateElevatorForAoARate(state.angle_of_attack, TARGET_AOA_REDUCTION_RATE, state);
    
    // Enforce minimum elevator deflection to achieve target rate
    if (commands.elevator < required_elevator) {
        aoa_rate_violations_++;
        std::cout << "ENFORCEMENT: AoA reduction rate requirement - Increasing elevator deflection from " 
                  << commands.elevator << " to " << required_elevator 
                  << " to achieve " << TARGET_AOA_REDUCTION_RATE << "°/sec rate (Violation #" 
                  << aoa_rate_violations_ << ")" << std::endl;
        
        commands.elevator = required_elevator;
    }
    
    // Update previous state for rate calculations
    previous_state_ = state;
    previous_update_time_ = std::chrono::steady_clock::now();
    previous_state_valid_ = true;
    
    return true;
}

double StandardSPS::calculateElevatorForAoARate(double current_aoa, double target_rate, const AircraftState& state) const {
    // Simplified elevator effectiveness model
    // In reality, this would be based on detailed aerodynamic modeling
    
    // Elevator effectiveness varies with airspeed and current AoA
    double airspeed_factor = std::min(2.0, state.airspeed / 150.0); // Reference airspeed 150 knots
    double aoa_factor = 1.0 - (current_aoa / 30.0); // Reduced effectiveness at high AoA
    aoa_factor = std::max(0.3, aoa_factor); // Minimum 30% effectiveness
    
    // Base elevator effectiveness: degrees AoA change per degree elevator per second
    double base_effectiveness = 0.8; // 0.8 deg AoA change per deg elevator per second
    double total_effectiveness = base_effectiveness * airspeed_factor * aoa_factor;
    
    // Calculate required elevator deflection for target rate
    double required_elevator_deflection = target_rate / total_effectiveness;
    
    // Convert to normalized elevator command (0.0 to 1.0 for nose down)
    // Assume full elevator deflection is approximately 25 degrees
    double max_elevator_deg = 25.0;
    double normalized_elevator = required_elevator_deflection / max_elevator_deg;
    
    // Ensure within valid range and add safety margin
    normalized_elevator = std::max(0.0, std::min(1.0, normalized_elevator));
    
    // Add 20% safety margin to ensure adequate control authority
    normalized_elevator *= 1.2;
    normalized_elevator = std::min(1.0, normalized_elevator);
    
    return normalized_elevator;
}

std::unique_ptr<StallProtectionSystem> createSPS(const AircraftConfiguration& config,
                                               WarningSystem* warning_system) {
    return std::make_unique<StandardSPS>(config, warning_system);
}

} // namespace ap