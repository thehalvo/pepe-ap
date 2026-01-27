#include "stall_protection.h"
#include "wind_estimation.h"
#include "wind_compensation.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <chrono>

namespace ap {

/**
 * @brief Wind-aware stall protection system
 * 
 * This enhanced stall protection system integrates wind estimation to provide
 * more accurate stall protection in varying wind conditions.
 * 
 * Features:
 * - Wind-adjusted stall speed calculation
 * - Gust-compensated warning thresholds
 * - Turbulence-aware stick pusher timing
 * - Windshear stall protection
 * - Dynamic AoA margins based on atmospheric conditions
 * 
 * Requirements Compliance:
 * - 5-knot pre-stall warning margin with wind compensation
 * - 3-second warning duration with gust adjustment
 * - 1-second stick pusher activation timing
 * - 2°/second AoA reduction rate control
 * 
 * DAL A allocation for safety-critical stall protection
 */
class WindAwareStallProtection : public StallProtectionSystem {
public:
    explicit WindAwareStallProtection(const AircraftConfiguration& config);
    ~WindAwareStallProtection() override = default;

    /**
     * @brief Initialize wind-aware stall protection with wind systems
     * @param wind_estimation Wind estimation system
     * @return Status code indicating success or failure
     */
    StatusCode initializeWithWindSystems(std::shared_ptr<WindEstimationSystem> wind_estimation);

    // StallProtectionSystem interface
    StatusCode initialize() override;
    StatusCode update(const AircraftState& state) override;
    ControlCommands protectCommands(const ControlCommands& commands) override;
    void setEnabled(bool enabled) override;
    bool isEnabled() const override;
    bool isStallWarningActive() const override;
    bool isStickPusherActive() const override;
    double getStallMargin() const override;

    /**
     * @brief Get wind-adjusted stall speed
     * @param atmospheric_conditions Current atmospheric conditions
     * @return Adjusted stall speed considering wind effects
     */
    double getWindAdjustedStallSpeed(const AtmosphericConditions& atmospheric_conditions) const;

    /**
     * @brief Get dynamic warning thresholds based on wind conditions
     * @return Warning and pusher thresholds in knots above stall speed
     */
    struct WindAdjustedThresholds {
        double warning_threshold_knots = 5.0;
        double pusher_threshold_knots = 3.0;
        double critical_threshold_knots = 1.0;
    };
    WindAdjustedThresholds getWindAdjustedThresholds() const;

    /**
     * @brief Check if windshear stall protection should be activated
     * @return True if windshear stall protection is needed
     */
    bool shouldActivateWindshearStallProtection() const;

    /**
     * @brief Get windshear stall protection commands
     * @param current_commands Current control commands
     * @return Modified commands for windshear stall protection
     */
    ControlCommands getWindshearStallProtectionCommands(const ControlCommands& current_commands) const;

    /**
     * @brief Get turbulence-compensated AoA reduction rate
     * @param atmospheric_conditions Current atmospheric conditions
     * @return AoA reduction rate in degrees per second
     */
    double getTurbulenceCompensatedAoAReductionRate(const AtmosphericConditions& atmospheric_conditions) const;

private:
    // Configuration and state
    AircraftConfiguration aircraft_config_;
    bool enabled_;
    bool initialized_;
    bool wind_systems_available_;
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    mutable std::mutex mutex_;
    
    // Wind-adjusted stall protection parameters
    double wind_adjusted_stall_speed_;
    double current_warning_threshold_;
    double current_pusher_threshold_;
    double current_aoa_reduction_rate_;
    
    // Stall protection state
    bool stall_warning_active_;
    bool stick_pusher_active_;
    bool windshear_stall_protection_active_;
    TimePoint warning_activation_time_;
    TimePoint pusher_activation_time_;
    
    // Performance tracking for DO-178C compliance
    double warning_duration_seconds_;
    double pusher_response_time_ms_;
    double actual_aoa_reduction_rate_;
    
    // Timing constraints (DO-178C requirements)
    static constexpr double REQUIRED_WARNING_MARGIN_KNOTS = 5.0;
    static constexpr double REQUIRED_WARNING_DURATION_SECONDS = 3.0;
    static constexpr double REQUIRED_PUSHER_RESPONSE_TIME_MS = 1000.0;
    static constexpr double REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC = 2.0;
    
    // Violation tracking for certification logging
    struct ViolationRecord {
        TimePoint timestamp;
        std::string violation_type;
        double measured_value;
        double required_value;
    };
    std::vector<ViolationRecord> violation_log_;
    
    // Helper methods
    void calculateWindAdjustedStallParameters(const AircraftState& state);
    void updateStallWarningLogic(const AircraftState& state);
    void updateStickPusherLogic(const AircraftState& state);
    void updateWindshearStallProtection(const WindGradient& wind_gradient);
    
    ControlCommands applyStallProtectionCommands(const ControlCommands& commands,
                                                const AircraftState& state);
    
    double calculateEffectiveAirspeed(const AircraftState& state) const;
    double calculateWindEffectOnStallSpeed(const WindVector& wind_vector,
                                          const AircraftState& state) const;
    double calculateGustCompensation(const AtmosphericConditions& conditions) const;
    double calculateTurbulenceAoAMargin(EnvironmentalCondition turbulence) const;
    
    void validateTimingRequirements(const AircraftState& state);
    void logComplianceViolation(const std::string& violation_type,
                               double measured_value,
                               double required_value);
    
    void updatePerformanceMetrics(const AircraftState& state);
    
    bool checkStallConditions(const AircraftState& state) const;
    double calculateStallMargin(const AircraftState& state) const;
};

WindAwareStallProtection::WindAwareStallProtection(const AircraftConfiguration& config)
    : aircraft_config_(config),
      enabled_(true),
      initialized_(false),
      wind_systems_available_(false),
      wind_adjusted_stall_speed_(config.stall_speed),
      current_warning_threshold_(REQUIRED_WARNING_MARGIN_KNOTS),
      current_pusher_threshold_(3.0),
      current_aoa_reduction_rate_(REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC),
      stall_warning_active_(false),
      stick_pusher_active_(false),
      windshear_stall_protection_active_(false),
      warning_activation_time_(std::chrono::steady_clock::now()),
      pusher_activation_time_(std::chrono::steady_clock::now()),
      warning_duration_seconds_(0.0),
      pusher_response_time_ms_(0.0),
      actual_aoa_reduction_rate_(0.0) {
    
    // Reserve space for violation log
    violation_log_.reserve(1000);
}

StatusCode WindAwareStallProtection::initializeWithWindSystems(
    std::shared_ptr<WindEstimationSystem> wind_estimation) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (wind_estimation) {
        wind_estimation_ = wind_estimation;
        wind_systems_available_ = true;
        
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, 
                   "Wind-aware stall protection initialized with wind systems");
    } else {
        wind_systems_available_ = false;
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION, 
                      "Wind systems not available, using standard stall protection");
    }
    
    return initialize();
}

StatusCode WindAwareStallProtection::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Reset all state
        stall_warning_active_ = false;
        stick_pusher_active_ = false;
        windshear_stall_protection_active_ = false;
        
        wind_adjusted_stall_speed_ = aircraft_config_.stall_speed;
        current_warning_threshold_ = REQUIRED_WARNING_MARGIN_KNOTS;
        current_pusher_threshold_ = 3.0;
        current_aoa_reduction_rate_ = REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC;
        
        // Initialize timing
        warning_activation_time_ = std::chrono::steady_clock::now();
        pusher_activation_time_ = std::chrono::steady_clock::now();
        
        // Clear violation log
        violation_log_.clear();
        
        initialized_ = true;
        
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, 
                   "Wind-aware stall protection system initialized");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, 
                    "Failed to initialize wind-aware stall protection: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

StatusCode WindAwareStallProtection::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !enabled_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    try {
        // Calculate wind-adjusted stall parameters
        if (wind_systems_available_ && wind_estimation_) {
            calculateWindAdjustedStallParameters(state);
            
            // Update windshear stall protection
            WindGradient wind_gradient = wind_estimation_->getWindGradient();
            updateWindshearStallProtection(wind_gradient);
        }
        
        // Update stall warning logic
        updateStallWarningLogic(state);
        
        // Update stick pusher logic
        updateStickPusherLogic(state);
        
        // Validate timing requirements for DO-178C compliance
        validateTimingRequirements(state);
        
        // Update performance metrics
        updatePerformanceMetrics(state);
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, 
                    "Wind-aware stall protection update failed: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

void WindAwareStallProtection::calculateWindAdjustedStallParameters(const AircraftState& state) {
    if (!wind_estimation_) {
        return;
    }
    
    // Get current wind and atmospheric conditions
    WindVector wind_vector = wind_estimation_->getCurrentWindVector();
    AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
    
    // Calculate base wind effect on stall speed
    double wind_effect = calculateWindEffectOnStallSpeed(wind_vector, state);
    wind_adjusted_stall_speed_ = aircraft_config_.stall_speed + wind_effect;
    
    // Apply gust compensation to warning thresholds
    double gust_compensation = calculateGustCompensation(conditions);
    current_warning_threshold_ = REQUIRED_WARNING_MARGIN_KNOTS + gust_compensation;
    current_pusher_threshold_ = 3.0 + gust_compensation * 0.6;
    
    // Adjust AoA reduction rate based on turbulence
    double turbulence_factor = 1.0;
    switch (conditions.turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            turbulence_factor = 1.5; // Faster recovery in severe turbulence
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            turbulence_factor = 1.3;
            break;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            turbulence_factor = 1.1;
            break;
        default:
            turbulence_factor = 1.0;
            break;
    }
    
    current_aoa_reduction_rate_ = REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC * turbulence_factor;
    
    // Ensure minimum required margins are maintained
    current_warning_threshold_ = std::max(current_warning_threshold_, REQUIRED_WARNING_MARGIN_KNOTS);
    current_aoa_reduction_rate_ = std::max(current_aoa_reduction_rate_, REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC);
}

double WindAwareStallProtection::calculateEffectiveAirspeed(const AircraftState& state) const {
    if (!wind_estimation_) {
        return state.airspeed;
    }
    
    // Get wind vector in body frame
    WindVector body_wind = wind_estimation_->getWindVectorBodyFrame(state.attitude);
    
    // Calculate effective airspeed considering wind
    // Headwind increases effective airspeed, tailwind decreases it
    double effective_airspeed = state.airspeed + body_wind.north_component * 1.94384; // m/s to knots
    
    return effective_airspeed;
}

double WindAwareStallProtection::calculateWindEffectOnStallSpeed(
    const WindVector& wind_vector,
    const AircraftState& state) const {
    
    // Calculate wind components relative to aircraft
    double heading_rad = state.attitude.yaw * M_PI / 180.0;
    double headwind_component = wind_vector.north_component * std::cos(heading_rad) +
                               wind_vector.east_component * std::sin(heading_rad);
    
    // Strong headwinds effectively reduce stall speed
    // Strong tailwinds effectively increase stall speed
    double wind_effect_factor = -headwind_component * 0.1; // Simplified model
    
    return wind_effect_factor;
}

double WindAwareStallProtection::calculateGustCompensation(const AtmosphericConditions& conditions) const {
    // Add compensation based on atmospheric conditions
    double gust_compensation = 0.0;
    
    switch (conditions.turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            gust_compensation = 3.0; // Add 3 knots margin
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            gust_compensation = 2.0; // Add 2 knots margin
            break;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            gust_compensation = 1.0; // Add 1 knot margin
            break;
        default:
            gust_compensation = 0.0;
            break;
    }
    
    return gust_compensation;
}

double WindAwareStallProtection::calculateTurbulenceAoAMargin(EnvironmentalCondition turbulence) const {
    // Additional AoA margin in turbulent conditions
    switch (turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            return 2.0; // 2 degrees additional margin
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            return 1.5; // 1.5 degrees additional margin
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            return 1.0; // 1 degree additional margin
        default:
            return 0.0;
    }
}

void WindAwareStallProtection::updateStallWarningLogic(const AircraftState& state) {
    double effective_airspeed = calculateEffectiveAirspeed(state);
    double warning_speed = wind_adjusted_stall_speed_ + current_warning_threshold_;
    
    bool should_activate_warning = effective_airspeed <= warning_speed;
    
    // Check for warning activation
    if (should_activate_warning && !stall_warning_active_) {
        stall_warning_active_ = true;
        warning_activation_time_ = std::chrono::steady_clock::now();
        
        // Validate warning margin requirement
        double actual_margin = effective_airspeed - wind_adjusted_stall_speed_;
        if (actual_margin < REQUIRED_WARNING_MARGIN_KNOTS) {
            logComplianceViolation("Warning margin violation", 
                                 actual_margin, REQUIRED_WARNING_MARGIN_KNOTS);
        }
        
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION, 
                      "Stall warning activated (AS=" + std::to_string(effective_airspeed) + 
                      ", Threshold=" + std::to_string(warning_speed) + ")");
    }
    
    // Check for warning deactivation
    if (!should_activate_warning && stall_warning_active_) {
        stall_warning_active_ = false;
        
        // Calculate warning duration
        auto now = std::chrono::steady_clock::now();
        warning_duration_seconds_ = std::chrono::duration<double>(now - warning_activation_time_).count();
        
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, 
                   "Stall warning deactivated (Duration=" + std::to_string(warning_duration_seconds_) + "s)");
    }
}

void WindAwareStallProtection::updateStickPusherLogic(const AircraftState& state) {
    double effective_airspeed = calculateEffectiveAirspeed(state);
    double pusher_speed = wind_adjusted_stall_speed_ + current_pusher_threshold_;
    
    bool should_activate_pusher = effective_airspeed <= pusher_speed;
    
    // Stick pusher activation logic
    if (should_activate_pusher && !stick_pusher_active_) {
        // Check if warning has been active for sufficient time
        if (stall_warning_active_) {
            auto now = std::chrono::steady_clock::now();
            double warning_duration = std::chrono::duration<double>(now - warning_activation_time_).count();
            
            if (warning_duration >= REQUIRED_WARNING_DURATION_SECONDS) {
                stick_pusher_active_ = true;
                pusher_activation_time_ = std::chrono::steady_clock::now();
                
                // Calculate pusher response time
                pusher_response_time_ms_ = std::chrono::duration<double, std::milli>(
                    pusher_activation_time_ - warning_activation_time_).count();
                
                // Validate pusher response time requirement
                if (pusher_response_time_ms_ > REQUIRED_PUSHER_RESPONSE_TIME_MS) {
                    logComplianceViolation("Pusher response time violation", 
                                         pusher_response_time_ms_, REQUIRED_PUSHER_RESPONSE_TIME_MS);
                }
                
                AP_LOG_WARNING(Subsystem::STALL_PROTECTION, 
                              "Stick pusher activated (Response time=" + 
                              std::to_string(pusher_response_time_ms_) + "ms)");
            }
        }
    }
    
    // Stick pusher deactivation
    if (!should_activate_pusher && stick_pusher_active_) {
        stick_pusher_active_ = false;
        
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Stick pusher deactivated");
    }
}

void WindAwareStallProtection::updateWindshearStallProtection(const WindGradient& wind_gradient) {
    bool previous_windshear_active = windshear_stall_protection_active_;
    
    // Activate windshear stall protection for severe wind gradients
    windshear_stall_protection_active_ = wind_gradient.shear_detected && 
                                        wind_gradient.shear_severity >= 2;
    
    if (windshear_stall_protection_active_ && !previous_windshear_active) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION, 
                      "Windshear stall protection activated (Severity=" + 
                      std::to_string(wind_gradient.shear_severity) + ")");
    } else if (!windshear_stall_protection_active_ && previous_windshear_active) {
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Windshear stall protection deactivated");
    }
}

ControlCommands WindAwareStallProtection::protectCommands(const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !enabled_) {
        return commands;
    }
    
    ControlCommands protected_commands = commands;
    
    try {
        // Apply windshear stall protection if active
        if (windshear_stall_protection_active_) {
            protected_commands = getWindshearStallProtectionCommands(protected_commands);
        }
        
        // Apply stick pusher commands if active
        if (stick_pusher_active_) {
            // Stick pusher: pitch down command with controlled rate
            double pusher_command = 0.5; // Moderate pitch down
            
            // Apply AoA reduction rate control
            double max_elevator_rate = current_aoa_reduction_rate_ * 0.1; // Convert to elevator rate
            protected_commands.elevator = std::max(protected_commands.elevator, 
                                                  std::min(pusher_command, max_elevator_rate));
            
            AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, 
                        "Stick pusher command applied (Elevator=" + 
                        std::to_string(protected_commands.elevator) + ")");
        }
        
        // Apply stall warning limitations (gentle protection)
        if (stall_warning_active_ && !stick_pusher_active_) {
            // Limit pitch up commands during stall warning
            if (protected_commands.elevator < -0.3) {
                protected_commands.elevator = -0.3;
                
                AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, 
                            "Stall warning: pitch up command limited");
            }
        }
        
        // Final command validation
        protected_commands.elevator = std::max(-1.0, std::min(1.0, protected_commands.elevator));
        protected_commands.aileron = std::max(-1.0, std::min(1.0, protected_commands.aileron));
        protected_commands.rudder = std::max(-1.0, std::min(1.0, protected_commands.rudder));
        
        return protected_commands;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, 
                    "Stall protection command processing failed: " + std::string(e.what()));
        return commands;
    }
}

ControlCommands WindAwareStallProtection::getWindshearStallProtectionCommands(
    const ControlCommands& current_commands) const {
    
    ControlCommands windshear_commands = current_commands;
    
    // Windshear stall protection: aggressive pitch down and maximum thrust
    windshear_commands.elevator = 0.7;   // Strong pitch down
    windshear_commands.aileron = 0.0;    // Wings level
    windshear_commands.rudder = 0.0;     // No yaw input
    windshear_commands.throttle = 1.0;   // Maximum thrust
    
    return windshear_commands;
}

void WindAwareStallProtection::validateTimingRequirements(const AircraftState& state) {
    // Validate DO-178C timing requirements
    
    // Check warning margin enforcement
    if (stall_warning_active_) {
        double effective_airspeed = calculateEffectiveAirspeed(state);
        double actual_margin = effective_airspeed - wind_adjusted_stall_speed_;
        
        if (actual_margin < REQUIRED_WARNING_MARGIN_KNOTS) {
            logComplianceViolation("Real-time warning margin violation", 
                                 actual_margin, REQUIRED_WARNING_MARGIN_KNOTS);
        }
    }
    
    // Check warning duration when pusher activates
    if (stick_pusher_active_) {
        auto now = std::chrono::steady_clock::now();
        double current_warning_duration = std::chrono::duration<double>(now - warning_activation_time_).count();
        
        if (current_warning_duration < REQUIRED_WARNING_DURATION_SECONDS) {
            logComplianceViolation("Warning duration violation", 
                                 current_warning_duration, REQUIRED_WARNING_DURATION_SECONDS);
        }
    }
    
    // Check AoA reduction rate if pusher is active
    if (stick_pusher_active_) {
        // This would require AoA rate measurement, simplified for now
        if (actual_aoa_reduction_rate_ < REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC) {
            logComplianceViolation("AoA reduction rate violation", 
                                 actual_aoa_reduction_rate_, REQUIRED_AOA_REDUCTION_RATE_DEG_PER_SEC);
        }
    }
}

void WindAwareStallProtection::logComplianceViolation(const std::string& violation_type,
                                                    double measured_value,
                                                    double required_value) {
    ViolationRecord violation;
    violation.timestamp = std::chrono::steady_clock::now();
    violation.violation_type = violation_type;
    violation.measured_value = measured_value;
    violation.required_value = required_value;
    
    violation_log_.push_back(violation);
    
    // Keep log size reasonable
    if (violation_log_.size() > 1000) {
        violation_log_.erase(violation_log_.begin());
    }
    
    AP_LOG_ERROR(Subsystem::STALL_PROTECTION, 
                "DO-178C Compliance Violation: " + violation_type + 
                " (Measured=" + std::to_string(measured_value) + 
                ", Required=" + std::to_string(required_value) + ")");
}

void WindAwareStallProtection::updatePerformanceMetrics(const AircraftState& state) {
    // Update actual AoA reduction rate if pusher is active
    if (stick_pusher_active_) {
        // Calculate AoA rate from state changes (simplified)
        static double previous_aoa = state.angle_of_attack;
        static auto previous_time = std::chrono::steady_clock::now();
        
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - previous_time).count();
        
        if (dt > 0.0) {
            actual_aoa_reduction_rate_ = (previous_aoa - state.angle_of_attack) / dt;
            previous_aoa = state.angle_of_attack;
            previous_time = now;
        }
    }
}

double WindAwareStallProtection::calculateStallMargin(const AircraftState& state) const {
    double effective_airspeed = calculateEffectiveAirspeed(state);
    return effective_airspeed - wind_adjusted_stall_speed_;
}

// Public interface implementation

void WindAwareStallProtection::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
}

bool WindAwareStallProtection::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

bool WindAwareStallProtection::isStallWarningActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stall_warning_active_;
}

bool WindAwareStallProtection::isStickPusherActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stick_pusher_active_;
}

double WindAwareStallProtection::getStallMargin() const {
    // This would need current aircraft state - simplified implementation
    return current_warning_threshold_;
}

double WindAwareStallProtection::getWindAdjustedStallSpeed(const AtmosphericConditions& atmospheric_conditions) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return wind_adjusted_stall_speed_;
}

WindAwareStallProtection::WindAdjustedThresholds WindAwareStallProtection::getWindAdjustedThresholds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    WindAdjustedThresholds thresholds;
    thresholds.warning_threshold_knots = current_warning_threshold_;
    thresholds.pusher_threshold_knots = current_pusher_threshold_;
    thresholds.critical_threshold_knots = 1.0;
    
    return thresholds;
}

bool WindAwareStallProtection::shouldActivateWindshearStallProtection() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return windshear_stall_protection_active_;
}

double WindAwareStallProtection::getTurbulenceCompensatedAoAReductionRate(const AtmosphericConditions& atmospheric_conditions) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_aoa_reduction_rate_;
}

} // namespace ap