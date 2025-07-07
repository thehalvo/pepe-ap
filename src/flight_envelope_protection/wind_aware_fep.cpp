#include "flight_envelope_protection.h"
#include "wind_estimation.h"
#include "wind_compensation.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>

namespace ap {

/**
 * @brief Wind-aware flight envelope protection system
 * 
 * This enhanced FEP system integrates wind estimation and compensation
 * to provide more accurate envelope protection in windy conditions.
 * 
 * Features:
 * - Wind-adjusted speed limits (account for gusts and shear)
 * - Turbulence-aware envelope margins
 * - Windshear escape guidance integration
 * - Dynamic limit adjustment based on atmospheric conditions
 * 
 * DAL A allocation for safety-critical envelope protection
 */
class WindAwareFlightEnvelopeProtection : public FlightEnvelopeProtection {
public:
    explicit WindAwareFlightEnvelopeProtection(const AircraftConfiguration& config);
    ~WindAwareFlightEnvelopeProtection() override = default;

    /**
     * @brief Initialize wind-aware FEP with wind systems
     * @param wind_estimation Wind estimation system
     * @return Status code indicating success or failure
     */
    StatusCode initializeWithWindSystems(std::shared_ptr<WindEstimationSystem> wind_estimation);

    // FlightEnvelopeProtection interface
    StatusCode initialize() override;
    StatusCode update(const AircraftState& state) override;
    ControlCommands protectCommands(const ControlCommands& commands) override;
    void setEnabled(bool enabled) override;
    bool isEnabled() const override;
    std::vector<EnvelopeLimit> getCurrentLimits() const override;
    bool isApproachingLimit(LimitType type) const override;
    bool isExceedingLimit(LimitType type) const override;

    /**
     * @brief Get wind-adjusted speed limits
     * @return Adjusted speed limits considering wind conditions
     */
    std::pair<double, double> getWindAdjustedSpeedLimits() const;

    /**
     * @brief Get turbulence compensation factors
     * @return Compensation factors for different protection actions
     */
    struct TurbulenceCompensationFactors {
        double limit_margin_factor = 1.0;    // Increase limit margins in turbulence
        double response_gain_factor = 1.0;    // Adjust protection response gains
        double filter_bandwidth_factor = 1.0; // Adjust filter bandwidth
    };
    TurbulenceCompensationFactors getTurbulenceCompensationFactors() const;

    /**
     * @brief Check for windshear condition and provide escape guidance
     * @return True if windshear escape mode should be activated
     */
    bool shouldActivateWindshearEscape() const;

    /**
     * @brief Get windshear escape commands
     * @param current_commands Current control commands
     * @return Modified commands for windshear escape
     */
    ControlCommands getWindshearEscapeCommands(const ControlCommands& current_commands) const;

private:
    // Configuration and state
    AircraftConfiguration aircraft_config_;
    bool enabled_;
    bool initialized_;
    bool wind_systems_available_;
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    mutable std::mutex mutex_;
    
    // Current envelope limits
    std::vector<EnvelopeLimit> current_limits_;
    
    // Wind-adjusted parameters
    double wind_adjusted_min_speed_;
    double wind_adjusted_max_speed_;
    double turbulence_margin_factor_;
    double gust_margin_factor_;
    
    // Windshear protection
    bool windshear_escape_active_;
    TimePoint windshear_escape_activation_time_;
    
    // Timing and performance
    TimePoint last_update_time_;
    Milliseconds update_interval_ms_;
    
    // Helper methods
    void calculateWindAdjustedLimits(const AircraftState& state);
    void updateTurbulenceCompensation(const AtmosphericConditions& conditions);
    void updateWindshearProtection(const WindGradient& wind_gradient);
    
    ControlCommands applyWindAdjustedProtection(const ControlCommands& commands,
                                               const AircraftState& state);
    
    ControlCommands applyTurbulenceProtection(const ControlCommands& commands,
                                             const AtmosphericConditions& conditions);
    
    double calculateGustMargin(const WindVector& wind_vector) const;
    double calculateTurbulenceMargin(EnvironmentalCondition turbulence) const;
    
    bool checkWindAdjustedSpeedLimits(const AircraftState& state);
    bool checkWindAdjustedAngleOfAttackLimits(const AircraftState& state);
    
    void logWindEnvelopeEvent(const std::string& event, const AircraftState& state) const;
};

WindAwareFlightEnvelopeProtection::WindAwareFlightEnvelopeProtection(const AircraftConfiguration& config)
    : aircraft_config_(config),
      enabled_(true),
      initialized_(false),
      wind_systems_available_(false),
      wind_adjusted_min_speed_(config.stall_speed),
      wind_adjusted_max_speed_(config.max_speed),
      turbulence_margin_factor_(1.0),
      gust_margin_factor_(1.0),
      windshear_escape_active_(false),
      last_update_time_(std::chrono::steady_clock::now()),
      update_interval_ms_(20) { // 50Hz update rate
    
    // Initialize envelope limits
    current_limits_.reserve(9);
    
    // Initialize speed limits
    current_limits_.push_back({
        .type = LimitType::MIN_SPEED,
        .soft_limit = config.stall_speed * 1.2,
        .hard_limit = config.stall_speed * 1.1,
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Minimum Airspeed"
    });
    
    current_limits_.push_back({
        .type = LimitType::MAX_SPEED,
        .soft_limit = config.max_speed * 0.95,
        .hard_limit = config.max_speed,
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Airspeed (VMO)"
    });
    
    // Initialize angle of attack limits
    current_limits_.push_back({
        .type = LimitType::MAX_AOA,
        .soft_limit = config.critical_aoa * 0.9,
        .hard_limit = config.critical_aoa,
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Angle of Attack"
    });
    
    current_limits_.push_back({
        .type = LimitType::MIN_AOA,
        .soft_limit = -5.0,  // Typical minimum AoA
        .hard_limit = -8.0,  // Hard minimum AoA
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Minimum Angle of Attack"
    });
    
    // Initialize attitude limits
    current_limits_.push_back({
        .type = LimitType::MAX_BANK_ANGLE,
        .soft_limit = 60.0,  // Soft bank limit
        .hard_limit = 65.0,  // Hard bank limit
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Bank Angle"
    });
    
    current_limits_.push_back({
        .type = LimitType::MAX_PITCH_UP,
        .soft_limit = 20.0,  // Soft pitch up limit
        .hard_limit = 25.0,  // Hard pitch up limit
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Pitch Up"
    });
    
    current_limits_.push_back({
        .type = LimitType::MAX_PITCH_DOWN,
        .soft_limit = -15.0, // Soft pitch down limit
        .hard_limit = -20.0, // Hard pitch down limit
        .current_value = 0.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Pitch Down"
    });
    
    // Initialize load factor limits
    current_limits_.push_back({
        .type = LimitType::MAX_LOAD_FACTOR,
        .soft_limit = 2.3,   // Soft positive g limit
        .hard_limit = 2.5,   // Hard positive g limit
        .current_value = 1.0,
        .approaching = false,
        .exceeding = false,
        .name = "Maximum Load Factor"
    });
    
    current_limits_.push_back({
        .type = LimitType::MIN_LOAD_FACTOR,
        .soft_limit = -0.5,  // Soft negative g limit
        .hard_limit = -1.0,  // Hard negative g limit
        .current_value = 1.0,
        .approaching = false,
        .exceeding = false,
        .name = "Minimum Load Factor"
    });
}

StatusCode WindAwareFlightEnvelopeProtection::initializeWithWindSystems(
    std::shared_ptr<WindEstimationSystem> wind_estimation) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (wind_estimation) {
        wind_estimation_ = wind_estimation;
        wind_systems_available_ = true;
        
        AP_LOG_INFO(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                   "Wind-aware FEP initialized with wind systems");
    } else {
        wind_systems_available_ = false;
        AP_LOG_WARNING(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                      "Wind systems not available, using standard FEP");
    }
    
    return initialize();
}

StatusCode WindAwareFlightEnvelopeProtection::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Reset all state
        windshear_escape_active_ = false;
        turbulence_margin_factor_ = 1.0;
        gust_margin_factor_ = 1.0;
        
        // Initialize timing
        last_update_time_ = std::chrono::steady_clock::now();
        
        initialized_ = true;
        
        AP_LOG_INFO(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                   "Wind-aware Flight Envelope Protection initialized");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                    "Failed to initialize wind-aware FEP: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

StatusCode WindAwareFlightEnvelopeProtection::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !enabled_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Check timing constraints (DO-178C requirement: 200ms response time)
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_time_);
    
    if (elapsed < std::chrono::milliseconds(update_interval_ms_)) {
        return StatusCode::SUCCESS; // Skip update if too frequent
    }
    
    try {
        // Update wind-adjusted limits if wind systems are available
        if (wind_systems_available_ && wind_estimation_) {
            calculateWindAdjustedLimits(state);
            
            // Get atmospheric conditions for turbulence compensation
            AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
            updateTurbulenceCompensation(conditions);
            
            // Check for windshear conditions
            WindGradient wind_gradient = wind_estimation_->getWindGradient();
            updateWindshearProtection(wind_gradient);
        }
        
        // Update current values in limits
        for (auto& limit : current_limits_) {
            switch (limit.type) {
                case LimitType::MIN_SPEED:
                case LimitType::MAX_SPEED:
                    limit.current_value = state.airspeed;
                    break;
                case LimitType::MAX_AOA:
                case LimitType::MIN_AOA:
                    limit.current_value = state.angle_of_attack;
                    break;
                case LimitType::MAX_BANK_ANGLE:
                    limit.current_value = std::abs(state.attitude.roll);
                    break;
                case LimitType::MAX_PITCH_UP:
                    limit.current_value = state.attitude.pitch;
                    break;
                case LimitType::MAX_PITCH_DOWN:
                    limit.current_value = state.attitude.pitch;
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                case LimitType::MIN_LOAD_FACTOR:
                    limit.current_value = state.nz;
                    break;
            }
            
            // Update approaching and exceeding flags
            if (limit.type == LimitType::MIN_SPEED || limit.type == LimitType::MIN_LOAD_FACTOR || 
                limit.type == LimitType::MAX_PITCH_DOWN || limit.type == LimitType::MIN_AOA) {
                // For minimum limits
                limit.approaching = limit.current_value <= limit.soft_limit && limit.current_value > limit.hard_limit;
                limit.exceeding = limit.current_value <= limit.hard_limit;
            } else {
                // For maximum limits
                limit.approaching = limit.current_value >= limit.soft_limit && limit.current_value < limit.hard_limit;
                limit.exceeding = limit.current_value >= limit.hard_limit;
            }
        }
        
        // Check wind-specific envelope violations
        if (wind_systems_available_) {
            checkWindAdjustedSpeedLimits(state);
            checkWindAdjustedAngleOfAttackLimits(state);
        }
        
        last_update_time_ = now;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                    "Wind-aware FEP update failed: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

ControlCommands WindAwareFlightEnvelopeProtection::protectCommands(const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !enabled_) {
        return commands;
    }
    
    ControlCommands protected_commands = commands;
    
    try {
        // Apply windshear escape commands if active
        if (windshear_escape_active_) {
            protected_commands = getWindshearEscapeCommands(protected_commands);
            logWindEnvelopeEvent("Windshear escape commands applied", AircraftState{});
        }
        
        // Apply wind-adjusted envelope protection
        if (wind_systems_available_ && wind_estimation_) {
            // Get current atmospheric conditions
            AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
            
            // Apply wind-adjusted protection
            protected_commands = applyWindAdjustedProtection(protected_commands, AircraftState{});
            
            // Apply turbulence-specific protection
            protected_commands = applyTurbulenceProtection(protected_commands, conditions);
        }
        
        // Apply standard envelope protection limits
        for (const auto& limit : current_limits_) {
            if (limit.exceeding) {
                switch (limit.type) {
                    case LimitType::MAX_SPEED:
                        // Pitch up to reduce speed
                        protected_commands.elevator = std::min(protected_commands.elevator, -0.5);
                        logWindEnvelopeEvent("Overspeed protection: pitch up command", AircraftState{});
                        break;
                        
                    case LimitType::MIN_SPEED:
                        // Pitch down to increase speed
                        protected_commands.elevator = std::max(protected_commands.elevator, 0.3);
                        logWindEnvelopeEvent("Underspeed protection: pitch down command", AircraftState{});
                        break;
                        
                    case LimitType::MAX_AOA:
                        // Strong pitch down to reduce AoA
                        protected_commands.elevator = std::max(protected_commands.elevator, 0.5);
                        logWindEnvelopeEvent("Max AoA protection: pitch down command", AircraftState{});
                        break;
                        
                    case LimitType::MAX_BANK_ANGLE:
                        // Reduce bank angle
                        if (protected_commands.aileron > 0) {
                            protected_commands.aileron = std::min(protected_commands.aileron, 0.3);
                        } else {
                            protected_commands.aileron = std::max(protected_commands.aileron, -0.3);
                        }
                        logWindEnvelopeEvent("Max bank protection: reduce aileron", AircraftState{});
                        break;
                        
                    case LimitType::MAX_LOAD_FACTOR:
                        // Reduce load factor by limiting pitch up
                        protected_commands.elevator = std::max(protected_commands.elevator, 0.0);
                        logWindEnvelopeEvent("Max g protection: limit pitch up", AircraftState{});
                        break;
                        
                    default:
                        break;
                }
            }
        }
        
        // Final command validation
        protected_commands.elevator = std::max(-1.0, std::min(1.0, protected_commands.elevator));
        protected_commands.aileron = std::max(-1.0, std::min(1.0, protected_commands.aileron));
        protected_commands.rudder = std::max(-1.0, std::min(1.0, protected_commands.rudder));
        
        return protected_commands;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                    "Command protection failed: " + std::string(e.what()));
        return commands; // Return original commands on error
    }
}

void WindAwareFlightEnvelopeProtection::calculateWindAdjustedLimits(const AircraftState& state) {
    if (!wind_estimation_) {
        return;
    }
    
    // Get current wind conditions
    WindVector wind_vector = wind_estimation_->getCurrentWindVector();
    AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
    
    // Calculate gust margin based on wind variability
    gust_margin_factor_ = calculateGustMargin(wind_vector);
    
    // Calculate turbulence margin
    turbulence_margin_factor_ = calculateTurbulenceMargin(conditions.turbulence);
    
    // Adjust speed limits
    double base_min_speed = aircraft_config_.stall_speed;
    double base_max_speed = aircraft_config_.max_speed;
    
    // Increase minimum speed in gusty/turbulent conditions
    wind_adjusted_min_speed_ = base_min_speed * (1.0 + gust_margin_factor_ * 0.1 + turbulence_margin_factor_ * 0.05);
    
    // Decrease maximum speed in severe turbulence to maintain control margin
    wind_adjusted_max_speed_ = base_max_speed * (1.0 - turbulence_margin_factor_ * 0.05);
    
    // Update limits in the current_limits_ vector
    for (auto& limit : current_limits_) {
        if (limit.type == LimitType::MIN_SPEED) {
            limit.soft_limit = wind_adjusted_min_speed_ * 1.1;
            limit.hard_limit = wind_adjusted_min_speed_;
        } else if (limit.type == LimitType::MAX_SPEED) {
            limit.soft_limit = wind_adjusted_max_speed_ * 0.95;
            limit.hard_limit = wind_adjusted_max_speed_;
        }
    }
}

double WindAwareFlightEnvelopeProtection::calculateGustMargin(const WindVector& wind_vector) const {
    // Calculate gust margin based on wind magnitude and confidence
    double wind_magnitude = wind_vector.magnitude;
    double wind_confidence = wind_vector.confidence;
    
    // Higher wind speed and lower confidence = larger margin
    double magnitude_factor = std::min(wind_magnitude / 20.0, 1.0); // Normalize to 20 m/s
    double confidence_factor = 1.0 - wind_confidence;
    
    return magnitude_factor * 0.5 + confidence_factor * 0.3;
}

double WindAwareFlightEnvelopeProtection::calculateTurbulenceMargin(EnvironmentalCondition turbulence) const {
    switch (turbulence) {
        case EnvironmentalCondition::CALM:
            return 0.0;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            return 0.1;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            return 0.3;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            return 0.5;
        default:
            return 0.2;
    }
}

void WindAwareFlightEnvelopeProtection::updateTurbulenceCompensation(const AtmosphericConditions& conditions) {
    // Adjust protection responsiveness based on turbulence
    // More aggressive protection in turbulent conditions
    
    switch (conditions.turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            // Increase margins and response gains in severe turbulence
            for (auto& limit : current_limits_) {
                if (limit.type == LimitType::MAX_AOA) {
                    limit.soft_limit *= 0.9; // Reduce soft limit
                }
            }
            break;
            
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            // Moderate adjustments
            for (auto& limit : current_limits_) {
                if (limit.type == LimitType::MAX_AOA) {
                    limit.soft_limit *= 0.95;
                }
            }
            break;
            
        default:
            // No adjustment for calm or light turbulence
            break;
    }
}

void WindAwareFlightEnvelopeProtection::updateWindshearProtection(const WindGradient& wind_gradient) {
    // Check for windshear conditions
    bool previous_windshear_active = windshear_escape_active_;
    
    windshear_escape_active_ = wind_gradient.shear_detected && wind_gradient.shear_severity >= 2;
    
    if (windshear_escape_active_ && !previous_windshear_active) {
        windshear_escape_activation_time_ = std::chrono::steady_clock::now();
        logWindEnvelopeEvent("Windshear escape mode activated", AircraftState{});
    } else if (!windshear_escape_active_ && previous_windshear_active) {
        logWindEnvelopeEvent("Windshear escape mode deactivated", AircraftState{});
    }
}

ControlCommands WindAwareFlightEnvelopeProtection::getWindshearEscapeCommands(
    const ControlCommands& current_commands) const {
    
    ControlCommands escape_commands = current_commands;
    
    // Windshear escape strategy: Maximum climb performance
    escape_commands.elevator = -0.8;  // Aggressive pitch up
    escape_commands.aileron = 0.0;    // Wings level
    escape_commands.rudder = 0.0;     // No yaw input
    escape_commands.throttle = 1.0;   // Maximum thrust
    
    return escape_commands;
}

ControlCommands WindAwareFlightEnvelopeProtection::applyWindAdjustedProtection(
    const ControlCommands& commands,
    const AircraftState& state) {
    
    ControlCommands adjusted_commands = commands;
    
    // Apply wind-specific protection logic
    if (wind_estimation_) {
        WindVector wind_vector = wind_estimation_->getCurrentWindVector();
        
        // Adjust control sensitivity based on wind conditions
        double wind_factor = std::min(wind_vector.magnitude / 15.0, 1.0); // Normalize to 15 m/s
        double sensitivity_reduction = 1.0 - wind_factor * 0.2; // Reduce sensitivity up to 20%
        
        adjusted_commands.elevator *= sensitivity_reduction;
        adjusted_commands.aileron *= sensitivity_reduction;
        adjusted_commands.rudder *= sensitivity_reduction;
    }
    
    return adjusted_commands;
}

ControlCommands WindAwareFlightEnvelopeProtection::applyTurbulenceProtection(
    const ControlCommands& commands,
    const AtmosphericConditions& conditions) {
    
    ControlCommands turbulence_commands = commands;
    
    // Apply turbulence-specific filtering and limiting
    switch (conditions.turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            // Limit control deflections to prevent over-control
            turbulence_commands.elevator = std::max(-0.7, std::min(0.7, turbulence_commands.elevator));
            turbulence_commands.aileron = std::max(-0.7, std::min(0.7, turbulence_commands.aileron));
            turbulence_commands.rudder = std::max(-0.5, std::min(0.5, turbulence_commands.rudder));
            break;
            
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            // Moderate limiting
            turbulence_commands.elevator = std::max(-0.8, std::min(0.8, turbulence_commands.elevator));
            turbulence_commands.aileron = std::max(-0.8, std::min(0.8, turbulence_commands.aileron));
            turbulence_commands.rudder = std::max(-0.7, std::min(0.7, turbulence_commands.rudder));
            break;
            
        default:
            // No limiting for calm or light turbulence
            break;
    }
    
    return turbulence_commands;
}

bool WindAwareFlightEnvelopeProtection::checkWindAdjustedSpeedLimits(const AircraftState& state) {
    bool violation_detected = false;
    
    if (state.airspeed < wind_adjusted_min_speed_) {
        logWindEnvelopeEvent("Wind-adjusted minimum speed violation", state);
        violation_detected = true;
    }
    
    if (state.airspeed > wind_adjusted_max_speed_) {
        logWindEnvelopeEvent("Wind-adjusted maximum speed violation", state);
        violation_detected = true;
    }
    
    return violation_detected;
}

bool WindAwareFlightEnvelopeProtection::checkWindAdjustedAngleOfAttackLimits(const AircraftState& state) {
    // Adjust AoA limits based on wind conditions
    if (!wind_estimation_) {
        return false;
    }
    
    WindVector wind_vector = wind_estimation_->getCurrentWindVector();
    
    // In strong headwinds, effective AoA is higher
    // In tailwinds, effective AoA is lower
    double wind_body_x = wind_vector.north_component * std::cos(state.attitude.yaw * M_PI / 180.0) +
                         wind_vector.east_component * std::sin(state.attitude.yaw * M_PI / 180.0);
    
    double aoa_adjustment = wind_body_x * 0.1; // Simplified adjustment
    double effective_aoa = state.angle_of_attack + aoa_adjustment;
    
    bool violation_detected = false;
    
    if (effective_aoa > aircraft_config_.critical_aoa * 0.9) {
        logWindEnvelopeEvent("Wind-adjusted maximum AoA approaching", state);
        violation_detected = true;
    }
    
    return violation_detected;
}

void WindAwareFlightEnvelopeProtection::logWindEnvelopeEvent(
    const std::string& event,
    const AircraftState& state) const {
    
    AP_LOG_WARNING(Subsystem::FLIGHT_ENVELOPE_PROTECTION, 
                  "Wind-aware FEP: " + event + 
                  " (AS=" + std::to_string(state.airspeed) + 
                  ", AoA=" + std::to_string(state.angle_of_attack) + ")");
}

// Public interface implementation

void WindAwareFlightEnvelopeProtection::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
}

bool WindAwareFlightEnvelopeProtection::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

std::vector<EnvelopeLimit> WindAwareFlightEnvelopeProtection::getCurrentLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_limits_;
}

bool WindAwareFlightEnvelopeProtection::isApproachingLimit(LimitType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& limit : current_limits_) {
        if (limit.type == type) {
            return limit.approaching;
        }
    }
    return false;
}

bool WindAwareFlightEnvelopeProtection::isExceedingLimit(LimitType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& limit : current_limits_) {
        if (limit.type == type) {
            return limit.exceeding;
        }
    }
    return false;
}

std::pair<double, double> WindAwareFlightEnvelopeProtection::getWindAdjustedSpeedLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::make_pair(wind_adjusted_min_speed_, wind_adjusted_max_speed_);
}

WindAwareFlightEnvelopeProtection::TurbulenceCompensationFactors 
WindAwareFlightEnvelopeProtection::getTurbulenceCompensationFactors() const {
    TurbulenceCompensationFactors factors;
    
    if (wind_estimation_) {
        AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
        
        switch (conditions.turbulence) {
            case EnvironmentalCondition::SEVERE_TURBULENCE:
                factors.limit_margin_factor = 1.3;
                factors.response_gain_factor = 1.5;
                factors.filter_bandwidth_factor = 0.7;
                break;
            case EnvironmentalCondition::MODERATE_TURBULENCE:
                factors.limit_margin_factor = 1.15;
                factors.response_gain_factor = 1.2;
                factors.filter_bandwidth_factor = 0.85;
                break;
            case EnvironmentalCondition::LIGHT_TURBULENCE:
                factors.limit_margin_factor = 1.05;
                factors.response_gain_factor = 1.1;
                factors.filter_bandwidth_factor = 0.95;
                break;
            default:
                factors.limit_margin_factor = 1.0;
                factors.response_gain_factor = 1.0;
                factors.filter_bandwidth_factor = 1.0;
                break;
        }
    }
    
    return factors;
}

bool WindAwareFlightEnvelopeProtection::shouldActivateWindshearEscape() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return windshear_escape_active_;
}

} // namespace ap