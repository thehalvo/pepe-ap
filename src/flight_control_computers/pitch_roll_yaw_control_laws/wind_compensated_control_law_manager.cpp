#include "control_laws.h"
#include "wind_compensation.h"
#include "wind_estimation.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

/**
 * @brief Enhanced control law manager with integrated wind compensation
 * 
 * This class extends the basic ControlLawManager to include comprehensive
 * wind compensation capabilities. It integrates with the wind estimation
 * system to provide feed-forward and feedback wind compensation.
 * 
 * Features:
 * - Real-time wind estimation integration
 * - Feed-forward wind compensation
 * - Feedback tracking error compensation
 * - Turbulence attenuation
 * - Crosswind landing compensation
 * - Phase-specific wind compensation gains
 * 
 * DAL A allocation for flight-critical wind compensation
 */
class WindCompensatedControlLawManager : public ControlLawManager {
public:
    explicit WindCompensatedControlLawManager(const AircraftConfiguration& config);
    ~WindCompensatedControlLawManager() = default;

    /**
     * @brief Initialize wind compensation systems
     * @param wind_estimation Wind estimation system
     * @param wind_compensation Wind compensation system
     * @return Status code indicating success or failure
     */
    StatusCode initializeWindCompensation(
        std::shared_ptr<WindEstimationSystem> wind_estimation,
        std::shared_ptr<WindCompensationSystem> wind_compensation);

    /**
     * @brief Execute all control laws with wind compensation
     * @param state Current aircraft state
     * @param target_state Target aircraft state (for wind compensation)
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Wind-compensated control commands
     */
    ControlCommands executeAllWithWindCompensation(
        const AircraftState& state,
        const AircraftState& target_state,
        AutopilotMode mode,
        FlightPhase phase,
        double dt);

    /**
     * @brief Execute crosswind compensation for approach/landing
     * @param state Current aircraft state
     * @param runway_heading Runway heading in degrees
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Crosswind-compensated control commands
     */
    ControlCommands executeWithCrosswindCompensation(
        const AircraftState& state,
        Degrees runway_heading,
        AutopilotMode mode,
        FlightPhase phase,
        double dt);

    /**
     * @brief Get current wind compensation output
     * @return Current wind compensation
     */
    WindCompensationOutput getCurrentWindCompensation() const;

    /**
     * @brief Get current wind vector estimate
     * @return Current wind vector
     */
    WindVector getCurrentWindVector() const;

    /**
     * @brief Enable or disable wind compensation
     * @param enable Enable wind compensation
     */
    void setWindCompensationEnabled(bool enable);

    /**
     * @brief Check if wind compensation is enabled
     * @return True if wind compensation is enabled
     */
    bool isWindCompensationEnabled() const;

    /**
     * @brief Get wind compensation effectiveness
     * @return Effectiveness metric (0.0-1.0)
     */
    double getWindCompensationEffectiveness() const;

    /**
     * @brief Reset wind compensation systems
     */
    void resetWindCompensation();

    /**
     * @brief Update wind compensation configuration
     * @param config New wind compensation configuration
     */
    void updateWindCompensationConfig(const WindCompensationConfig& config);

private:
    // Wind systems
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    std::shared_ptr<WindCompensationSystem> wind_compensation_;
    
    // Wind compensation state
    bool wind_compensation_initialized_;
    bool wind_compensation_enabled_;
    WindCompensationOutput current_wind_compensation_;
    
    // Target state tracking for wind compensation
    AircraftState target_state_;
    
    // Performance metrics
    double wind_compensation_effectiveness_;
    std::vector<double> effectiveness_history_;
    
    // Helper methods
    AircraftState calculateTargetState(const AircraftState& current_state,
                                      AutopilotMode mode,
                                      FlightPhase phase) const;
    
    void updateWindCompensationMetrics(const AircraftState& state,
                                      const ControlCommands& base_commands,
                                      const ControlCommands& compensated_commands);
    
    ControlCommands blendWindCompensation(const ControlCommands& base_commands,
                                         const WindCompensationOutput& wind_compensation,
                                         FlightPhase phase) const;
    
    void validateWindCompensatedCommands(ControlCommands& commands,
                                        const AircraftState& state) const;
};

WindCompensatedControlLawManager::WindCompensatedControlLawManager(const AircraftConfiguration& config)
    : ControlLawManager(config),
      wind_compensation_initialized_(false),
      wind_compensation_enabled_(true),
      wind_compensation_effectiveness_(0.0) {
    
    // Initialize target state
    target_state_ = AircraftState{};
    
    // Initialize current wind compensation
    current_wind_compensation_.lateral_compensation = 0.0;
    current_wind_compensation_.vertical_compensation = 0.0;
    current_wind_compensation_.yaw_compensation = 0.0;
    current_wind_compensation_.compensation_active = false;
    
    // Reserve space for effectiveness history
    effectiveness_history_.reserve(1000);
}

StatusCode WindCompensatedControlLawManager::initializeWindCompensation(
    std::shared_ptr<WindEstimationSystem> wind_estimation,
    std::shared_ptr<WindCompensationSystem> wind_compensation) {
    
    if (!wind_estimation || !wind_compensation) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Invalid wind estimation or compensation system");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    try {
        wind_estimation_ = wind_estimation;
        wind_compensation_ = wind_compensation;
        
        // Initialize wind compensation system with wind estimation
        StatusCode status = wind_compensation_->initialize(wind_estimation_);
        if (status != StatusCode::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                        "Failed to initialize wind compensation system");
            return status;
        }
        
        wind_compensation_initialized_ = true;
        
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                   "Wind compensation integration initialized successfully");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Exception during wind compensation initialization: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

ControlCommands WindCompensatedControlLawManager::executeAllWithWindCompensation(
    const AircraftState& state,
    const AircraftState& target_state,
    AutopilotMode mode,
    FlightPhase phase,
    double dt) {
    
    // Execute base control laws first
    ControlCommands base_commands = executeAll(state, mode, phase, dt);
    
    // Return base commands if wind compensation is not available
    if (!wind_compensation_initialized_ || !wind_compensation_enabled_) {
        return base_commands;
    }
    
    try {
        // Calculate wind compensation
        WindCompensationOutput wind_comp = wind_compensation_->calculateCompensation(
            state, target_state, mode, phase, dt);
        
        // Apply wind compensation to base commands
        ControlCommands compensated_commands = wind_compensation_->applyCompensation(
            base_commands, wind_comp);
        
        // Additional blending based on flight phase
        compensated_commands = blendWindCompensation(base_commands, wind_comp, phase);
        
        // Validate final commands
        validateWindCompensatedCommands(compensated_commands, state);
        
        // Update performance metrics
        updateWindCompensationMetrics(state, base_commands, compensated_commands);
        
        // Store current compensation
        current_wind_compensation_ = wind_comp;
        target_state_ = target_state;
        
        return compensated_commands;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Wind compensation execution failed: " + std::string(e.what()));
        return base_commands; // Fallback to base commands
    }
}

ControlCommands WindCompensatedControlLawManager::executeWithCrosswindCompensation(
    const AircraftState& state,
    Degrees runway_heading,
    AutopilotMode mode,
    FlightPhase phase,
    double dt) {
    
    // Execute base control laws
    ControlCommands base_commands = executeAll(state, mode, phase, dt);
    
    // Return base commands if wind compensation is not available
    if (!wind_compensation_initialized_ || !wind_compensation_enabled_) {
        return base_commands;
    }
    
    try {
        // Calculate crosswind compensation
        WindCompensationOutput crosswind_comp = wind_compensation_->calculateCrosswindCompensation(
            state, runway_heading, phase);
        
        // Apply crosswind compensation
        ControlCommands compensated_commands = wind_compensation_->applyCompensation(
            base_commands, crosswind_comp);
        
        // Apply phase-specific blending for approach/landing
        compensated_commands = blendWindCompensation(base_commands, crosswind_comp, phase);
        
        // Validate commands
        validateWindCompensatedCommands(compensated_commands, state);
        
        // Store current compensation
        current_wind_compensation_ = crosswind_comp;
        
        return compensated_commands;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Crosswind compensation execution failed: " + std::string(e.what()));
        return base_commands;
    }
}

AircraftState WindCompensatedControlLawManager::calculateTargetState(
    const AircraftState& current_state,
    AutopilotMode mode,
    FlightPhase phase) const {
    
    AircraftState target = current_state;
    
    // Calculate target state based on autopilot mode
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            // Target altitude from pitch control law
            target.altitude = getPitchControlLaw().getTargetAltitude();
            target.attitude.pitch = 0.0; // Level flight
            break;
            
        case AutopilotMode::HEADING_HOLD:
            // Target heading from roll control law
            target.attitude.yaw = getRollControlLaw().getTargetHeading();
            target.attitude.roll = 0.0; // Wings level
            break;
            
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            // Target vertical speed from pitch control law
            target.vertical_speed = getPitchControlLaw().getTargetVerticalSpeed();
            target.attitude.pitch = (mode == AutopilotMode::CLIMB) ? 5.0 : -3.0;
            break;
            
        case AutopilotMode::APPROACH:
            // Approach targets based on ILS or GPS guidance
            target.attitude.pitch = -3.0; // Typical approach angle
            target.attitude.roll = 0.0;   // Wings level on final
            if (phase == FlightPhase::APPROACH) {
                target.airspeed = current_state.airspeed_reference; // Use Vref
            }
            break;
            
        case AutopilotMode::LANDING:
            // Landing phase targets
            target.attitude.pitch = 2.0;  // Slight nose up for flare
            target.attitude.roll = 0.0;   // Wings level
            target.vertical_speed = -300.0; // Controlled descent rate
            break;
            
        case AutopilotMode::GO_AROUND:
            // Go-around targets
            target.attitude.pitch = 10.0; // Climb attitude
            target.attitude.roll = 0.0;   // Wings level
            target.vertical_speed = 2000.0; // Positive climb rate
            break;
            
        default:
            // Default to current state
            break;
    }
    
    return target;
}

ControlCommands WindCompensatedControlLawManager::blendWindCompensation(
    const ControlCommands& base_commands,
    const WindCompensationOutput& wind_compensation,
    FlightPhase phase) const {
    
    ControlCommands blended_commands = base_commands;
    
    // Phase-specific blending factors
    double blend_factor = 1.0;
    
    switch (phase) {
        case FlightPhase::TAKEOFF_ROLL:
            blend_factor = 0.8; // Strong compensation for runway control
            break;
        case FlightPhase::INITIAL_CLIMB:
            blend_factor = 0.9; // High compensation for climb performance
            break;
        case FlightPhase::CLIMB:
        case FlightPhase::CRUISE:
            blend_factor = 1.0; // Full compensation for efficiency
            break;
        case FlightPhase::DESCENT:
            blend_factor = 0.9; // High compensation for path control
            break;
        case FlightPhase::APPROACH:
            blend_factor = 1.0; // Full compensation for precision
            break;
        case FlightPhase::LANDING:
            blend_factor = 1.2; // Enhanced compensation for landing
            break;
        default:
            blend_factor = 1.0;
            break;
    }
    
    // Apply blended wind compensation
    if (wind_compensation.compensation_active) {
        blended_commands.aileron = base_commands.aileron + 
            (wind_compensation.lateral_compensation + wind_compensation.roll_compensation) * blend_factor;
        blended_commands.elevator = base_commands.elevator + 
            (wind_compensation.vertical_compensation + wind_compensation.pitch_compensation) * blend_factor;
        blended_commands.rudder = base_commands.rudder + 
            wind_compensation.yaw_compensation * blend_factor;
        
        // Apply final limits
        blended_commands.aileron = std::max(-1.0, std::min(1.0, blended_commands.aileron));
        blended_commands.elevator = std::max(-1.0, std::min(1.0, blended_commands.elevator));
        blended_commands.rudder = std::max(-1.0, std::min(1.0, blended_commands.rudder));
    }
    
    return blended_commands;
}

void WindCompensatedControlLawManager::validateWindCompensatedCommands(
    ControlCommands& commands,
    const AircraftState& state) const {
    
    // First apply base validation
    commands = validateCommands(commands, state);
    
    // Additional wind compensation specific validation
    
    // Check for excessive wind compensation in turbulence
    if (wind_estimation_) {
        AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
        
        if (conditions.turbulence == EnvironmentalCondition::SEVERE_TURBULENCE) {
            // Limit compensation magnitude in severe turbulence
            double compensation_limit = 0.3; // 30% of full deflection
            
            if (std::abs(commands.aileron) > compensation_limit) {
                commands.aileron = std::copysign(compensation_limit, commands.aileron);
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                              "Limiting aileron wind compensation due to severe turbulence");
            }
            
            if (std::abs(commands.elevator) > compensation_limit) {
                commands.elevator = std::copysign(compensation_limit, commands.elevator);
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                              "Limiting elevator wind compensation due to severe turbulence");
            }
            
            if (std::abs(commands.rudder) > compensation_limit) {
                commands.rudder = std::copysign(compensation_limit, commands.rudder);
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                              "Limiting rudder wind compensation due to severe turbulence");
            }
        }
    }
    
    // Check for wind compensation conflicts with envelope protection
    if (fep_) {
        // If envelope protection is active, reduce wind compensation
        // This would require coordination with the FEP system
        // For now, we trust that the FEP will override if necessary
    }
    
    // Log significant wind compensation
    double total_compensation = std::sqrt(
        current_wind_compensation_.lateral_compensation * current_wind_compensation_.lateral_compensation +
        current_wind_compensation_.vertical_compensation * current_wind_compensation_.vertical_compensation +
        current_wind_compensation_.yaw_compensation * current_wind_compensation_.yaw_compensation);
    
    if (total_compensation > 0.2) {
        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, 
                    "Significant wind compensation applied: " + std::to_string(total_compensation));
    }
}

void WindCompensatedControlLawManager::updateWindCompensationMetrics(
    const AircraftState& state,
    const ControlCommands& base_commands,
    const ControlCommands& compensated_commands) {
    
    // Calculate compensation effectiveness based on command differences
    double lateral_diff = std::abs(compensated_commands.aileron - base_commands.aileron);
    double vertical_diff = std::abs(compensated_commands.elevator - base_commands.elevator);
    double yaw_diff = std::abs(compensated_commands.rudder - base_commands.rudder);
    
    double total_compensation_applied = lateral_diff + vertical_diff + yaw_diff;
    
    // Effectiveness is inverse of compensation magnitude (less compensation = more effective)
    double effectiveness = 1.0 / (1.0 + total_compensation_applied * 10.0);
    
    effectiveness_history_.push_back(effectiveness);
    
    // Keep only recent history
    if (effectiveness_history_.size() > 100) {
        effectiveness_history_.erase(effectiveness_history_.begin());
    }
    
    // Calculate average effectiveness
    if (!effectiveness_history_.empty()) {
        wind_compensation_effectiveness_ = std::accumulate(effectiveness_history_.begin(),
                                                          effectiveness_history_.end(), 0.0) / 
                                          effectiveness_history_.size();
    }
}

// Public interface methods

WindCompensationOutput WindCompensatedControlLawManager::getCurrentWindCompensation() const {
    return current_wind_compensation_;
}

WindVector WindCompensatedControlLawManager::getCurrentWindVector() const {
    if (wind_estimation_) {
        return wind_estimation_->getCurrentWindVector();
    }
    return WindVector{};
}

void WindCompensatedControlLawManager::setWindCompensationEnabled(bool enable) {
    wind_compensation_enabled_ = enable;
    if (wind_compensation_) {
        wind_compensation_->setCompensationEnabled(enable);
    }
}

bool WindCompensatedControlLawManager::isWindCompensationEnabled() const {
    return wind_compensation_enabled_ && wind_compensation_initialized_;
}

double WindCompensatedControlLawManager::getWindCompensationEffectiveness() const {
    return wind_compensation_effectiveness_;
}

void WindCompensatedControlLawManager::resetWindCompensation() {
    if (wind_compensation_) {
        wind_compensation_->reset();
    }
    if (wind_estimation_) {
        wind_estimation_->reset();
    }
    
    current_wind_compensation_.lateral_compensation = 0.0;
    current_wind_compensation_.vertical_compensation = 0.0;
    current_wind_compensation_.yaw_compensation = 0.0;
    current_wind_compensation_.compensation_active = false;
    
    wind_compensation_effectiveness_ = 0.0;
    effectiveness_history_.clear();
}

void WindCompensatedControlLawManager::updateWindCompensationConfig(const WindCompensationConfig& config) {
    if (wind_compensation_) {
        wind_compensation_->updateConfiguration(config);
    }
}

} // namespace ap