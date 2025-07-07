#ifndef WIND_COMPENSATION_H
#define WIND_COMPENSATION_H

#include "ap_types.h"
#include "wind_estimation.h"
#include <memory>

namespace ap {

/**
 * @brief Wind compensation parameters for different flight phases
 */
struct WindCompensationGains {
    double lateral_gain = 1.0;        // Lateral wind compensation gain
    double vertical_gain = 1.0;       // Vertical wind compensation gain
    double yaw_gain = 1.0;            // Yaw wind compensation gain
    double feed_forward_gain = 0.8;   // Feed-forward wind compensation gain
    double feedback_gain = 0.2;       // Feedback wind compensation gain
    double turbulence_attenuation = 0.5; // Turbulence attenuation factor
};

/**
 * @brief Wind compensation configuration
 */
struct WindCompensationConfig {
    double max_compensation_angle = 15.0;     // Maximum compensation angle in degrees
    double max_compensation_rate = 5.0;       // Maximum compensation rate in deg/s
    double min_wind_speed = 2.0;              // Minimum wind speed for compensation (m/s)
    double turbulence_threshold = 0.1;        // Turbulence threshold for attenuation
    double update_rate_hz = 50.0;             // Update rate in Hz
    bool enable_feed_forward = true;          // Enable feed-forward compensation
    bool enable_feedback = true;              // Enable feedback compensation
    bool enable_turbulence_attenuation = true; // Enable turbulence attenuation
    
    // Phase-specific gains
    std::array<WindCompensationGains, 8> phase_gains;
};

/**
 * @brief Wind compensation outputs
 */
struct WindCompensationOutput {
    double lateral_compensation = 0.0;    // Lateral compensation command
    double vertical_compensation = 0.0;   // Vertical compensation command
    double yaw_compensation = 0.0;        // Yaw compensation command
    double pitch_compensation = 0.0;      // Pitch compensation command
    double roll_compensation = 0.0;       // Roll compensation command
    bool compensation_active = false;     // Compensation is active
    double compensation_magnitude = 0.0;  // Total compensation magnitude
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Wind compensation system for flight control computers
 * 
 * This system provides real-time wind compensation for autopilot control laws.
 * It integrates with the wind estimation system to provide feed-forward and
 * feedback compensation for wind disturbances.
 * 
 * Features:
 * - Feed-forward compensation based on wind estimation
 * - Feedback compensation based on tracking errors
 * - Turbulence attenuation to prevent over-compensation
 * - Phase-specific compensation gains
 * - Integration with flight envelope protection
 * 
 * DAL B allocation for wind compensation affecting flight control performance
 */
class WindCompensationSystem {
public:
    explicit WindCompensationSystem(const WindCompensationConfig& config);
    ~WindCompensationSystem();

    /**
     * @brief Initialize the wind compensation system
     * @param wind_estimation Wind estimation system interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize(std::shared_ptr<WindEstimationSystem> wind_estimation);

    /**
     * @brief Calculate wind compensation commands
     * @param aircraft_state Current aircraft state
     * @param target_state Target aircraft state
     * @param current_mode Current autopilot mode
     * @param current_phase Current flight phase
     * @param dt Time step in seconds
     * @return Wind compensation output
     */
    WindCompensationOutput calculateCompensation(
        const AircraftState& aircraft_state,
        const AircraftState& target_state,
        AutopilotMode current_mode,
        FlightPhase current_phase,
        double dt);

    /**
     * @brief Apply wind compensation to control commands
     * @param base_commands Base control commands
     * @param compensation Wind compensation output
     * @return Compensated control commands
     */
    ControlCommands applyCompensation(const ControlCommands& base_commands,
                                     const WindCompensationOutput& compensation);

    /**
     * @brief Calculate crosswind compensation for approach/landing
     * @param aircraft_state Current aircraft state
     * @param runway_heading Runway heading in degrees
     * @param current_phase Current flight phase
     * @return Crosswind compensation commands
     */
    WindCompensationOutput calculateCrosswindCompensation(
        const AircraftState& aircraft_state,
        Degrees runway_heading,
        FlightPhase current_phase);

    /**
     * @brief Calculate turbulence compensation
     * @param aircraft_state Current aircraft state
     * @param atmospheric_conditions Current atmospheric conditions
     * @return Turbulence compensation commands
     */
    WindCompensationOutput calculateTurbulenceCompensation(
        const AircraftState& aircraft_state,
        const AtmosphericConditions& atmospheric_conditions);

    /**
     * @brief Enable or disable wind compensation
     * @param enable Enable wind compensation
     */
    void setCompensationEnabled(bool enable);

    /**
     * @brief Check if wind compensation is enabled
     * @return True if compensation is enabled
     */
    bool isCompensationEnabled() const;

    /**
     * @brief Set wind compensation gains for a flight phase
     * @param phase Flight phase
     * @param gains Compensation gains
     */
    void setPhaseGains(FlightPhase phase, const WindCompensationGains& gains);

    /**
     * @brief Get current wind compensation gains
     * @param phase Flight phase
     * @return Compensation gains
     */
    WindCompensationGains getPhaseGains(FlightPhase phase) const;

    /**
     * @brief Get current wind compensation output
     * @return Current compensation output
     */
    WindCompensationOutput getCurrentCompensation() const;

    /**
     * @brief Reset wind compensation system
     */
    void reset();

    /**
     * @brief Update compensation configuration
     * @param config New configuration
     */
    void updateConfiguration(const WindCompensationConfig& config);

    /**
     * @brief Get wind compensation effectiveness
     * @return Effectiveness metric (0.0-1.0)
     */
    double getCompensationEffectiveness() const;

private:
    WindCompensationConfig config_;
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    mutable std::mutex mutex_;
    
    // State variables
    bool initialized_;
    bool compensation_enabled_;
    WindCompensationOutput current_compensation_;
    
    // Filter states
    double lateral_filter_state_;
    double vertical_filter_state_;
    double yaw_filter_state_;
    
    // Previous states for derivative calculations
    AircraftState previous_aircraft_state_;
    WindVector previous_wind_vector_;
    TimePoint last_update_time_;
    
    // Performance tracking
    double compensation_effectiveness_;
    std::vector<double> effectiveness_history_;
    
    // Helper methods
    WindCompensationOutput calculateFeedForwardCompensation(
        const WindVector& wind_vector,
        const AircraftState& aircraft_state,
        FlightPhase current_phase);
    
    WindCompensationOutput calculateFeedbackCompensation(
        const AircraftState& aircraft_state,
        const AircraftState& target_state,
        FlightPhase current_phase,
        double dt);
    
    WindCompensationOutput combineCompensations(
        const WindCompensationOutput& feed_forward,
        const WindCompensationOutput& feedback,
        const WindCompensationOutput& turbulence_comp);
    
    void applyTurbulenceAttenuation(WindCompensationOutput& compensation,
                                   const AtmosphericConditions& conditions);
    
    void applyCompensationLimits(WindCompensationOutput& compensation);
    
    double calculateLowPassFilter(double input, double& state, double cutoff_freq, double dt);
    
    void updateEffectivenessMetrics(const AircraftState& aircraft_state,
                                   const AircraftState& target_state);
    
    WindCompensationGains getInterpolatedGains(FlightPhase phase) const;
    
    size_t getPhaseIndex(FlightPhase phase) const;
};

} // namespace ap

#endif // WIND_COMPENSATION_H