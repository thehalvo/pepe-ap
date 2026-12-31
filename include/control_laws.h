#ifndef CONTROL_LAWS_H
#define CONTROL_LAWS_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "approach_reference.h"
#include "go_around_guidance.h"
#include "floating_point_precision.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

namespace ap {

/**
 * PR-FCC-06 Compliance: Compile time precision enforcement
 *
 * Control law computations use double precision which exceeds the minimum
 * 32-bit requirement. These assertions verify the control gain and command
 * types meet the required precision at compile time.
 */
AP_ASSERT_PRECISION_COMPLIANT(double);

inline Degrees emergencyDescentBankLimit(const AircraftConfiguration& config) noexcept {
    const auto& limits = config.envelope_limits.max_bank_angle_deg;
    if (!std::isfinite(config.max_bank_angle) || !std::isfinite(limits.soft_limit) ||
        !std::isfinite(limits.hard_limit)) {
        return 0.0;
    }
    return std::max(0.0, std::min({config.max_bank_angle, limits.soft_limit, limits.hard_limit}));
}

// Forward declarations
class FlightEnvelopeProtection;
class StallProtectionSystem;
class WindCompensationSystem;

/**
 * @brief Control law specific flight phase for gain adaptation
 *
 * This enum defines flight phases specifically for control law gain scheduling
 * and is distinct from the operational FlightPhase in ap_types.h. The control
 * law phases focus on control response characteristics rather than operational
 * state.
 */
enum class ControlLawFlightPhase {
    TAKEOFF,        // Takeoff phase: aggressive response for runway control
    CLIMB,          // Climb phase: moderate response for sustained climb
    CRUISE,         // Cruise phase: gentle response for efficiency and comfort
    DESCENT,        // Descent phase: moderate response for controlled descent
    APPROACH,       // Approach phase: precise response for localizer and glideslope tracking
    LANDING,        // Landing phase: very precise response for flare and touchdown
    GO_AROUND       // Go around phase: aggressive response for missed approach
};

/**
 * @brief Control law gains structure for different flight phases
 */
struct ControlGains {
    double proportional = 1.0;
    double integral = 0.1;
    double derivative = 0.5;
    double feed_forward = 0.0;
    double max_integral = 10.0;
};

inline ControlGains makeControlGains(const PIDGains& gains) noexcept {
    ControlGains result;
    result.proportional = gains.p_gain;
    result.integral = gains.i_gain;
    result.derivative = gains.d_gain;
    result.feed_forward = gains.feed_forward;
    result.max_integral = gains.max_integral;
    return result;
}

/**
 * @brief Control law limits for safety
 */
struct ControlLimits {
    double max_command = 1.0;      // Maximum control command
    double min_command = -1.0;     // Minimum control command
    double max_rate = 10.0;        // Maximum rate of change (units/sec)
    double max_integral = 5.0;     // Anti-windup limit for integral term
};

struct FMSGuidanceTargets {
    bool lateral_valid = false;
    Degrees target_heading_deg = 0.0;
    Degrees desired_track_deg = 0.0;
    double cross_track_error_nm = 0.0;
    Degrees track_angle_error_deg = 0.0;
    Degrees roll_steering_command_deg = 0.0;

    bool vertical_valid = false;
    Feet target_altitude_ft = 0.0;
    double target_vertical_speed_fpm = 0.0;
    double vertical_deviation_ft = 0.0;
    Degrees flight_path_angle_deg = 0.0;
    Degrees pitch_steering_command_deg = 0.0;

    // Selected references remain available when FMS steering is inactive.
    Knots target_airspeed_kts = 0.0;
    AutopilotMode vertical_mode = AutopilotMode::NONE;
    AutopilotMode lateral_mode = AutopilotMode::NONE;
    Degrees emergency_descent_bank_deg = 0.0;
    Degrees go_around_pitch_deg = GO_AROUND_INITIAL_PITCH_DEG;
    std::optional<ApproachReference> approach;
    bool capture_mode = false;
    bool vnav_path_mode = false;
    bool vnav_altitude_mode = false;

    bool hasValidApproachReference(const AircraftConfiguration& config) const noexcept;
};

/**
 * @brief Interface for a generic control law
 * 
 * DAL: A (catastrophic failure condition)
 */
class ControlLaw {
public:
    virtual ~ControlLaw() = default;
    
    /**
     * @brief Execute the control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Control commands
     */
    virtual ControlCommands execute(const AircraftState& state, AutopilotMode mode, 
                                   ControlLawFlightPhase phase, double dt) = 0;
    
    /**
     * @brief Reset the control law's internal state
     */
    virtual void reset() = 0;
    
    /**
     * @brief Check if the control law is valid for the current state
     * @param state Current aircraft state
     * @return true if valid, false otherwise
     */
    virtual bool isValid(const AircraftState& state) const = 0;
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    virtual void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) = 0;
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    virtual void setSPS(std::shared_ptr<StallProtectionSystem> sps) = 0;
};

/**
 * @brief Pitch control law 
 * 
 * Controls aircraft pitch based on the current autopilot mode
 * 
 * DAL: A (catastrophic failure condition)
 */
class PitchControlLaw : public ControlLaw {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit PitchControlLaw(const AircraftConfiguration& config);
    ~PitchControlLaw() override = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    const AircraftConfiguration& getAircraftConfigurationReference() const noexcept {
        return *aircraft_config_;
    }
    
    /**
     * @brief Execute the pitch control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Elevator command and the active go around pitch reference
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode, 
                           ControlLawFlightPhase phase, double dt) override;
    
    /**
     * @brief Reset the pitch control law's internal state
     */
    void reset() override;
    
    /**
     * @brief Check if the pitch control law is valid for the current state
     * @param state Current aircraft state
     * @return true if valid, false otherwise
     */
    bool isValid(const AircraftState& state) const override;
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) override;
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps) override;
    
    /**
     * @brief Set the target altitude for altitude hold mode
     * @param altitude Target altitude in feet
     */
    void setTargetAltitude(Feet altitude);
    
    /**
     * @brief Set the target vertical speed for climb/descent modes
     * @param vertical_speed Target vertical speed in feet per minute
     */
    void setTargetVerticalSpeed(double vertical_speed);
    
    /**
     * @brief Set target pitch attitude
     * @param pitch Target pitch in degrees
     */
    void setTargetPitch(Degrees pitch);
    
    /**
     * @brief Set glide slope for approach
     * @param glide_slope Glide slope in degrees (negative for descent)
     */
    void setGlideSlope(Degrees glide_slope);

    void setFMSGuidance(Degrees flight_path_angle, Degrees pitch_steering_command);
    void clearFMSGuidance();

    /**
     * @brief Get the current estimated vertical speed
     * @return Estimated vertical speed in feet per minute
     *
     * Per FR-SIF-08: Provides fused state estimates to the flight control system
     */
    double getEstimatedVerticalSpeed() const;

    /**
     * @brief Get the target vertical speed for climb/descent modes
     * @return Target vertical speed in feet per minute
     */
    double getTargetVerticalSpeed() const;

    /**
     * @brief Check if the vertical speed estimator is initialized
     * @return true if estimator has been initialized with valid data
     */
    bool isVerticalSpeedEstimatorInitialized() const;

    /**
     * @brief Get control gains for current flight phase
     * @param phase Current flight phase
     * @return Control gains
     */
    ControlGains getGainsForPhase(ControlLawFlightPhase phase) const;

private:
    friend class ControlLawManager;
    ControlCommands execute(const AircraftState& state, AutopilotMode mode,
                            ControlLawFlightPhase phase, double dt,
                            const ApproachReference* approach);

    ControlGains getAltitudeHoldGainsForPhase(ControlLawFlightPhase phase) const;
    
    /**
     * @brief Apply rate limiting to control command
     * @param command Desired command
     * @param dt Time delta
     * @return Rate-limited command
     */
    double applyRateLimiting(double command, double dt);
    
    /**
     * @brief Calculate altitude hold pitch command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Pitch command
     */
    double calculateAltitudeHoldCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);
    
    /**
     * @brief Calculate vertical speed hold pitch command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Pitch command
     */
    double calculateVerticalSpeedCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);
    
    /**
     * @brief Calculate pitch attitude hold command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Pitch command
     */
    double calculatePitchAttitudeCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);

    // Aircraft configuration
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    
    // Safety systems
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Control gains for different flight phases
    std::array<ControlGains, 7> phase_gains_;
    ControlLimits limits_;
    
    // Target values
    Feet target_altitude_;
    double target_vertical_speed_;    // feet per minute
    Degrees target_pitch_;
    Degrees selected_pitch_deg_ = GO_AROUND_INITIAL_PITCH_DEG;
    bool go_around_active_ = false;
    Degrees glide_slope_;
    bool fms_guidance_active_;
    Degrees fms_flight_path_angle_;
    Degrees fms_pitch_steering_command_;
    
    // Previous values for derivative and rate limiting
    double previous_error_;
    double error_integral_;
    double previous_command_;
    Feet previous_altitude_;
    TimePoint last_execution_time_;
    
    // Filtered values for noise reduction
    double filtered_altitude_error_;
    double filtered_vertical_speed_;

    // Vertical speed estimator state tracking
    bool vertical_speed_estimator_initialized_;
};

/**
 * @brief Roll control law 
 * 
 * Controls aircraft roll based on the current autopilot mode
 * 
 * DAL: A (catastrophic failure condition)
 */
class RollControlLaw : public ControlLaw {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit RollControlLaw(const AircraftConfiguration& config);
    ~RollControlLaw() override = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    const AircraftConfiguration& getAircraftConfigurationReference() const noexcept {
        return *aircraft_config_;
    }
    
    /**
     * @brief Execute the roll control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Control commands (only aileron is set)
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode, 
                           ControlLawFlightPhase phase, double dt) override;
    
    /**
     * @brief Reset the roll control law's internal state
     */
    void reset() override;
    
    /**
     * @brief Check if the roll control law is valid for the current state
     * @param state Current aircraft state
     * @return true if valid, false otherwise
     */
    bool isValid(const AircraftState& state) const override;
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) override;
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps) override;
    
    /**
     * @brief Set the target heading for heading hold mode
     * @param heading Target heading in degrees
     */
    void setTargetHeading(Degrees heading);
    
    /**
     * @brief Set the target bank angle
     * @param bank_angle Target bank angle in degrees
     */
    void setTargetBankAngle(Degrees bank_angle);
    
    /**
     * @brief Set the target track for navigation
     * @param track Target ground track in degrees
     */
    void setTargetTrack(Degrees track);
    
    /**
     * @brief Set localizer deviation for approach
     * @param deviation Localizer deviation in degrees
     */
    void setLocalizerDeviation(Degrees deviation);

    void setFMSGuidance(Degrees roll_steering_command, Degrees track_angle_error);
    void clearFMSGuidance();

    /**
     * @brief Get control gains for current flight phase
     * @param phase Current flight phase
     * @return Control gains
     */
    ControlGains getGainsForPhase(ControlLawFlightPhase phase) const;

private:
    friend class ControlLawManager;
    ControlCommands execute(const AircraftState& state, AutopilotMode mode,
                            ControlLawFlightPhase phase, double dt,
                            const ApproachReference* approach);
    ControlGains getHeadingHoldGainsForPhase(ControlLawFlightPhase phase) const;
    
    /**
     * @brief Apply rate limiting to control command
     * @param command Desired command
     * @param dt Time delta
     * @return Rate-limited command
     */
    double applyRateLimiting(double command, double dt);
    
    /**
     * @brief Calculate heading hold bank command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Bank command
     */
    double calculateHeadingHoldCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);
    
    /**
     * @brief Calculate bank attitude hold command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Bank command
     */
    double calculateBankAttitudeCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);
    
    /**
     * @brief Calculate approach localizer command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Bank command
     */
    double calculateLocalizerCommand(const AircraftState& state, ControlLawFlightPhase phase,
                                     double dt, const ApproachReference* approach);

    // Aircraft configuration
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    
    // Safety systems
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Control gains for different flight phases
    std::array<ControlGains, 7> phase_gains_;
    ControlLimits limits_;
    
    // Target values
    Degrees target_heading_;
    Degrees target_bank_angle_;
    Degrees target_track_;
    Degrees localizer_deviation_;
    bool fms_guidance_active_;
    Degrees fms_roll_steering_command_;
    Degrees fms_track_angle_error_;
    
    // Previous values for derivative and rate limiting
    double previous_error_;
    double error_integral_;
    double previous_command_;
    double previous_heading_;
    TimePoint last_execution_time_;
    
    // Filtered values for noise reduction
    double filtered_heading_error_;
    double filtered_bank_angle_;
};

/**
 * @brief Yaw control law 
 * 
 * Controls aircraft yaw based on the current autopilot mode
 * 
 * DAL: A (catastrophic failure condition)
 */
class YawControlLaw : public ControlLaw {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit YawControlLaw(const AircraftConfiguration& config);
    ~YawControlLaw() override = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    const AircraftConfiguration& getAircraftConfigurationReference() const noexcept {
        return *aircraft_config_;
    }
    
    /**
     * @brief Execute the yaw control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Control commands (only rudder is set)
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode, 
                           ControlLawFlightPhase phase, double dt) override;
    
    /**
     * @brief Reset the yaw control law's internal state
     */
    void reset() override;
    
    /**
     * @brief Check if the yaw control law is valid for the current state
     * @param state Current aircraft state
     * @return true if valid, false otherwise
     */
    bool isValid(const AircraftState& state) const override;
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) override;
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps) override;
    
    /**
     * @brief Set the target sideslip angle
     * @param sideslip Target sideslip angle in degrees
     */
    void setTargetSideslip(Degrees sideslip);
    
    /**
     * @brief Set turn coordination mode
     * @param enabled true to enable turn coordination
     */
    void setTurnCoordination(bool enabled);

    /**
     * @brief Set wind compensation system for crosswind compensation
     * @param wind_compensation Wind compensation system
     *
     * Per FR-FCC-01: Integrates wind compensation into yaw control law for
     * real time control algorithm adjustment based on environmental conditions.
     * Per PR-FCC-03 and PR-FCC-04: Supports heading hold accuracy within
     * plus or minus 2 degrees by compensating for crosswind disturbances.
     */
    void setWindCompensationSystem(std::shared_ptr<WindCompensationSystem> wind_compensation);

    /**
     * @brief Set runway heading for crosswind calculations during approach and landing
     * @param heading Runway heading in degrees
     *
     * Required for crosswind compensation during APPROACH and LANDING phases.
     * The runway heading is used to calculate crosswind and headwind components
     * from the current wind vector for feed forward compensation.
     */
    void setRunwayHeading(Degrees heading);

    /**
     * @brief Check if wind compensation is currently active
     * @return true if wind compensation is active and providing compensation
     */
    bool isWindCompensationActive() const;

    /**
     * @brief Get the current wind compensation yaw component
     * @return Wind compensation yaw command (0.0 if not active)
     */
    double getWindCompensationYawCommand() const;

    /**
     * @brief Get control gains for current flight phase
     * @param phase Current flight phase
     * @return Control gains
     */
    ControlGains getGainsForPhase(ControlLawFlightPhase phase) const;

private:
    
    /**
     * @brief Apply rate limiting to control command
     * @param command Desired command
     * @param dt Time delta
     * @return Rate-limited command
     */
    double applyRateLimiting(double command, double dt);
    
    /**
     * @brief Calculate turn coordination command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Rudder command for turn coordination
     */
    double calculateTurnCoordinationCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);
    
    /**
     * @brief Calculate sideslip control command
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @param dt Time delta
     * @return Rudder command for sideslip control
     */
    double calculateSideslipCommand(const AircraftState& state, ControlLawFlightPhase phase, double dt);

    // Aircraft configuration
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    
    // Safety systems
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Control gains for different flight phases
    std::array<ControlGains, 7> phase_gains_;
    ControlLimits limits_;
    
    // Target values
    Degrees target_sideslip_;
    bool turn_coordination_enabled_;
    
    // Previous values for derivative and rate limiting
    double previous_error_;
    double error_integral_;
    double previous_command_;
    double previous_roll_rate_;
    TimePoint last_execution_time_;
    
    // Filtered values for noise reduction
    double filtered_sideslip_;
    double filtered_roll_rate_;

    // Wind compensation integration
    std::shared_ptr<WindCompensationSystem> wind_compensation_;
    Degrees runway_heading_;
    double current_wind_yaw_compensation_;
    bool wind_compensation_active_;
};

/**
 * @brief Combined control law manager
 * 
 * Manages and coordinates the execution of pitch, roll, and yaw control laws
 * 
 * DAL: A (catastrophic failure condition)
 */
class ControlLawManager {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit ControlLawManager(const AircraftConfiguration& config);
    explicit ControlLawManager(
        std::shared_ptr<const AircraftConfiguration> config);
    ~ControlLawManager() = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    const AircraftConfiguration& getAircraftConfigurationReference() const noexcept {
        return *aircraft_config_;
    }

    void setFMSGuidance(const FMSGuidanceTargets& guidance);
    
    /**
     * @brief Execute all control laws
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Combined control commands
     */
    ControlCommands executeAll(const AircraftState& state, AutopilotMode mode,
                               ControlLawFlightPhase phase, double dt,
                               const FMSGuidanceTargets& guidance = {});
    
    /**
     * @brief Reset all control laws
     */
    void resetAll();
    
    /**
     * @brief Set flight envelope protection for all control laws
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep);
    
    /**
     * @brief Set stall protection for all control laws
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps);
    
    /**
     * @brief Set current flight phase
     * @param phase Current flight phase
     */
    void setFlightPhase(ControlLawFlightPhase phase);
    
    /**
     * @brief Get current flight phase
     * @return Current flight phase
     */
    ControlLawFlightPhase getFlightPhase() const;

    /**
     * @brief Automatically determine flight phase from aircraft state
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @return Determined flight phase
     */
    ControlLawFlightPhase determineFlightPhase(const AircraftState& state, AutopilotMode mode) const;
    
    /**
     * @brief Get the pitch control law
     * @return Reference to the pitch control law
     */
    PitchControlLaw& getPitchControlLaw();
    
    /**
     * @brief Get the roll control law
     * @return Reference to the roll control law
     */
    RollControlLaw& getRollControlLaw();
    
    /**
     * @brief Get the yaw control law
     * @return Reference to the yaw control law
     */
    YawControlLaw& getYawControlLaw();
    
    /**
     * @brief Validate control command outputs for safety
     * @param commands Control commands to validate
     * @param state Current aircraft state
     * @return Validated and potentially limited commands
     */
    ControlCommands validateCommands(const ControlCommands& commands, const AircraftState& state);

private:
    /**
     * @brief Apply cross-channel coordination
     * @param commands Control commands to coordinate
     * @param state Current aircraft state
     * @param phase Current flight phase
     */
    void applyCrossChannelCoordination(ControlCommands& commands, const AircraftState& state, ControlLawFlightPhase phase);
    
    /**
     * @brief Check for control surface saturation
     * @param commands Control commands to check
     * @return true if any surface is saturated
     */
    bool checkSaturation(const ControlCommands& commands) const;

    // Aircraft configuration
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    
    // Control law instances
    PitchControlLaw pitch_control_law_;
    RollControlLaw roll_control_law_;
    YawControlLaw yaw_control_law_;
    
    // Safety systems
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Current flight phase
    ControlLawFlightPhase current_phase_;
    
    // Previous commands for rate limiting
    ControlCommands previous_commands_;
    TimePoint last_execution_time_;
};

} // namespace ap

#endif // CONTROL_LAWS_H
