#ifndef CONTROL_LAWS_H
#define CONTROL_LAWS_H

#include "ap_types.h"
#include <array>
#include <memory>

namespace ap {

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
     * @return Control commands
     */
    virtual ControlCommands execute(const AircraftState& state, AutopilotMode mode) = 0;
    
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
    PitchControlLaw();
    ~PitchControlLaw() override = default;
    
    /**
     * @brief Execute the pitch control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @return Control commands (only elevator is set)
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode) override;
    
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
     * @brief Set the target altitude for altitude hold mode
     * @param altitude Target altitude in feet
     */
    void setTargetAltitude(Feet altitude);
    
    /**
     * @brief Set the target vertical speed for climb/descent modes
     * @param vertical_speed Target vertical speed in feet per minute
     */
    void setTargetVerticalSpeed(double vertical_speed);

private:
    // Control gains
    double proportional_gain_;
    double integral_gain_;
    double derivative_gain_;
    
    // Target values
    Feet target_altitude_;
    double target_vertical_speed_;
    
    // Previous error and integral terms for PID control
    double previous_error_;
    double error_integral_;
    
    // Last execution time for derivative calculations
    TimePoint last_execution_time_;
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
    RollControlLaw();
    ~RollControlLaw() override = default;
    
    /**
     * @brief Execute the roll control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @return Control commands (only aileron is set)
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode) override;
    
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
     * @brief Set the target heading for heading hold mode
     * @param heading Target heading in degrees
     */
    void setTargetHeading(Degrees heading);
    
    /**
     * @brief Set the target bank angle
     * @param bank_angle Target bank angle in degrees
     */
    void setTargetBankAngle(Degrees bank_angle);

private:
    // Control gains
    double proportional_gain_;
    double integral_gain_;
    double derivative_gain_;
    
    // Target values
    Degrees target_heading_;
    Degrees target_bank_angle_;
    
    // Previous error and integral terms for PID control
    double previous_error_;
    double error_integral_;
    
    // Last execution time for derivative calculations
    TimePoint last_execution_time_;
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
    YawControlLaw();
    ~YawControlLaw() override = default;
    
    /**
     * @brief Execute the yaw control law
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @return Control commands (only rudder is set)
     */
    ControlCommands execute(const AircraftState& state, AutopilotMode mode) override;
    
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
     * @brief Set the target sideslip angle
     * @param sideslip Target sideslip angle in degrees
     */
    void setTargetSideslip(Degrees sideslip);

private:
    // Control gains
    double proportional_gain_;
    double integral_gain_;
    double derivative_gain_;
    
    // Target values
    Degrees target_sideslip_;
    
    // Previous error and integral terms for PID control
    double previous_error_;
    double error_integral_;
    
    // Last execution time for derivative calculations
    TimePoint last_execution_time_;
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
    ControlLawManager();
    ~ControlLawManager() = default;
    
    /**
     * @brief Execute all control laws
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @return Combined control commands
     */
    ControlCommands executeAll(const AircraftState& state, AutopilotMode mode);
    
    /**
     * @brief Reset all control laws
     */
    void resetAll();
    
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

private:
    std::unique_ptr<PitchControlLaw> pitch_control_law_;
    std::unique_ptr<RollControlLaw> roll_control_law_;
    std::unique_ptr<YawControlLaw> yaw_control_law_;
};

} // namespace ap

#endif // CONTROL_LAWS_H