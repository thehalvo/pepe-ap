#ifndef MODE_SPECIFIC_CONTROL_LAWS_H
#define MODE_SPECIFIC_CONTROL_LAWS_H

#include "ap_types.h"
#include "control_laws.h"
#include <memory>
#include <unordered_map>

namespace ap {

/**
 * @brief Vertical mode types for advanced autopilot control
 *
 * DAL: B (hazardous failure condition)
 */
enum class VerticalMode {
    NONE,                   // No vertical mode active
    ALT_HOLD,              // Altitude hold
    VS,                    // Vertical speed mode
    FPA,                   // Flight path angle mode
    FLCH,                  // Flight level change (speed on elevator)
    VNAV_PATH,             // VNAV path following
    VNAV_SPD,              // VNAV speed mode
    VNAV_ALT,              // VNAV altitude capture
    GS_TRACK,              // Glideslope tracking
    FLARE,                 // Landing flare mode
    GA_PITCH              // Go-around pitch mode
};

/**
 * @brief Lateral mode types for advanced autopilot control
 *
 * DAL: B (hazardous failure condition)
 */
enum class LateralMode {
    NONE,                   // No lateral mode active
    HDG_SEL,               // Heading select
    HDG_HOLD,              // Heading hold
    TRACK_SEL,             // Track select
    TRACK_HOLD,            // Track hold
    LNAV,                  // FMS lateral navigation
    LOC,                   // Localizer capture and track
    LOC_TRACK,             // Localizer tracking (established)
    ROLLOUT,               // Runway rollout guidance
    GA_ROLL               // Go-around roll mode
};

/**
 * @brief Speed mode types for autothrottle integration
 *
 * DAL: C (major failure condition)
 */
enum class SpeedMode {
    NONE,                   // No speed mode active
    IAS,                   // Indicated airspeed hold
    MACH,                  // Mach number hold
    THRUST,                // Fixed thrust setting
    VNAV_SPD,              // VNAV managed speed
    RETARD,                // Thrust retard for landing
    GA_THRUST             // Go-around thrust
};

/**
 * @brief Mode-specific control parameters
 */
struct ModeControlParameters {
    // Vertical mode parameters
    VerticalMode vertical_mode = VerticalMode::NONE;
    Feet target_altitude = 0.0;
    double target_vertical_speed = 0.0;      // ft/min
    Degrees flight_path_angle = 0.0;
    Degrees target_pitch = 0.0;
    double vertical_deviation = 0.0;         // ft from path

    // Lateral mode parameters
    LateralMode lateral_mode = LateralMode::NONE;
    Degrees target_heading = 0.0;
    Degrees target_track = 0.0;
    double cross_track_error = 0.0;          // nm
    double localizer_deviation = 0.0;        // dots

    // Speed mode parameters
    SpeedMode speed_mode = SpeedMode::NONE;
    Knots target_ias = 0.0;
    double target_mach = 0.0;
    double target_thrust = 0.0;              // percent N1 or EPR

    // Mode transition parameters
    bool mode_armed = false;
    bool mode_captured = false;
    double capture_distance = 0.0;           // nm or ft depending on mode
};

/**
 * @brief Interface for mode-specific control law execution
 *
 * DAL: B (hazardous failure condition)
 */
class ModeControlLaw {
public:
    virtual ~ModeControlLaw() = default;

    /**
     * @brief Execute the mode-specific control law
     * @param state Current aircraft state
     * @param params Mode control parameters
     * @param dt Time delta since last execution
     * @return Control surface deflection command (-1.0 to 1.0)
     */
    virtual double execute(const AircraftState& state,
                          const ModeControlParameters& params,
                          double dt) = 0;

    /**
     * @brief Check if mode is valid for current conditions
     * @param state Current aircraft state
     * @param params Mode control parameters
     * @return true if mode can be executed
     */
    virtual bool isValid(const AircraftState& state,
                        const ModeControlParameters& params) const = 0;

    /**
     * @brief Reset the control law internal state
     */
    virtual void reset() = 0;

    /**
     * @brief Get mode-specific status information
     * @return Status string for display
     */
    virtual std::string getStatus() const = 0;
};

/**
 * @brief Altitude hold vertical mode control law
 *
 * DAL: B (hazardous failure condition)
 */
class AltitudeHoldMode : public ModeControlLaw {
public:
    explicit AltitudeHoldMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double altitude_error_integral_;
    double previous_altitude_error_;
    double filtered_vertical_speed_;
    static constexpr double MAX_VERTICAL_SPEED = 2000.0; // ft/min
    static constexpr double PITCH_LIMIT = 15.0;          // degrees
};

/**
 * @brief Vertical speed mode control law
 *
 * DAL: B (hazardous failure condition)
 */
class VerticalSpeedMode : public ModeControlLaw {
public:
    explicit VerticalSpeedMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double vs_error_integral_;
    double previous_vs_error_;
    double filtered_vertical_speed_;
    static constexpr double MAX_PITCH_RATE = 3.0;  // deg/s
};

/**
 * @brief Flight path angle mode control law
 *
 * DAL: B (hazardous failure condition)
 */
class FlightPathAngleMode : public ModeControlLaw {
public:
    explicit FlightPathAngleMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double fpa_error_integral_;
    double previous_fpa_error_;
    double current_fpa_;
    static constexpr double MAX_FPA = 6.0;      // degrees
    static constexpr double MIN_FPA = -6.0;     // degrees
};

/**
 * @brief Flight level change mode (speed on elevator)
 *
 * DAL: B (hazardous failure condition)
 */
class FlightLevelChangeMode : public ModeControlLaw {
public:
    explicit FlightLevelChangeMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double speed_error_integral_;
    double previous_speed_error_;
    double filtered_airspeed_;
    bool climbing_;  // true = climbing, false = descending
    static constexpr double SPEED_MARGIN = 5.0;  // knots
};

/**
 * @brief VNAV path following mode
 *
 * DAL: B (hazardous failure condition)
 */
class VnavPathMode : public ModeControlLaw {
public:
    explicit VnavPathMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double path_error_integral_;
    double previous_path_error_;
    double filtered_path_deviation_;
    static constexpr double MAX_PATH_DEVIATION = 100.0;  // ft
    static constexpr double PATH_CAPTURE_GAIN = 0.02;   // deg/ft
};

/**
 * @brief Heading select lateral mode control law
 *
 * DAL: B (hazardous failure condition)
 */
class HeadingSelectMode : public ModeControlLaw {
public:
    explicit HeadingSelectMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double heading_error_integral_;
    double previous_heading_error_;
    double filtered_bank_angle_;
    static constexpr double MAX_BANK_ANGLE = 30.0;  // degrees
    static constexpr double BANK_RATE_LIMIT = 5.0;  // deg/s
};

/**
 * @brief LNAV lateral navigation mode
 *
 * DAL: B (hazardous failure condition)
 */
class LnavMode : public ModeControlLaw {
public:
    explicit LnavMode(const ControlGains& gains);

    double execute(const AircraftState& state,
                  const ModeControlParameters& params,
                  double dt) override;

    bool isValid(const AircraftState& state,
                const ModeControlParameters& params) const override;

    void reset() override;

    std::string getStatus() const override;

private:
    ControlGains gains_;
    double track_error_integral_;
    double previous_track_error_;
    double filtered_cross_track_error_;
    double intercept_angle_;
    static constexpr double MAX_INTERCEPT_ANGLE = 45.0;  // degrees
    static constexpr double TRACK_CAPTURE_DISTANCE = 1.0; // nm
};

/**
 * @brief Advanced mode control law manager
 *
 * This class manages the execution of mode-specific control laws
 * and provides the low-level conversion from autopilot modes to
 * control surface deflections.
 *
 * DAL: A (catastrophic failure condition)
 */
class AdvancedControlLawManager : public ControlLawManager {
public:
    explicit AdvancedControlLawManager(const AircraftConfiguration& config);
    ~AdvancedControlLawManager() = default;

    /**
     * @brief Execute control laws with advanced mode support
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @param dt Time delta since last execution
     * @return Control commands with direct surface deflections
     */
    ControlCommands executeAll(const AircraftState& state,
                              AutopilotMode mode,
                              ControlLawFlightPhase phase,
                              double dt);

    /**
     * @brief Set mode control parameters
     * @param params Mode-specific control parameters
     */
    void setModeParameters(const ModeControlParameters& params);

    /**
     * @brief Get current mode control parameters
     * @return Current mode parameters
     */
    ModeControlParameters getModeParameters() const;

    /**
     * @brief Convert high-level autopilot mode to specific control modes
     * @param mode Autopilot mode
     * @param state Current aircraft state
     */
    void updateControlModes(AutopilotMode mode, const AircraftState& state);

    /**
     * @brief Get status of all active modes
     * @return Combined status string
     */
    std::string getModeStatus() const;

private:
    /**
     * @brief Execute vertical mode control law
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Elevator command
     */
    double executeVerticalMode(const AircraftState& state, double dt);

    /**
     * @brief Execute lateral mode control law
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Aileron command
     */
    double executeLateralMode(const AircraftState& state, double dt);

    /**
     * @brief Execute speed mode control law
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Throttle command
     */
    double executeSpeedMode(const AircraftState& state, double dt);

    /**
     * @brief Initialize all mode-specific control laws
     */
    void initializeModeControlLaws();

    /**
     * @brief Get gains for specific flight phase and mode
     * @param phase Flight phase
     * @param vertical For vertical (true) or lateral (false) axis
     * @return Control gains
     */
    ControlGains getPhaseGains(ControlLawFlightPhase phase, bool vertical) const;

    // Mode control parameters
    ModeControlParameters mode_params_;

    // Mode-specific control law instances
    std::unordered_map<VerticalMode, std::unique_ptr<ModeControlLaw>> vertical_modes_;
    std::unordered_map<LateralMode, std::unique_ptr<ModeControlLaw>> lateral_modes_;

    // Previous mode for transition detection
    VerticalMode previous_vertical_mode_;
    LateralMode previous_lateral_mode_;
    SpeedMode previous_speed_mode_;

    // Mode transition management
    TimePoint mode_transition_time_;
    bool in_transition_;
    double transition_blend_factor_;

    // Performance monitoring
    double last_vertical_command_;
    double last_lateral_command_;
    double last_speed_command_;
};

} // namespace ap

#endif // MODE_SPECIFIC_CONTROL_LAWS_H