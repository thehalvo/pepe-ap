#ifndef CONTROL_SURFACE_MIXER_H
#define CONTROL_SURFACE_MIXER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "control_surface_type.h"
#include "fcc_safe_state.h"
#include <memory>
#include <map>
#include <chrono>
#include <mutex>
#include <optional>

namespace ap {

/**
 * @brief Physical limits for a control surface
 */
struct ControlSurfaceLimits {
    Degrees max_deflection_up = 25.0;       // Maximum upward deflection (positive)
    Degrees max_deflection_down = -25.0;    // Maximum downward deflection (negative)
    DegreesPerSecond max_rate_deg_per_sec = 15.0;
    Degrees neutral_position = 0.0;         // Neutral position (degrees)
    bool rate_limiting_enabled = true;      // Enable rate limiting

    // Load factor dependent limits (for certification compliance)
    bool load_factor_limiting_enabled = true;
    Degrees max_deflection_at_max_load = 15.0;  // Reduced deflection at max load factor
    double max_load_factor = 2.5;               // Load factor at which limits apply
};

/**
 * @brief Configuration for a single control surface in the mixer
 */
struct ControlSurfaceConfig {
    ControlSurfaceType type;
    std::string name;
    ControlSurfaceLimits limits;

    // Mixing coefficients for control axes
    double pitch_coefficient = 0.0;    // Contribution from pitch command
    double roll_coefficient = 0.0;     // Contribution from roll command
    double yaw_coefficient = 0.0;      // Contribution from yaw command

    // Cross-coupling coefficients
    double roll_pitch_coupling = 0.0;  // Roll induced pitch (e.g., differential stabilator)
    double pitch_roll_coupling = 0.0;  // Pitch induced roll (e.g., elevons)

    // Nonlinear scheduling factors
    bool use_speed_scheduling = false;
    double min_effectiveness_speed = 50.0;  // Speed below which effectiveness reduces (knots)
    double max_effectiveness_speed = 250.0; // Speed at maximum effectiveness (knots)

    // Position bias/trim
    Degrees trim_bias = 0.0;           // Trim bias added to computed position

    ControlSurfaceConfig() : type(ControlSurfaceType::CUSTOM), name("UNKNOWN") {}
};

struct ControlSurfaceRateLimits {
    DegreesPerSecond elevator;
    DegreesPerSecond aileron;
    DegreesPerSecond rudder;
};

/**
 * @brief Output structure containing actual control surface deflection angles
 */
struct ControlSurfaceDeflections {
    // Primary control surfaces (in degrees)
    Degrees elevator_left = 0.0;
    Degrees elevator_right = 0.0;
    Degrees horizontal_stabilizer = 0.0;
    Degrees aileron_left = 0.0;
    Degrees aileron_right = 0.0;
    Degrees rudder_upper = 0.0;
    Degrees rudder_lower = 0.0;

    // Auxiliary surfaces
    Degrees spoiler_left = 0.0;
    Degrees spoiler_right = 0.0;

    // Elevon configuration (combined pitch/roll)
    Degrees elevon_left = 0.0;
    Degrees elevon_right = 0.0;

    // Flaperon configuration (flaps with aileron capability)
    Degrees flaperon_left = 0.0;
    Degrees flaperon_right = 0.0;

    // Rate information (deg/s)
    Degrees elevator_left_rate = 0.0;
    Degrees elevator_right_rate = 0.0;
    Degrees aileron_left_rate = 0.0;
    Degrees aileron_right_rate = 0.0;
    Degrees rudder_rate = 0.0;
    // Keep the profile limits with the frame through actuator position rounding.
    std::optional<ControlSurfaceRateLimits> rate_limits;

    // Saturation flags for certification evidence
    bool elevator_saturated = false;
    bool aileron_saturated = false;
    bool rudder_saturated = false;

    // Timestamp
    TimePoint timestamp;

    ControlSurfaceDeflections() : timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Control Surface Mixer
 *
 * Converts high-level autopilot commands (normalized pitch/roll/yaw) into
 * actual control surface deflection angles with proper physical limits,
 * rate limiting, and cross-coupling compensation.
 *
 * This implements the missing link between the control laws and actuator
 * commands as identified in the FCC specification section on control
 * surface deflection algorithms.
 *
 * DAL: A (catastrophic failure condition)
 */
class ControlSurfaceMixer {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit ControlSurfaceMixer(const AircraftConfiguration& config);

    /**
     * @brief Destructor
     */
    ~ControlSurfaceMixer() = default;

    /**
     * @brief Initialize the mixer with control surface configurations
     * @return Status code
     */
    StatusCode initialize();

    StatusCode setAircraftConfiguration(const AircraftConfiguration& config);
    AircraftConfiguration getAircraftConfiguration() const;

    /**
     * @brief Convert control commands to actual surface deflections
     * @param commands Normalized control commands from control laws
     * @param state Current aircraft state (for gain scheduling)
     * @param dt Elapsed seconds. Nonpositive or nonfinite values use the steady clock.
     * @return Control surface deflections in degrees
     */
    ControlSurfaceDeflections mix(const ControlCommands& commands,
                                  const AircraftState& state,
                                  double dt,
                                  bool state_available = true);

    ControlCommands convertSafeStateCommands(
        const SafeStateControlCommands& commands) const;

    /**
     * @brief Add or update a control surface configuration
     * @param config Control surface configuration
     * @return Status code
     */
    StatusCode addSurface(const ControlSurfaceConfig& config);

    /**
     * @brief Remove a control surface from the mixer
     * @param type Control surface type to remove
     * @return Status code
     */
    StatusCode removeSurface(ControlSurfaceType type);

    /**
     * @brief Set trim bias for a specific surface
     * @param type Control surface type
     * @param trim_degrees Trim bias in degrees
     * @return Status code
     */
    StatusCode setTrim(ControlSurfaceType type, Degrees trim_degrees);

    /**
     * @brief Get current trim bias for a surface
     * @param type Control surface type
     * @return Current trim bias in degrees
     */
    Degrees getTrim(ControlSurfaceType type) const;

    /**
     * @brief Reset all surfaces to neutral position
     */
    void reset();

    /**
     * @brief Check if any surface is saturated
     * @return true if any surface is at its limit
     */
    bool isSaturated() const;

    /**
     * @brief Get saturation status for certification evidence
     * @return Map of surface type to saturation state
     */
    std::map<ControlSurfaceType, bool> getSaturationStatus() const;

    /**
     * @brief Get certification evidence report
     * @return Detailed report of mixer operation for DO-178C compliance
     */
    std::string getCertificationReport() const;

    /**
     * @brief Enable/disable rate limiting globally
     * @param enabled true to enable rate limiting
     */
    void setRateLimitingEnabled(bool enabled);

    /**
     * @brief Enable/disable load factor limiting
     * @param enabled true to enable load factor limiting
     */
    void setLoadFactorLimitingEnabled(bool enabled);

private:
    friend class ControlSurfaceMixerFactory;

    /**
     * @brief Compute base deflection for a surface before limits
     * @param config Surface configuration
     * @param commands Control commands
     * @return Commanded deflection in degrees
     */
    Degrees computeBaseDeflection(const ControlSurfaceConfig& config,
                                   const ControlCommands& commands) const;

    /**
     * @brief Apply gain scheduling based on airspeed
     * @param config Surface configuration
     * @param deflection Commanded deflection
     * @param state Aircraft state
     * @return Gain-scheduled deflection
     */
    Degrees applyGainScheduling(const ControlSurfaceConfig& config,
                                 Degrees deflection,
                                 Knots airspeed) const;

    /**
     * @brief Apply rate limiting to deflection command
     * @param commanded_deflection Desired deflection
     * @param previous_deflection Previous deflection
     * @param max_rate Maximum rate (deg/s)
     * @param dt Time delta
     * @return Rate-limited deflection
     */
    Degrees applyRateLimiting(Degrees commanded_deflection,
                              Degrees previous_deflection,
                              Degrees max_rate,
                              double dt) const;

    /**
     * @brief Apply position limits to deflection
     * @param deflection Commanded deflection
     * @param limits Surface limits
     * @return Limited deflection
     */
    Degrees applyPositionLimits(Degrees deflection,
                                const ControlSurfaceLimits& limits) const;

    /**
     * @brief Apply load factor dependent limits
     * @param deflection Commanded deflection
     * @param limits Surface limits
     * @param state Aircraft state
     * @return Load-factor limited deflection
     */
    Degrees applyLoadFactorLimits(Degrees deflection,
                                   const ControlSurfaceLimits& limits,
                                   double current_load_factor) const;

    /**
     * @brief Check if surface is saturated
     * @param deflection Actual deflection
     * @param limits Surface limits
     * @return true if surface is at limit
     */
    bool checkSaturation(Degrees deflection,
                         const ControlSurfaceLimits& limits) const;

    /**
     * @brief Map ControlSurfaceType to deflection field in output structure
     * @param type Surface type
     * @param deflections Output structure
     * @param value Deflection value
     * @param rate Signed change in degrees per second
     */
    void mapToOutput(ControlSurfaceType type,
                     ControlSurfaceDeflections& deflections,
                     Degrees value, Degrees rate) const;

    /**
     * @brief Get previous deflection for rate limiting
     * @param type Surface type
     * @return Last command or the configured neutral before the first command
     */
    Degrees getPreviousDeflection(ControlSurfaceType type) const;

    void resetState();

    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    bool conventional_ = false;
    mutable std::mutex configuration_mutex_;

    // Control surface configurations
    std::map<ControlSurfaceType, ControlSurfaceConfig> surface_configs_;

    // Previous deflections for rate limiting
    std::map<ControlSurfaceType, std::optional<Degrees>> previous_deflections_;

    // Previous timestamp for dt calculation
    TimePoint last_update_time_;

    // Global enable flags
    bool rate_limiting_enabled_;
    bool load_factor_limiting_enabled_;
    bool initialized_;

    // Saturation tracking for certification
    std::map<ControlSurfaceType, bool> saturation_status_;

    // Certification metrics
    mutable size_t total_mix_calls_;
    mutable size_t saturation_events_;
    mutable size_t rate_limit_events_;
};

/**
 * @brief Factory for creating standard control surface mixer configurations
 */
class ControlSurfaceMixerFactory {
public:
    /**
     * @brief Create a standard conventional aircraft configuration
     * @param config Aircraft configuration
     * @return Configured mixer
     */
    static std::unique_ptr<ControlSurfaceMixer> createConventionalConfiguration(
        const AircraftConfiguration& config);

    /**
     * @brief Create a flying wing / tailless configuration
     * @param config Aircraft configuration
     * @return Configured mixer with elevons
     */
    static std::unique_ptr<ControlSurfaceMixer> createFlyingWingConfiguration(
        const AircraftConfiguration& config);

    /**
     * @brief Create a V-tail configuration
     * @param config Aircraft configuration
     * @return Configured mixer with V-tail mixing
     */
    static std::unique_ptr<ControlSurfaceMixer> createVTailConfiguration(
        const AircraftConfiguration& config);
};

} // namespace ap

#endif // CONTROL_SURFACE_MIXER_H
