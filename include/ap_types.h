#ifndef AP_TYPES_H
#define AP_TYPES_H

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "floating_point_precision.h"

namespace ap {

/**
 * @brief Common types used throughout the autopilot system
 */

// Basic unit types with physical dimensions
using Seconds = double;  
using Milliseconds = double;
using Hertz = double;
using Degrees = double;
using Radians = double;
using Knots = double;
using Feet = double;
using MetersPerSecond = double;
using DegreesPerSecond = double;
using RadiansPerSecond = double;
using FeetPerMinute = double;

// Time point for scheduling and monitoring
using TimePoint = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

/**
 * @brief Flight phases following typical aircraft operation profile
 */
enum class FlightPhase {
    TAXI,               // Ground operations on the ground
    TAKEOFF_ROLL,       // Takeoff roll on runway
    INITIAL_CLIMB,      // Initial climb after takeoff (0 to 1500 ft AGL)
    CLIMB,              // Climb to cruise altitude
    CRUISE,             // Cruise flight
    DESCENT,            // Descent from cruise altitude
    APPROACH,           // Approach phase for landing
    LANDING,            // Landing phase
    ROLLOUT,            // Landing rollout
    EMERGENCY,          // Emergency procedures active
    GO_AROUND,          // Go around procedure after aborted landing
    MANUAL              // Manual flight phase
};

constexpr bool isValidFlightPhase(FlightPhase phase) noexcept {
    switch (phase) {
        case FlightPhase::TAXI:
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::INITIAL_CLIMB:
        case FlightPhase::CLIMB:
        case FlightPhase::CRUISE:
        case FlightPhase::DESCENT:
        case FlightPhase::APPROACH:
        case FlightPhase::LANDING:
        case FlightPhase::ROLLOUT:
        case FlightPhase::EMERGENCY:
        case FlightPhase::GO_AROUND:
        case FlightPhase::MANUAL:
            return true;
        default:
            return false;
    }
}

/**
 * @brief Environmental conditions affecting sensor performance and filter tuning
 */
enum class EnvironmentalCondition {
    CALM,               // Calm conditions - minimal turbulence
    LIGHT_TURBULENCE,   // Light turbulence - minor atmospheric disturbances
    MODERATE_TURBULENCE,// Moderate turbulence - noticeable atmospheric disturbances
    SEVERE_TURBULENCE,  // Severe turbulence - significant atmospheric disturbances
    ICING,              // Icing conditions - may affect sensor performance
    PRECIPITATION,      // Rain/snow conditions affecting sensors
    HIGH_WIND,          // High wind conditions
    THERMAL_ACTIVITY,   // Thermal updrafts/downdrafts
    UNKNOWN             // Conditions not determined
};

/**
 * @brief Enum for different autopilot modes
 */
enum class AutopilotMode {
    NONE,               // No autopilot engaged
    ALTITUDE_HOLD,      // Maintain current altitude
    HEADING_HOLD,       // Maintain current heading
    APPROACH,           // Approach mode for landing
    GO_AROUND,          // Go around mode
    CLIMB,              // Climb to target altitude
    DESCENT,            // Descend to target altitude
    LNAV,               // Lateral Navigation FMS flight plan following
    VNAV,               // Vertical Navigation FMS vertical profile following
    LNAV_VNAV,          // Combined lateral and vertical FMS navigation
    APPROACH_LNAV,      // Approach mode with FMS lateral navigation
    APPROACH_VNAV,      // Approach mode with FMS vertical navigation
    AUTOLAND,           // Autoland mode for CAT III operations
    LANDING,            // Landing mode during flare and touchdown
    ROLLOUT,            // Rollout mode after touchdown
    EMERGENCY_DESCENT,  // Automatic emergency descent mode
    WINDSHEAR_ESCAPE,   // Windshear escape guidance mode
    VERTICAL_SPEED,     // Vertical speed hold mode
    VS = VERTICAL_SPEED,// Alias for vertical speed mode
    FLIGHT_LEVEL_CHANGE,// Flight level change mode (FLC)
    FLCH = FLIGHT_LEVEL_CHANGE, // Alias for flight level change
    NAVIGATION,         // Basic navigation mode (NAV)
    FPA,                // Flight path angle mode
    IAS_MACH_HOLD,      // Indicated airspeed / Mach hold mode
    SPEED,              // Speed mode (general)
    NUM_MODES           // Must be last, used for iteration
};

struct AutopilotModeAxes {
    bool lateral = false;
    bool vertical = false;
};

constexpr AutopilotModeAxes getAutopilotModeAxes(AutopilotMode mode) noexcept {
    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::NAVIGATION:
        case AutopilotMode::LNAV:
        case AutopilotMode::ROLLOUT:
            return {true, false};
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
        case AutopilotMode::VNAV:
        case AutopilotMode::EMERGENCY_DESCENT:
        case AutopilotMode::VERTICAL_SPEED:
        case AutopilotMode::FLIGHT_LEVEL_CHANGE:
        case AutopilotMode::FPA:
        case AutopilotMode::IAS_MACH_HOLD:
        case AutopilotMode::SPEED:
            return {false, true};
        case AutopilotMode::APPROACH:
        case AutopilotMode::GO_AROUND:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::AUTOLAND:
        case AutopilotMode::LANDING:
        case AutopilotMode::WINDSHEAR_ESCAPE:
            return {true, true};
        case AutopilotMode::NONE:
        case AutopilotMode::NUM_MODES:
            return {false, false};
    }

    return {false, false};
}

// Armed selections can wait independently. A coupled active mode must
// control both axes, and the primary mode must be one of the active selections.
constexpr bool areAutopilotModeAxesValid(
    AutopilotMode vertical, AutopilotMode lateral,
    AutopilotMode armed_vertical, AutopilotMode armed_lateral,
    std::optional<AutopilotMode> primary = std::nullopt) noexcept {
    const auto vertical_axes = getAutopilotModeAxes(vertical);
    const auto lateral_axes = getAutopilotModeAxes(lateral);
    if ((vertical != AutopilotMode::NONE && !vertical_axes.vertical) ||
        (lateral != AutopilotMode::NONE && !lateral_axes.lateral) ||
        (armed_vertical != AutopilotMode::NONE && !getAutopilotModeAxes(armed_vertical).vertical) ||
        (armed_lateral != AutopilotMode::NONE && !getAutopilotModeAxes(armed_lateral).lateral)) {
        return false;
    }
    if (vertical != lateral && (vertical_axes.lateral || lateral_axes.vertical)) {
        return false;
    }
    if (!primary) return true;
    if (*primary == AutopilotMode::NONE) {
        return vertical == AutopilotMode::NONE && lateral == AutopilotMode::NONE;
    }
    return *primary == vertical || *primary == lateral;
}

/**
 * @brief Enum for development assurance levels as per DO-178C
 */
enum class DAL {
    A,  // Catastrophic failure condition
    B,  // Hazardous failure condition
    C,  // Major failure condition
    D,  // Minor failure condition
    E   // No safety effect
};

/**
 * @brief Annunciation type for different display types
 */
enum class AnnunciationType {
    VISUAL_PFD,                     // Primary Flight Display visual annunciation
    VISUAL_ND,                      // Navigation Display visual annunciation
    VISUAL_EICAS,                   // EICAS/ECAM display annunciation
    VISUAL_DISPLAY = VISUAL_PFD,    // Alias for cockpit display annunciation
    AURAL_ALERT,                    // Audio alert/chime
    AURAL = AURAL_ALERT,            // Alias for AURAL_ALERT
    STATUS_LIGHT,                   // Status indicator light
    STATUS = STATUS_LIGHT,          // Alias for STATUS_LIGHT
    TEXT_MESSAGE,                   // Text message on display
    TACTILE_FEEDBACK,               // Tactile feedback (stick shaker, etc.)
    COMBINED                        // Combined visual and aural
};

/**
 * @brief Priority levels for annunciations following DO-178C guidelines
 */
enum class AnnunciationPriority {
    CRITICAL,           // Critical safety alerts (immediate display required)
    WARNING,            // Warning level (high priority)
    CAUTION,            // Caution level (medium priority)
    ADVISORY,           // Advisory/informational (low priority)
    STATUS              // Status information (lowest priority)
};

/**
 * @brief Aircraft attitude representation
 */
struct Attitude {
    Degrees pitch = 0.0;    // Pitch angle in degrees
    Degrees roll = 0.0;     // Roll angle in degrees
    Degrees yaw = 0.0;      // Yaw angle in degrees

    Degrees getYawDeg() const { return yaw; }
    void setYawDeg(Degrees value) { yaw = value; }
};

/**
 * @brief Wind conditions for tracking accuracy validation
 */
struct WindConditions {
    Knots wind_speed = 0.0;          // Wind speed in knots
    Degrees wind_direction = 0.0;    // Wind direction in degrees
    Knots crosswind_component = 0.0; // Crosswind component in knots
    Knots headwind_component = 0.0;  // Headwind/tailwind component in knots
    double gust_factor = 0.0;        // Gust factor (1.0 = no gusts)
};

/**
 * @brief Geographic position representation
 */
struct GeoPosition {
    double latitude = 0.0;              // Latitude in degrees
    double longitude = 0.0;             // Longitude in degrees
    Feet altitude = 0.0;                // Altitude in feet MSL
};

/**
 * @brief Weather data structure for autoland operations
 */
struct WeatherData {
    Knots wind_speed = 0.0;             // Wind speed in knots
    Degrees wind_direction = 0.0;       // Wind direction in degrees
    Knots crosswind_component = 0.0;    // Crosswind component in knots
    Knots tailwind_component = 0.0;     // Tailwind component in knots
    double visibility = 10000.0;        // Visibility in meters
    double runway_contamination = 0.0;  // Runway contamination (0.0-1.0)
    bool precipitation = false;         // Precipitation present
    bool icing_conditions = false;      // Icing conditions present
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Sensor status structure for tracking sensor validity
 *
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [FR-SIF-06] Flag invalid or spurious sensor data
 * @requirement [FR-SIF-07] Trigger fallback data sources or pilot alerts
 */
struct SensorStatus {
    // AOA sensor validity - tracks individual AOA sensors for redundancy
    bool aoa_primary_valid = true;      // Primary AOA sensor valid
    bool aoa_secondary_valid = true;    // Secondary AOA sensor valid
    bool aoa_tertiary_valid = false;    // Tertiary AOA sensor valid (if installed)
    bool aoa_computed_valid = false;    // Computed/synthetic AOA available

    bool aoa_primary_reading_available = false;   // Set when the primary channel reports a value
    bool aoa_secondary_reading_available = false; // Set when the secondary channel reports a value
    bool aoa_tertiary_reading_available = false;  // Set when the tertiary channel reports a value
    std::string aoa_primary_sensor_id;
    std::string aoa_secondary_sensor_id;
    std::string aoa_tertiary_sensor_id;
    TimePoint aoa_primary_timestamp{};
    TimePoint aoa_secondary_timestamp{};
    TimePoint aoa_tertiary_timestamp{};

    // Triplex AOA sensor values for voting per SR-SP-05
    // @requirement [SR-SP-05] Redundant AoA sensing for stall detection
    double aoa_primary_deg = 0.0;       // Primary AOA sensor reading (degrees)
    double aoa_secondary_deg = 0.0;     // Secondary AOA sensor reading (degrees)
    double aoa_tertiary_deg = 0.0;      // Tertiary AOA sensor reading (degrees)
    double aoa_computed_deg = 0.0;      // Computed/synthetic AOA value (degrees)

    // AOA sensor quality factors for weighted voting (0.0 to 1.0)
    double aoa_primary_quality = 1.0;   // Primary sensor quality factor
    double aoa_secondary_quality = 1.0; // Secondary sensor quality factor
    double aoa_tertiary_quality = 0.0;  // Tertiary sensor quality factor

    // Airspeed sensor validity
    bool airspeed_primary_valid = true;   // Primary airspeed sensor valid
    bool airspeed_secondary_valid = true; // Secondary airspeed sensor valid
    bool airspeed_standby_valid = true;   // Standby airspeed indicator valid

    bool airspeed_standby_installed = true;
    bool independent_quality_available = false;
    double airspeed_primary_quality = 1.0;
    double airspeed_secondary_quality = 1.0;

    // NaN means an individual airspeed channel value was not supplied.
    double airspeed_primary_kts = std::numeric_limits<double>::quiet_NaN();
    double airspeed_secondary_kts = std::numeric_limits<double>::quiet_NaN();
    double airspeed_standby_kts = std::numeric_limits<double>::quiet_NaN();

    // Aggregate validity flags
    bool any_aoa_valid = true;          // At least one AOA source valid
    bool all_aoa_invalid = false;       // All AOA sensors declared invalid
    bool any_airspeed_valid = true;     // At least one airspeed source valid

    // Sensor degradation indicators
    bool aoa_degraded = false;          // AOA data quality degraded
    bool airspeed_degraded = false;     // Airspeed data quality degraded

    bool hasValidStandbyAirspeed() const {
        return airspeed_standby_installed && airspeed_standby_valid;
    }

    struct AoAChannel {
        bool& valid;
        bool& reading_available;
        std::string& sensor_id;
        double& value;
        double& quality;
        TimePoint& timestamp;

        void clear() const {
            valid = false;
            reading_available = false;
            sensor_id.clear();
            value = 0.0;
            quality = 0.0;
            timestamp = {};
        }
    };

    std::array<AoAChannel, 3> physicalAoAChannels() & {
        return {{
            {aoa_primary_valid, aoa_primary_reading_available, aoa_primary_sensor_id,
             aoa_primary_deg, aoa_primary_quality, aoa_primary_timestamp},
            {aoa_secondary_valid, aoa_secondary_reading_available, aoa_secondary_sensor_id,
             aoa_secondary_deg, aoa_secondary_quality, aoa_secondary_timestamp},
            {aoa_tertiary_valid, aoa_tertiary_reading_available, aoa_tertiary_sensor_id,
             aoa_tertiary_deg, aoa_tertiary_quality, aoa_tertiary_timestamp}
        }};
    }

    int countValidPhysicalAoASensors() const {
        int identified_count = 0;
        bool unknown_sensor_valid = false;
        bool primary_identified = aoa_primary_valid &&
                                  !aoa_primary_sensor_id.empty();
        bool secondary_identified = aoa_secondary_valid &&
                                    !aoa_secondary_sensor_id.empty();

        if (aoa_primary_valid) {
            if (primary_identified) {
                ++identified_count;
            } else {
                unknown_sensor_valid = true;
            }
        }

        if (aoa_secondary_valid) {
            if (!secondary_identified) {
                unknown_sensor_valid = true;
            } else if (!primary_identified ||
                       aoa_secondary_sensor_id != aoa_primary_sensor_id) {
                ++identified_count;
            }
        }

        if (aoa_tertiary_valid) {
            if (aoa_tertiary_sensor_id.empty()) {
                unknown_sensor_valid = true;
            } else if ((!primary_identified ||
                        aoa_tertiary_sensor_id != aoa_primary_sensor_id) &&
                       (!secondary_identified ||
                        aoa_tertiary_sensor_id != aoa_secondary_sensor_id)) {
                ++identified_count;
            }
        }

        return identified_count > 0 ? identified_count
                                    : static_cast<int>(unknown_sensor_valid);
    }

    // Timestamp of last validity update
    TimePoint last_update = std::chrono::steady_clock::now();

    /**
     * @brief Update aggregate validity flags based on individual sensor status
     */
    void updateAggregateStatus() {
        any_aoa_valid = aoa_primary_valid || aoa_secondary_valid ||
                        aoa_tertiary_valid || aoa_computed_valid;
        all_aoa_invalid = !any_aoa_valid;
        any_airspeed_valid = airspeed_primary_valid || airspeed_secondary_valid ||
                            hasValidStandbyAirspeed();
        last_update = std::chrono::steady_clock::now();
    }
};

enum class SensorDataOrigin : uint8_t {
    DIRECT_SENSOR_CHANNEL,
    VALIDATED_SENSOR_SELECTION,
    FUSED_STATE_ESTIMATE
};

/**
 * @brief Aircraft state including attitude, angular rates, accelerations, position, and velocity
 */
struct AircraftState {
    SensorDataOrigin origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    TimePoint timestamp = std::chrono::steady_clock::now(); // State sample timestamp
    Attitude attitude;                  // Current aircraft attitude
    DegreesPerSecond pitch_rate = 0.0;  // Pitch rate in degrees per second
    DegreesPerSecond roll_rate = 0.0;   // Roll rate in degrees per second
    DegreesPerSecond yaw_rate = 0.0;    // Yaw rate in degrees per second
    double nx = 0.0;                    // Acceleration in x-axis (g)
    double ny = 0.0;                    // Acceleration in y-axis (g)
    double nz = 1.0;                    // Total signed normal load in g, with 1 g in level flight
    Knots airspeed = 0.0;               // Indicated airspeed in knots
    Feet altitude = 0.0;                // Barometric altitude in feet
    Degrees angle_of_attack = 0.0;      // Angle of attack in degrees
    DegreesPerSecond aoa_rate_deg_per_sec = 0.0;  // Angle of attack rate in degrees per second
    Degrees sideslip_angle = 0.0;       // Sideslip angle in degrees
    
    // Enhanced state for advanced fault detection and Kalman filtering
    double position_x = 0.0;            // Earth centered Earth fixed X position in meters
    double position_y = 0.0;            // Earth centered Earth fixed Y position in meters
    double position_z = 0.0;            // Earth centered Earth fixed Z position in meters
    bool position_ecef_valid = false;
    double velocity_x = 0.0;            // North velocity in meters per second
    double velocity_y = 0.0;            // East velocity in meters per second
    double velocity_z = 0.0;            // Down velocity in meters per second
    
    // Additional fields for autoland system
    Feet radar_altitude = 0.0;          // Radar altitude in feet AGL
    double vertical_speed = 0.0;        // Vertical speed in feet per minute
    Knots ground_speed = 0.0;           // Ground speed in knots
    Degrees track = 0.0;                // Ground track in degrees
    Degrees heading = 0.0;              // Magnetic heading in degrees
    FlightPhase flight_phase = FlightPhase::CRUISE;  // Current flight phase
    Knots airspeed_reference = 0.0;     // Reference airspeed (Vref) in knots
    bool on_ground = false;             // Aircraft on ground
    bool gear_down = false;             // Landing gear down and locked
    bool flaps_configured = false;      // Flaps in landing configuration
    bool aircraft_configuration_required = false;
    bool aircraft_configuration_valid = false;
    TimePoint aircraft_configuration_timestamp{};
    GeoPosition position;               // Geographic position
    
    // Configuration-dependent parameters for dynamic envelope protection
    double flap_position_deg = 0.0;     // Flap position in degrees (0=clean, max depends on aircraft)
    double slat_position_deg = 0.0;     // Slat position in degrees (0=retracted)
    double weight_kg = 0.0;             // Current aircraft weight in kg
    double weight_lbs = 0.0;            // Current aircraft weight in lbs
    double center_of_gravity_pct = 25.0; // Center of gravity as % of mean aerodynamic chord (MAC)
    double cg_mac = 25.0;               // Center of gravity as % MAC (alias)
    double mach_number = 0.0;           // Current Mach number for MMO calculations
    bool gear_extended = false;         // Landing gear extended (different from gear_down which indicates locked)
    bool gear_in_transit = false;
    double thrust_setting_pct = 0.0;    // Engine thrust setting as percentage (0-100%)

    // Additional state parameters for stall protection and envelope monitoring
    double temperature_c = 15.0;        // Outside air temperature in Celsius
    double bank_angle = 0.0;            // Bank angle in degrees (same as attitude.roll)
    double load_factor_g = 1.0;         // Alias for the total normal load in nz
    double vertical_acceleration = 0.0; // Vertical acceleration in g
    int num_engines_operating = 2;      // Number of engines currently operating
    double wind_crosswind_kt = 0.0;     // Crosswind component in knots

    // Environmental hazard detection flags
    EnvironmentalCondition environmental_condition = EnvironmentalCondition::CALM;  // Current environmental condition for turbulence assessment
    bool icing_detected = false;        // Icing conditions detected
    bool windshear_detected = false;    // Windshear/microburst detected
    bool heavy_rain = false;            // Heavy precipitation detected
    double gust_intensity = 0.0;        // Wind gust intensity (0.0-1.0)
    double sensor_degradation = 0.0;    // Sensor accuracy degradation (0.0-1.0)
    double system_health = 1.0;         // Overall system health (1.0=healthy, 0.0=degraded)

    // Extended configuration for dynamic margin adjustment
    bool flaps_extended = false;        // Flaps extended indicator
    int flap_position = 0;              // Flap detent position (0=clean, 1-5=extended)
    double weight = 0.0;                // Current aircraft weight in kg
    double cg_position = 25.0;          // CG position as % MAC

    // Computed reference speeds for current configuration
    Knots vref_landing = 0.0;           // Landing reference speed (1.3 * Vs)
    Knots vstall_current = 0.0;         // Current stall speed based on weight/config
    Knots vfe_current = 0.0;            // Maximum flap extended speed for current flap setting
    Knots vle = 0.0;                    // Maximum landing gear extended speed
    Knots vlo_extend = 0.0;             // Maximum landing gear operating speed (extension)
    Knots vlo_retract = 0.0;            // Maximum landing gear operating speed (retraction)
    Knots vmo = 350.0;                  // Maximum operating speed (VMO) for envelope protection

    // Sensor status for fallback mechanism activation
    // @requirement [DR-SP-04] AoA based stall warning with airspeed backup
    SensorStatus sensor_status;

    // Mode engagement interlock precondition fields (SR-AFDM-06)
    // These fields support the mode engagement interlock system's precondition validation
    bool nav_valid = false;                     // Navigation source valid (FMS guidance available)
    bool localizer_captured = false;            // ILS localizer signal captured
    bool glideslope_captured = false;           // ILS glideslope signal captured
    bool approach_captured = false;             // Approach guidance captured
    bool engine_operating = true;               // At least one engine operating normally
    bool envelope_protection_active = false;    // Flight envelope protection currently active
    uint32_t sensor_validity_flags = 0xFFFF;    // Bitfield of valid sensors
    Feet radio_altitude = 0.0;                  // Radio altimeter reading in feet AGL

    // Pilot control input positions for override detection
    double control_column_position = 0.0;       // Control column position (normalized: -1.0 to 1.0)
    double control_wheel_position = 0.0;        // Control wheel position (normalized: -1.0 to 1.0)

    // A fused estimate represents the newest sample but expires with the oldest.
    TimePoint oldest_contributing_sample{};
    bool track_valid = false; // North is a valid measured track, distinct from missing data.
    bool normal_acceleration_valid = true;

    bool hasCapturedILS() const noexcept {
        return !on_ground && nav_valid && localizer_captured && glideslope_captured;
    }

    static bool normalLoadInSensorRange(double load_g) noexcept {
        return load_g >= -3.0 && load_g <= 6.0;
    }

    double normalLoadFactorG() const noexcept {
        if (!normal_acceleration_valid) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        // Older inputs can populate only load_factor_g and leave nz at its default.
        if ((!std::isfinite(nz) || nz == 1.0) &&
            std::isfinite(load_factor_g) && load_factor_g != 1.0) {
            return load_factor_g;
        }
        return nz;
    }
};

struct StallProtectionThresholds {
    bool valid = false;
    TimePoint state_timestamp{};
    TimePoint configuration_timestamp{};
    double critical_aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double warning_aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double protection_aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double stall_speed_knots = std::numeric_limits<double>::quiet_NaN();
};

/**
 * @brief Control surface commands from the flight control system
 */
struct ControlCommands {
    double elevator = 0.0;   // Normalized elevator command. Positive reduces angle of attack.
    double aileron = 0.0;    // Aileron command (-1.0 to 1.0)
    double rudder = 0.0;     // Rudder command (-1.0 to 1.0)
    double throttle = 0.0;   // Throttle command (0.0 to 1.0)
    double pitch = 0.0;      // Pitch angle command in degrees
    double roll = 0.0;       // Roll angle command in degrees
    double yaw = 0.0;        // Yaw angle command in degrees

    // Trim commands for runaway control detection (DR-FCC-03)
    double pitch_trim = 0.0;    // Pitch trim command (-1.0 to 1.0)
    double yaw_trim = 0.0;      // Yaw/rudder trim command (-1.0 to 1.0)
    double elevator_trim = 0.0; // Elevator trim command (-1.0 to 1.0)
    double aileron_trim = 0.0;  // Aileron trim command (-1.0 to 1.0)
    double rudder_trim = 0.0;   // Rudder trim command (-1.0 to 1.0)

    // Secondary surface commands
    double flaps = 0.0;         // Flap position command (0.0 to 1.0)
    double gear = 0.0;          // Landing gear command (0.0 = up, 1.0 = down)
    double speedbrake = 0.0;    // Speedbrake command (0.0 to 1.0)
    double spoilers = 0.0;      // Spoiler command (0.0 to 1.0)

    // Rate commands for constraint enforcement
    double pitch_rate_command = 0.0;     // Pitch rate command in deg/s
    double roll_rate_command = 0.0;      // Roll rate command in deg/s
    double yaw_rate_command = 0.0;       // Yaw rate command in deg/s
    double speed_change_command = 0.0;   // Speed change command in kts/s

    // Angle commands for integrity validation
    double pitch_angle_command = 0.0;    // Commanded pitch angle in degrees
    double bank_angle_command = 0.0;     // Commanded bank angle in degrees

    bool valid = false;      // Commands are valid
};

inline double elevatorFromPitchDemand(
    double nose_up_demand, double limit = 1.0) noexcept {
    return std::clamp(-nose_up_demand, -limit, limit);
}

/**
 * @brief Pilot control inputs for override and runaway detection
 *
 * Used by RunawayControlAnalyzer to distinguish between pilot-commanded
 * and uncommanded control surface movements per DR-FCC-03.
 */
struct ControlInputs {
    double pitch = 0.0;      // Pilot pitch input (-1.0 to 1.0)
    double roll = 0.0;       // Pilot roll input (-1.0 to 1.0)
    double yaw = 0.0;        // Pilot yaw input (-1.0 to 1.0)
    double pitch_trim = 0.0; // Pilot pitch trim input (-1.0 to 1.0)
    double yaw_trim = 0.0;   // Pilot yaw trim input (-1.0 to 1.0)
    double throttle = 0.0;   // Pilot throttle input (0.0 to 1.0)
    bool autopilot_disconnect_pressed = false;  // AP disconnect button pressed
    bool trim_interrupt_pressed = false;        // Trim interrupt switch pressed
    TimePoint timestamp = std::chrono::steady_clock::now();
};

// Forward declarations
class WeatherRadarSensor;

/**
 * @brief Weather cell structure for weather radar data
 */
struct WeatherCell {
    double range_nm;           // Range to weather cell in nautical miles
    double azimuth_deg;        // Azimuth angle in degrees (0 = nose)
    double elevation_deg;      // Elevation angle in degrees
    int intensity_level;       // Weather intensity (0-7, 0=clear, 7=extreme)
    bool turbulence_detected;  // Turbulence indication
    double cell_top_altitude_ft;  // Top of weather cell altitude in feet
    double cell_base_altitude_ft; // Base of weather cell altitude in feet
};

/**
 * @brief Weather radar data structure
 */
struct WeatherRadarData {
    std::vector<WeatherCell> weather_cells;
    std::string radar_mode = "WEATHER";
    double radar_range_nm = 160.0;    // Radar range in nautical miles
    Degrees radar_tilt = 0.0;         // Radar tilt angle in degrees
    bool weather_hazard_on_path = false;
    int max_intensity_ahead = 0;      // Max weather intensity ahead (0-7)
};

/**
 * @brief Radio altimeter data structure
 */
struct RadioAltimeterData {
    Feet radio_altitude = 0.0;           // Radio altitude in feet AGL
    double radio_altitude_rate = 0.0;    // Rate of change in feet per minute
    bool in_valid_range = false;         // Within valid measurement range
    double measurement_confidence = 0.0; // Confidence level (0.0-1.0)
    bool at_decision_height = false;     // At or below decision height
    bool ground_proximity_warning = false; // Ground proximity warning active
};

/**
 * @brief Windshear detection data structure
 */
struct WindshearDetectionData {
    int severity = 0;                    // Windshear severity (0-3)
    double intensity_knots = 0.0;        // Windshear intensity in knots
    double gradient_per_100ft = 0.0;     // Wind gradient per 100 feet
    Degrees wind_direction = 0.0;        // Wind direction where shear detected
    double distance_nm = 0.0;            // Distance to windshear in nautical miles
    double altitude_agl_ft = 0.0;        // Altitude AGL where shear detected
    bool microburst_detected = false;    // Microburst indication
    bool wind_gusts_detected = false;    // Wind gust indication
    bool warning_active = false;         // Windshear warning active
    bool caution_active = false;         // Windshear caution active
    std::string escape_guidance = "";    // Escape maneuver guidance
};

struct SensorSourceQuality {
    std::string source_id;
    double quality_factor = 0.0;
    bool valid = false;
};

struct SensorFusionMetadata {
    std::string source_id;
    std::vector<std::string> contributing_sources;
    std::vector<std::string> rejected_sources;
    std::vector<SensorSourceQuality> source_quality;
    double quality_factor = 0.0;
    double confidence = 0.0;
    double uncertainty = 0.0;
    bool valid = false;
    bool degraded = false;
    bool unresolved_disagreement = false;
    SensorDataOrigin origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    TimePoint fusion_time{};
};

/**
 * @brief Sensor data structure including flags for validity
 */
struct SensorData {
    AircraftState state;     // Current aircraft state from sensors
    bool airspeed_valid = false;
    bool altitude_valid = false;
    bool attitude_valid = false;
    bool aoa_valid = false;
    bool sideslip_valid = false;
    bool rates_valid = false;
    bool gps_valid = false;
    bool inertial_velocity_valid = false;

    // Direct accessor fields for sensor accuracy validation (DR-SIF-01)
    Knots airspeed_knots = 0.0;          // Airspeed in knots
    Feet altitude_ft = 0.0;              // Altitude in feet
    Attitude attitude;                   // Attitude (roll, pitch, yaw)
    double gps_latitude_deg = 0.0;       // GPS latitude in degrees
    double gps_longitude_deg = 0.0;      // GPS longitude in degrees
    Degrees aoa_deg = 0.0;               // Angle of attack in degrees
    
    // New sensor data for weather radar, radio altimeter, and windshear detection
    WeatherRadarData weather_radar;
    bool weather_radar_valid = false;
    
    RadioAltimeterData radio_altimeter;
    bool radio_altimeter_valid = false;
    
    WindshearDetectionData windshear_detection;
    bool windshear_detection_valid = false;

    // Temperature sensor validity (required for DR-SIF-01 temperature-dependent covariance tuning)
    bool temperature_valid = false;

    TimePoint timestamp = std::chrono::steady_clock::now();

    // Generic sensor value for comparison framework operations
    double value = 0.0;

    // Sensor quality metrics for health prediction
    double signalQuality = 1.0;
    double noiseLevel = 0.0;

    SensorDataOrigin origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    SensorFusionMetadata fusion_metadata;
    double gps_horizontal_accuracy_meters = 0.0;
    bool gps_horizontal_accuracy_valid = false;

    // Optional common clock onset supplied by hardware diagnostics or fault injection
    std::optional<TimePoint> fault_occurrence_time;
};

struct FusedStateSnapshot {
    AircraftState state;
    SensorFusionMetadata metadata;
};

struct AircraftStatePublication {
    AircraftState state;
    SensorFusionMetadata metadata;
    uint64_t sequence_number = 0;
    TimePoint published_at{};
};

/**
 * @brief Status code for function returns
 */
enum class StatusCode {
    SUCCESS,                      // Operation completed successfully
    OK = SUCCESS,                 // Alias for SUCCESS
    ERROR_GENERAL,
    ERROR_TIMEOUT,
    ERROR_INVALID_PARAMETER,
    ERROR_HARDWARE_FAILURE,
    ERROR_SENSOR_FAILURE,
    ERROR_NOT_INITIALIZED,
    ERROR_NOT_SUPPORTED,
    ERROR_TIMING_VIOLATION,       // Timing constraint violation (DO-178C compliance)
    ERROR_TOO_FREQUENT,           // Request rate limiting violation
    ERROR_INSUFFICIENT_REDUNDANCY, // Insufficient sensor redundancy for safe operation
    ERROR_SELF_TEST_FAILURE,      // Built-in self-test failure
    ERROR_ALREADY_EXISTS,         // Resource already exists
    ERROR_NOT_FOUND,              // Resource not found
    INVALID_ARGUMENT,             // Invalid argument provided
    ERROR_MEMORY_ALLOCATION_FAILED, // Memory allocation failure
    ERROR_BIT_FAILURE,            // Built in test failure
    ERROR_PREFLIGHT_CHECK_FAILED, // Preflight check failure

    // Additional status codes for Flight Envelope Protection
    LIMIT_EXCEEDED,               // Flight envelope limit exceeded
    WARNING,                      // Warning condition detected
    
    // Additional status codes for Autoland System
    FAILURE,                      // General failure
    INVALID_DATA,                 // Invalid data received
    INVALID_MODE,                 // Invalid mode requested
    SIGNAL_WEAK,                  // Signal strength too weak
    NOT_INITIALIZED,              // System not initialized
    SYSTEM_FAULT,                 // System fault detected
    ERROR_INVALID_STATE,          // Invalid state for operation
    ERROR_ACCESS_DENIED,          // Access denied
    
    // I/O error for sensor and file operations
    IO_ERROR,

    // Aliases for consistency with FEP implementation
    SELF_TEST_FAILED = ERROR_SELF_TEST_FAILURE,
    INVALID_PARAMETER = ERROR_INVALID_PARAMETER,
    ALREADY_EXISTS = ERROR_ALREADY_EXISTS,
    NOT_FOUND = ERROR_NOT_FOUND,
    NOT_IMPLEMENTED = ERROR_NOT_SUPPORTED,

    // Additional status codes for reliability tracking and file I/O
    FILE_WRITE_ERROR,             // File write operation failed
    FILE_READ_ERROR,              // File read operation failed
    FILE_NOT_FOUND,               // File not found at specified path
    FILE_PARSE_ERROR,             // File parsing failed
    ALREADY_INITIALIZED,          // System already initialized

    // Aliases for reliability tracking compatibility
    COMPONENT_ALREADY_EXISTS = ALREADY_EXISTS,
    COMPONENT_NOT_FOUND = NOT_FOUND,
    FAILURE_EVENT_NOT_FOUND = NOT_FOUND,

    // Additional status codes for MC/DC coverage reporting
    NULL_POINTER,                 // Null pointer passed to function
    CONFIGURATION_ERROR,          // Configuration error detected
    INVALID_CONFIGURATION,        // Invalid configuration data
    NOT_ACTIVE,                   // Operation not active
    ALREADY_ACTIVE,               // Operation already active
    ALREADY_RUNNING,              // Operation already running
    INITIALIZATION_FAILED,        // Initialization failed
    OPERATION_FAILED,             // Operation failed
    FILE_ERROR,                   // File I/O error

    // Additional status codes for certification evidence database
    DATABASE_ERROR,               // Database operation failed
    VALIDATION_FAILED,            // Validation check failed
    BACKUP_FAILED,                // Database backup operation failed
    RESTORE_FAILED,               // Database restore operation failed

    // Additional status codes for mode status integrity validation (SR-AFDM-05)
    ERROR_CHECKSUM_MISMATCH,      // CRC or checksum validation failed
    ERROR_INTEGRITY_VIOLATION,    // Data integrity violation detected
    ERROR_SEQUENCE_GAP,           // Missing messages in sequence
    ERROR_SEQUENCE_DUPLICATE,     // Duplicate sequence number detected
    ERROR_DATA_STALE,             // Data is too old
    ERROR_DATA_INVALID,           // Data validation failed
    ERROR_TIMESTAMP_INVALID,      // Timestamp validation failed
    ERROR_VERSION_MISMATCH,       // Protocol version mismatch
    ERROR_INVALID_SOURCE,         // Invalid source system
    ERROR_INVALID_MODE,           // Invalid mode value
    ERROR_MODE_MISMATCH,          // Mode status mismatch between systems
    ERROR_QUEUE_FULL,             // Message queue is full
    NO_CONNECTION,                // No connection available
    ALREADY_STARTED,              // Already started
    NOT_STARTED,                  // Not started
    QUEUE_FULL,                   // Queue is full
    NOT_CONFIGURED,               // Required integration is not configured
    RESOURCE_LIMIT_EXCEEDED       // Configured resource limit was exceeded
};

} // namespace ap

#endif // AP_TYPES_H
