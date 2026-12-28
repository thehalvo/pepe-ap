#ifndef AIRCRAFT_CONFIGURATION_H
#define AIRCRAFT_CONFIGURATION_H

#include "ap_types.h"
#include <array>
#include <cstddef>
#include <string>
#include <memory>
#include <map>
#include <optional>
#include <vector>

namespace ap {

inline constexpr double REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS = 5.0;
inline constexpr Degrees ACTUATOR_COMMAND_RESOLUTION_DEG = 0.1;

/**
 * @brief Aircraft type identifiers
 * 
 * Enum for supported aircraft types
 */
enum class AircraftType {
    GENERIC_NARROW_BODY,  // Generic narrow body commercial aircraft
    GENERIC_WIDE_BODY,    // Generic wide body commercial aircraft
    GENERIC_REGIONAL,     // Generic regional jet
    GENERIC_BUSINESS,     // Generic business jet
    GENERIC_COMMUTER,     // Generic commuter turboprop
    CUSTOM                // Custom aircraft configuration
};

/**
 * @brief PID controller gains structure
 * 
 * Contains P, I, and D gains for control systems
 */
struct PIDGains {
    double p_gain = 1.0;  // Proportional gain
    double i_gain = 0.0;  // Integral gain
    double d_gain = 0.0;  // Derivative gain
    double feed_forward = 0.0;
    double max_integral = 10.0;
};

constexpr std::size_t CONTROL_LAW_PHASE_COUNT = 7U;

struct ControlLawPhaseGains {
    PIDGains pitch_attitude;
    PIDGains roll_attitude;
    PIDGains yaw_damper;
    PIDGains altitude_hold;
    PIDGains heading_hold;
};

struct GainCalibrationMetadata {
    std::string aerodynamic_data_reference;
    std::string flight_test_data_reference;
    std::string validation_report_reference;
    std::string configuration_revision;
    bool flight_test_validated = false;
};

/**
 * @brief Value range with soft and hard limits
 * 
 * Defines a range with warning (soft) and protection (hard) limits
 */
struct LimitRange {
    double soft_limit = 0.0;  // Soft limit (warning)
    double hard_limit = 0.0;  // Hard limit (protection)
};

/**
 * @brief Flight envelope limits structure
 * 
 * Contains all flight envelope limits for an aircraft
 */
struct EnvelopeLimits {
    LimitRange min_speed_knots = {1.2 * 100.0, 1.1 * 100.0};  // Minimum speed limits
    LimitRange max_speed_knots = {340.0, 350.0};              // Maximum speed limits
    LimitRange max_aoa_deg = {8.0, 10.0};                     // Maximum angle of attack
    LimitRange min_aoa_deg = {-4.0, -5.0};                    // Minimum angle of attack
    LimitRange max_bank_angle_deg = {30.0, 35.0};             // Maximum bank angle
    LimitRange max_pitch_up_deg = {25.0, 30.0};               // Maximum pitch up angle
    LimitRange max_pitch_down_deg = {15.0, 20.0};             // Maximum pitch down angle
    LimitRange max_load_factor_g = {2.5, 3.0};                // Maximum load factor
    LimitRange min_load_factor_g = {-0.5, -1.0};              // Minimum load factor
    
    // DO-178C Section 4.2 specific parameters
    double vmo_overspeed_margin_knots = REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS; // Five knot VMO protection margin
    double aoa_control_accuracy_deg = 0.5;                    // ±0.5° AoA control accuracy requirement
    double max_operating_speed = 350.0;                       // VMO (Maximum Operating Speed)
};

struct FlapConfiguration {
    double position_deg = 0.0;
    Knots max_speed_knots = 350.0;
    Knots min_speed_knots = 210.0;
    double lift_coefficient_mult = 1.0;
    double drag_coefficient_mult = 1.0;
    std::string name = "CLEAN";
};

struct FlightEnvelopeParameters {
    double mmo = 0.82;
    Feet mach_crossover_altitude_ft = 28000.0;
    Knots vle = 280.0;
    Knots vlo_extend = 250.0;
    Knots vlo_retract = 235.0;
    double clean_max_lift_coefficient = 1.5;
    Degrees max_bank_angle_with_flaps_deg = 25.0;
    // Retained for existing aircraft files. The shared stall schedule determines flap and gear effects on AoA.
    double flap_aoa_increment_deg_per_flap_degree = 0.1;
    std::vector<FlapConfiguration> flap_configurations = {
        {0.0, 350.0, 210.0, 1.0, 1.0, "CLEAN"},
        {1.0, 300.0, 190.0, 1.1, 1.05, "FLAPS 1"},
        {5.0, 280.0, 170.0, 1.2, 1.15, "FLAPS 5"},
        {15.0, 240.0, 150.0, 1.4, 1.35, "FLAPS 15"},
        {20.0, 225.0, 145.0, 1.5, 1.45, "FLAPS 20"},
        {25.0, 210.0, 140.0, 1.6, 1.55, "FLAPS 25"},
        {30.0, 190.0, 135.0, 1.7, 1.7, "FLAPS 30"},
        {40.0, 175.0, 130.0, 1.8, 1.85, "FLAPS 40"}
    };
};

struct ApproachEnvelopeMargins {
    double pitch_margin_percent = 0.0;
    double bank_margin_percent = 0.0;
    double roll_rate_margin_dps = 0.0;
    double speed_margin_kts = 0.0;
    bool configured = false;
    bool aircraft_data_validated = false;
    std::string aircraft_data_reference;
    std::string validation_report_reference;
    std::string configuration_revision;
};

struct AoAResponseParameters {
    // These defaults describe the repository simulation and require aircraft calibration.
    double pitch_inertia_kg_m2 = 0.0;
    double trim_aoa_deg = 5.0;
    double pitch_moment_aoa_per_rad = -1.1459155902616465;
    double pitch_moment_elevator = -0.05;
    double pitch_damping_per_sec = 4.0;
    double lift_curve_slope_per_rad = 5.7;
    double prediction_horizon_sec = 1.0;
    double response_delay_sec = 0.06;
};

struct ControlSurfaceParameters {
    Degrees min_deflection_deg;
    Degrees max_deflection_deg;
    Degrees coefficient_deg;  // Magnitude per unit of normalized axis command
    DegreesPerSecond max_rate_deg_per_sec;
    Degrees max_deflection_at_max_load_deg;
};

struct ConventionalControlSurfaces {
    ControlSurfaceParameters elevator{-25.0, 25.0, 25.0, 15.0, 15.0};
    ControlSurfaceParameters aileron{-20.0, 20.0, 20.0, 20.0, 15.0};
    ControlSurfaceParameters rudder{-25.0, 25.0, 25.0, 15.0, 15.0};
    Degrees aileron_pitch_roll_coupling_deg = 0.01;
};

// The supplied actuator paths set the outer bounds for aircraft profiles.
inline constexpr ConventionalControlSurfaces CONVENTIONAL_SURFACE_LIMITS{};

/**
 * @brief Control law parameters structure
 * 
 * Contains control law parameters for pitch, roll, and yaw control
 */
struct ControlLawParameters {
    PIDGains pitch_attitude;         // Pitch attitude control gains
    PIDGains roll_attitude;          // Roll attitude control gains 
    PIDGains yaw_damper;             // Yaw damper control gains
    PIDGains altitude_hold;          // Altitude hold control gains
    PIDGains heading_hold;           // Heading hold control gains
    std::array<ControlLawPhaseGains, CONTROL_LAW_PHASE_COUNT> phase_gains{};
    bool phase_gains_valid = false;
    double max_pitch_rate_deg_s = 5.0; // Maximum pitch rate in degrees/second
    double max_roll_rate_deg_s = 10.0; // Maximum roll rate in degrees/second
    double max_yaw_rate_deg_s = 5.0;   // Maximum yaw rate in degrees/second
};

struct StallConfigurationData {
    double flap_position = 0.0;
    bool gear_extended = false;
    double stall_aoa_deg = 0.0;
    double stall_speed_factor = 1.0;
    double warning_margin_deg = 0.0;
    double protection_margin_deg = 0.0;
    double force_gradient_mult = 1.0;

    // Only unchanged fields in built in rows follow the aircraft baseline.
    // Rows supplied by the aircraft are absolute, even when values coincide.
    struct ThresholdReference {
        double stall_aoa_deg;
        double warning_margin_deg;
        double protection_margin_deg;
    };
    std::optional<ThresholdReference> inherited_thresholds = std::nullopt;
};

inline std::vector<StallConfigurationData> defaultStallConfigurationSchedule() {
    std::vector<StallConfigurationData> schedule = {
        {1.0, false, 13.5, 0.95, 3.0, 2.0, 1.05},
        {5.0, false, 13.0, 0.90, 3.0, 2.0, 1.1},
        {15.0, false, 12.5, 0.85, 3.0, 2.5, 1.2},
        {15.0, true, 12.2, 0.87, 3.0, 2.5, 1.25},
        {20.0, true, 11.5, 0.82, 3.5, 2.5, 1.3},
        {25.0, true, 11.0, 0.80, 4.0, 3.0, 1.4},
        {30.0, true, 10.6, 0.78, 3.5, 3.0, 1.5},
        {40.0, true, 9.55, 0.75, 3.5, 3.0, 1.6}
    };
    for (auto& row : schedule) {
        row.inherited_thresholds = StallConfigurationData::ThresholdReference{
            row.stall_aoa_deg, row.warning_margin_deg, row.protection_margin_deg};
    }
    return schedule;
}

/**
 * @brief Stall protection parameters structure
 * 
 * Contains parameters for stall protection
 */
struct StallProtectionParameters {
    static constexpr double DEFAULT_STALL_AOA_DEG = 14.0;
    static constexpr double DEFAULT_WARNING_MARGIN_DEG = 3.0;
    static constexpr double DEFAULT_PROTECTION_MARGIN_DEG = 2.0;

    double base_stall_aoa_deg = DEFAULT_STALL_AOA_DEG;
    double base_stall_speed_kts = 100.0;    // Base stall speed in knots (clean config, 1g)
    double warning_margin_deg = DEFAULT_WARNING_MARGIN_DEG;
    double protection_margin_deg = DEFAULT_PROTECTION_MARGIN_DEG;
    double nominal_max_aoa_rate_deg_per_sec = 2.0; // Default nominal AoA increase limit
    double nominal_max_deceleration_kts_per_sec = 4.0; // Default nominal deceleration limit
    double warning_annunciation_latency_sec = 0.5; // Maximum warning display delay
    double max_stick_shaker_intensity = 1.0; // Maximum stick shaker intensity
    double max_stick_pusher_force = 1.0;     // Maximum normalized stick pusher force command (0.0 to 1.0)
    double max_stick_pusher_force_newtons = 1.0; // Simulation default. Set the rated actuator force in newtons for aircraft use.
    double max_stick_pusher_pitch_rate_deg_per_sec = 5.0; // Simulation default pitch rate contribution at rated actuator force.
    std::vector<StallConfigurationData> configuration_schedule =
        defaultStallConfigurationSchedule();

    StallConfigurationData resolveConfiguration(StallConfigurationData row) const {
        if (const auto& reference = row.inherited_thresholds) {
            if (row.stall_aoa_deg == reference->stall_aoa_deg) {
                row.stall_aoa_deg += base_stall_aoa_deg - DEFAULT_STALL_AOA_DEG;
            }
            if (row.warning_margin_deg == reference->warning_margin_deg) {
                row.warning_margin_deg += warning_margin_deg - DEFAULT_WARNING_MARGIN_DEG;
            }
            if (row.protection_margin_deg == reference->protection_margin_deg) {
                row.protection_margin_deg += protection_margin_deg - DEFAULT_PROTECTION_MARGIN_DEG;
            }
            row.inherited_thresholds.reset();
        }
        return row;
    }
};

/**
 * @brief Autopilot mode parameters structure
 * 
 * Contains parameters for autopilot modes
 */
struct AutopilotModeParameters {
    double default_climb_rate_fpm = 1500.0;   // Default climb rate in feet per minute
    double default_descent_rate_fpm = 1000.0; // Default descent rate in feet per minute
    double default_turn_rate_deg_s = 3.0;     // Default turn rate in degrees per second
    double pilot_override_threshold = 0.3;    // Threshold for detecting pilot override
    double mode_transition_time_s = 1.0;      // Time for mode transitions in seconds
};

/**
 * @brief Performance metrics for certification requirements
 * 
 * Contains performance metrics for certification requirements
 */
struct PerformanceRequirements {
    double altitude_hold_accuracy_ft = 50.0;    // Altitude hold accuracy in feet
    double heading_hold_accuracy_deg = 2.0;     // Heading hold accuracy in degrees
    Milliseconds max_cycle_time_ms = 20.0;      // Maximum FCC cycle time in milliseconds
    Milliseconds max_latency_ms = 40.0;         // Maximum end-to-end latency
    Milliseconds max_mode_annunciation_ms = 500.0; // Maximum mode annunciation time
    Milliseconds mode_transition_time_ms = 1000.0; // Maximum mode transition time
    Milliseconds max_protection_response_ms = 200.0; // Maximum protection response time
};

/**
 * @brief Aircraft configuration structure
 * 
 * Contains all configuration parameters for an aircraft
 */
struct AircraftConfiguration {
    std::string name;                         // Aircraft configuration name
    AircraftType type = AircraftType::GENERIC_NARROW_BODY; // Aircraft type
    std::string aircraft_id;                  // Aircraft ID (tail number)
    
    // Aircraft physical parameters
    double mass_kg = 50000.0;                 // Aircraft mass in kg
    double mtow_kg = 79000.0;                 // Maximum takeoff weight in kg
    double mtow_lbs = 174165.0;               // Maximum takeoff weight in lbs
    double num_engines = 2;                   // Number of engines
    double wing_area_m2 = 120.0;              // Wing area in m^2
    double wing_span_m = 35.0;                // Wing span in m
    double mean_aerodynamic_chord_m = 4.0;    // Mean aerodynamic chord in m
    
    // System parameters
    EnvelopeLimits envelope_limits;           // Flight envelope limits
    FlightEnvelopeParameters flight_envelope_params;
    AoAResponseParameters aoa_response;
    ApproachEnvelopeMargins approach_envelope_margins;
    ControlLawParameters control_law_params;  // Control law parameters
    ConventionalControlSurfaces control_surfaces;
    GainCalibrationMetadata gain_calibration; // Gain calibration provenance
    StallProtectionParameters stall_params;   // Stall protection parameters
    AutopilotModeParameters mode_params;      // Autopilot mode parameters
    PerformanceRequirements performance_reqs; // Performance requirements

    // Flight performance parameters
    Feet cruise_altitude = 35000.0;           // Typical cruise altitude
    Feet max_altitude = 43000.0;              // Maximum operating altitude
    Knots max_speed = 350.0;                  // Maximum operating speed
    Knots min_speed = 100.0;                  // Minimum operating speed
    Degrees max_bank_angle = 30.0;            // Maximum bank angle
    Degrees max_pitch_angle = 25.0;           // Maximum pitch angle
    Knots cruise_speed = 280.0;               // Typical cruise speed
    Knots climb_speed = 250.0;                // Typical climb speed
    Knots descent_speed = 280.0;              // Typical descent speed
    FeetPerMinute max_climb_rate = 3000.0;    // Maximum climb rate
    FeetPerMinute max_descent_rate = 3000.0;  // Maximum descent rate

    // Navigation equipment capabilities
    bool has_fms = true;                      // Flight Management System
    bool has_gps = true;                      // GPS navigation
    bool has_vnav = true;                     // Vertical navigation capability
    bool has_sbas = false;                    // SBAS (WAAS/EGNOS) capability
    bool has_rnp_capability = true;           // RNP monitoring capability
    bool has_rf_leg_capability = false;       // Radius-to-Fix leg capability
    
    // Constructor with aircraft type
    explicit AircraftConfiguration(AircraftType aircraft_type = AircraftType::GENERIC_NARROW_BODY);
};

bool validateControlSurfaces(const AircraftConfiguration& config,
                             std::string* error = nullptr);

bool validateApproachEnvelopeMargins(
    const ApproachEnvelopeMargins& margins,
    const EnvelopeLimits& envelope_limits,
    double max_roll_rate_deg_s,
    std::string* error = nullptr);

bool validateFlightEnvelopeParameters(
    const FlightEnvelopeParameters& parameters,
    std::string* error = nullptr);

bool validateEnvelopeLimits(
    const EnvelopeLimits& limits,
    std::string* error = nullptr);

bool validateStallProtectionParameters(
    const StallProtectionParameters& parameters,
    std::string* error = nullptr);

/**
 * @brief Aircraft configuration manager
 * 
 * Manages aircraft configurations and provides access to them
 */
class AircraftConfigurationManager {
public:
    /**
     * @brief Get the singleton instance
     * @return Reference to the manager instance
     */
    static AircraftConfigurationManager& getInstance();
    
    /**
     * @brief Load configuration for a specific aircraft type
     * @param type Aircraft type
     * @return true if successful, false otherwise
     */
    bool loadConfiguration(AircraftType type);
    
    /**
     * @brief Load configuration from a file
     * @param filename Configuration file name
     * @return true if successful, false otherwise
     */
    bool loadConfigurationFromFile(const std::string& filename);
    
    /**
     * @brief Get the current aircraft configuration
     * @return Current aircraft configuration
     */
    const AircraftConfiguration& getConfiguration() const;

    /**
     * @brief Get the most recent configuration loading error
     * @return Error description, or an empty string when no error exists
     */
    const std::string& getLastError() const noexcept;
    
    /**
     * @brief Set a custom aircraft configuration
     * @param config Custom aircraft configuration
     */
    void setCustomConfiguration(const AircraftConfiguration& config);
    
    /**
     * @brief Register a new aircraft configuration
     * @param type Aircraft type
     * @param config Aircraft configuration
     */
    void registerConfiguration(AircraftType type, const AircraftConfiguration& config);
    
private:
    // Private constructor for singleton
    AircraftConfigurationManager();
    
    // Delete copy and move constructors/assignments
    AircraftConfigurationManager(const AircraftConfigurationManager&) = delete;
    AircraftConfigurationManager& operator=(const AircraftConfigurationManager&) = delete;
    AircraftConfigurationManager(AircraftConfigurationManager&&) = delete;
    AircraftConfigurationManager& operator=(AircraftConfigurationManager&&) = delete;
    
    // Current active configuration
    AircraftConfiguration current_config_;
    
    // Map of predefined configurations
    std::map<AircraftType, AircraftConfiguration> configurations_;

    std::string last_error_;
    
    // Initialize default configurations
    void initializeDefaultConfigurations();
};

} // namespace ap

#endif // AIRCRAFT_CONFIGURATION_H
