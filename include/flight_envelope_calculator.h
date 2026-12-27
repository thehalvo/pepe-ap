#ifndef FLIGHT_ENVELOPE_CALCULATOR_H
#define FLIGHT_ENVELOPE_CALCULATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <vector>
#include <memory>
#include <unordered_map>

namespace ap {

/**
 * @brief Temperature adjustment data for envelope limits
 */
struct TemperatureAdjustment {
    double isa_deviation_c = 0.0;              // Temperature deviation from ISA in Celsius
    double density_ratio_isa = 1.0;            // Density ratio at ISA temperature
    double density_ratio_actual = 1.0;         // Density ratio at actual temperature
    double stall_speed_factor = 1.0;           // Stall speed adjustment factor (>1 = higher stall speed)
    double control_effectiveness_factor = 1.0; // Control effectiveness factor (<1 = reduced effectiveness)
    bool temperature_data_valid = false;       // Temperature data validity flag
};

/**
 * @brief Dynamic envelope limits calculated based on aircraft state
 */
struct DynamicEnvelopeLimits {
    // Speed limits
    Knots min_speed;              // Minimum speed (stall speed + margin)
    Knots max_speed;              // Maximum speed (VMO or MMO converted to IAS)
    Knots vmo;                    // Maximum operating speed (IAS)
    double mmo;                   // Maximum operating Mach number
    Knots current_vmo_mmo;        // Current limit (lesser of VMO or MMO-based)

    // Configuration-dependent speed limits
    Knots vfe;                    // Maximum flap extended speed for current config
    Knots vle;                    // Maximum landing gear extended speed
    Knots vlo_extend;             // Maximum landing gear operating speed (extension)
    Knots vlo_retract;            // Maximum landing gear operating speed (retraction)

    // Stall speeds
    Knots vs;                     // Basic stall speed (clean configuration)
    Knots vs0;                    // Stall speed in landing configuration
    Knots vs1;                    // Stall speed in specified configuration
    Knots vstall_current;         // Current stall speed based on actual config/weight

    // Maneuvering limits
    double max_load_factor;       // Maximum load factor (g)
    double min_load_factor;       // Minimum load factor (g)
    Degrees max_bank_angle;       // Maximum bank angle
    Knots corner_speed;           // Corner speed (max maneuvering)

    // Angle of attack limits
    Degrees critical_stall_aoa;  // Physical stall AoA after current state adjustments
    Degrees max_aoa;              // Maximum operating angle of attack
    Degrees min_aoa;              // Minimum angle of attack
    Degrees stick_shaker_aoa;     // Physical stick shaker activation angle of attack
    Degrees stick_pusher_aoa;     // Physical stick pusher activation angle of attack

    // Pitch limits
    Degrees max_pitch_up;         // Maximum pitch up angle
    Degrees max_pitch_down;       // Maximum pitch down angle

    // CG-based adjustments
    double cg_pitch_authority_factor;  // Pitch authority factor based on CG
    double cg_stability_margin;        // Stability margin based on CG

    // Temperature-based adjustments per FR-FEP-01/FR-FEP-05
    TemperatureAdjustment temperature_adjustment;
};

/**
 * @brief Flight Envelope Calculator for dynamic limit computation
 * 
 * Calculates dynamic flight envelope limits based on current aircraft
 * configuration, weight, CG, altitude, and environmental conditions.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightEnvelopeCalculator {
public:
    static constexpr double STALL_MARGIN_FACTOR = 1.3;

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FlightEnvelopeCalculator(const AircraftConfiguration& config);
    
    ~FlightEnvelopeCalculator() = default;
    
    /**
     * @brief Initialize the calculator with flap configurations
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Calculate dynamic envelope limits for current state
     * @param state Current aircraft state
     * @return Dynamic envelope limits
     */
    DynamicEnvelopeLimits calculateLimits(const AircraftState& state) const;

    /**
     * @brief Calculate the physical critical AoA for a supplied stall reference
     * @param state Current aircraft state
     * @param base_stall_aoa Physical stall AoA before state adjustments
     * @return Critical stall AoA after CG, Mach and load effects
     */
    static Degrees calculateCriticalStallAoA(const AircraftState& state,
                                             Degrees base_stall_aoa);
    static Degrees angleOfAttackMargin(const AircraftState& state,
                                       const AircraftConfiguration& config);
    static double loadFactorMargin(const AircraftState& state,
                                   const AircraftConfiguration& config);
    
    /**
     * @brief Calculate VMO/MMO limit for given altitude
     * @param altitude_ft Altitude in feet
     * @param mach_number Current Mach number
     * @return Speed limit in knots IAS
     */
    Knots calculateVmoMmoLimit(Feet altitude_ft, double mach_number) const;
    
    /**
     * @brief Calculate stall speed for current configuration
     * @param weight_kg Aircraft weight in kg
     * @param flap_position_deg Flap position in degrees
     * @param bank_angle_deg Bank angle in degrees
     * @param cg_percent CG position as % MAC
     * @return Stall speed in knots
     */
    Knots calculateStallSpeed(double weight_kg, double flap_position_deg,
                             Degrees bank_angle_deg, double cg_percent) const;

    /**
     * @brief Calculate stall speed with temperature correction
     * @param weight_kg Aircraft weight in kg
     * @param flap_position_deg Flap position in degrees
     * @param bank_angle_deg Bank angle in degrees
     * @param cg_percent CG position as % MAC
     * @param altitude_ft Altitude in feet
     * @param temperature_c Outside air temperature in Celsius
     * @return Stall speed in knots adjusted for temperature
     */
    Knots calculateStallSpeedWithTemperature(double weight_kg, double flap_position_deg,
                                             Degrees bank_angle_deg, double cg_percent,
                                             Feet altitude_ft, double temperature_c) const;

    /**
     * @brief Calculate temperature adjustment factors for envelope limits
     * @param altitude_ft Altitude in feet
     * @param temperature_c Outside air temperature in Celsius
     * @return Temperature adjustment data
     */
    TemperatureAdjustment calculateTemperatureAdjustment(Feet altitude_ft,
                                                         double temperature_c) const;

    /**
     * @brief Calculate control effectiveness factor based on temperature
     * @param altitude_ft Altitude in feet
     * @param temperature_c Outside air temperature in Celsius
     * @return Control effectiveness factor (1.0 = nominal, <1.0 = reduced)
     */
    double calculateControlEffectivenessFactor(Feet altitude_ft,
                                               double temperature_c) const;
    
    /**
     * @brief Calculate load factor limits based on current speed and weight
     * @param airspeed_knots Current airspeed
     * @param weight_kg Aircraft weight
     * @param altitude_ft Current altitude
     * @return Pair of (min_g, max_g)
     */
    std::pair<double, double> calculateLoadFactorLimits(Knots airspeed_knots,
                                                        double weight_kg,
                                                        Feet altitude_ft) const;
    
    /**
     * @brief Get flap configuration for given position
     * @param flap_position_deg Flap position in degrees
     * @return Flap configuration data
     */
    FlapConfiguration getFlapConfiguration(double flap_position_deg) const;
    
    /**
     * @brief Set custom flap configurations
     * @param configs Vector of flap configurations
     */
    StatusCode setFlapConfigurations(const std::vector<FlapConfiguration>& configs);
    
    /**
     * @brief Calculate maneuvering speed (Va) for current weight
     * @param weight_kg Aircraft weight in kg
     * @return Maneuvering speed in knots
     */
    Knots calculateManeuveringSpeed(double weight_kg) const;
    
    /**
     * @brief Calculate corner speed for optimal turn performance
     * @param weight_kg Aircraft weight in kg
     * @param altitude_ft Current altitude
     * @return Corner speed in knots
     */
    Knots calculateCornerSpeed(double weight_kg, Feet altitude_ft) const;

private:
    /**
     * @brief Convert Mach number to indicated airspeed
     * @param mach Mach number
     * @param altitude_ft Altitude in feet
     * @return Indicated airspeed in knots
     */
    Knots machToIAS(double mach, Feet altitude_ft) const;
    
    /**
     * @brief Calculate air density ratio for altitude (ISA standard atmosphere)
     * @param altitude_ft Altitude in feet
     * @return Density ratio (rho/rho0)
     */
    double calculateDensityRatio(Feet altitude_ft) const;

    /**
     * @brief Calculate air density ratio with temperature deviation from ISA
     * @param altitude_ft Altitude in feet
     * @param temperature_c Actual outside air temperature in Celsius
     * @return Density ratio (rho/rho0) adjusted for temperature
     */
    double calculateDensityRatioWithTemperature(Feet altitude_ft,
                                                 double temperature_c) const;

    /**
     * @brief Calculate ISA (International Standard Atmosphere) temperature at altitude
     * @param altitude_ft Altitude in feet
     * @return ISA temperature in Celsius
     */
    double calculateISATemperature(Feet altitude_ft) const;
    
    /**
     * @brief Calculate lift coefficient for configuration
     * @param flap_position_deg Flap position
     * @param aoa_deg Angle of attack
     * @return Lift coefficient
     */
    double calculateLiftCoefficient(double flap_position_deg, Degrees aoa_deg) const;
    
    /**
     * @brief Adjust limits for center of gravity position
     * @param limits Base limits to adjust
     * @param cg_percent CG as % MAC
     * @return Adjusted limits
     */
    DynamicEnvelopeLimits adjustForCG(const DynamicEnvelopeLimits& limits,
                                      double cg_percent) const;
    
    /**
     * @brief Validate calculated limits for safety
     * @param limits Calculated limits
     * @return true if limits are valid and safe
     */
    bool validateLimits(const DynamicEnvelopeLimits& limits) const;
    
    AircraftConfiguration aircraft_config_;
    std::vector<FlapConfiguration> flap_configurations_;
    
    // Standard atmosphere constants
    static constexpr double SEA_LEVEL_PRESSURE_PA = 101325.0;
    static constexpr double SEA_LEVEL_TEMP_K = 288.15;
    static constexpr double TEMP_LAPSE_RATE_K_PER_M = -0.0065;
    static constexpr double GAS_CONSTANT_R = 287.05;
    static constexpr double GRAVITY_M_S2 = 9.80665;
    static constexpr double FEET_TO_METERS = 0.3048;
    static constexpr double KNOTS_TO_M_S = 0.514444;
    
    // Safety margins per DO-178C
    static constexpr double VMO_WARNING_MARGIN_KNOTS = 10.0;
    static constexpr double LOAD_FACTOR_MARGIN = 0.2;   // 20% margin on g-limits
};

} // namespace ap

#endif // FLIGHT_ENVELOPE_CALCULATOR_H
