#include "flight_envelope_calculator.h"
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace ap {

FlightEnvelopeCalculator::FlightEnvelopeCalculator(const AircraftConfiguration& config)
    : aircraft_config_(config) {
}

StatusCode FlightEnvelopeCalculator::initialize() {
    // Initialize default flap configurations if not already set
    if (flap_configurations_.empty()) {
        // Default configurations for a typical commercial aircraft
        flap_configurations_ = {
            {0.0,   350.0, 210.0, 1.0,  1.0,  "CLEAN"},      // Clean configuration
            {1.0,   300.0, 190.0, 1.1,  1.05, "FLAPS 1"},    // Flaps 1
            {5.0,   280.0, 170.0, 1.2,  1.15, "FLAPS 5"},    // Flaps 5
            {15.0,  240.0, 150.0, 1.4,  1.35, "FLAPS 15"},   // Flaps 15
            {20.0,  225.0, 145.0, 1.5,  1.45, "FLAPS 20"},   // Flaps 20
            {25.0,  210.0, 140.0, 1.6,  1.55, "FLAPS 25"},   // Flaps 25
            {30.0,  190.0, 135.0, 1.7,  1.70, "FLAPS 30"},   // Flaps 30 (landing)
            {40.0,  175.0, 130.0, 1.8,  1.85, "FLAPS 40"}    // Flaps 40 (full)
        };
    }
    
    return StatusCode::SUCCESS;
}

DynamicEnvelopeLimits FlightEnvelopeCalculator::calculateLimits(const AircraftState& state) const {
    DynamicEnvelopeLimits limits;
    
    // Basic VMO/MMO calculation
    limits.vmo = aircraft_config_.envelope_limits.max_operating_speed;
    limits.mmo = 0.82;  // Typical MMO for commercial aircraft
    limits.current_vmo_mmo = calculateVmoMmoLimit(state.altitude, state.mach_number);
    
    // Configuration-dependent speed limits
    auto flap_config = getFlapConfiguration(state.flap_position_deg);
    limits.vfe = flap_config.max_speed_knots;
    
    // Landing gear limits (typical values)
    limits.vle = 280.0;  // Maximum gear extended speed
    limits.vlo_extend = 250.0;  // Maximum gear extension speed
    limits.vlo_retract = 235.0;  // Maximum gear retraction speed
    
    // Calculate stall speeds
    double weight_kg = state.weight_kg > 0 ? state.weight_kg : aircraft_config_.mass_kg;
    limits.vstall_current = calculateStallSpeed(weight_kg, state.flap_position_deg, 
                                                state.attitude.roll, state.center_of_gravity_pct);
    limits.vs = calculateStallSpeed(weight_kg, 0.0, 0.0, state.center_of_gravity_pct);  // Clean config
    limits.vs0 = calculateStallSpeed(weight_kg, 30.0, 0.0, state.center_of_gravity_pct); // Landing config
    limits.vs1 = calculateStallSpeed(weight_kg, 5.0, 0.0, state.center_of_gravity_pct);  // Approach config
    
    // Minimum speed with margin
    limits.min_speed = limits.vstall_current * STALL_MARGIN_FACTOR;
    
    // Maximum speed (lesser of VMO/MMO and configuration limits)
    limits.max_speed = std::min({limits.current_vmo_mmo, limits.vfe});
    if (state.gear_extended) {
        limits.max_speed = std::min(limits.max_speed, limits.vle);
    }
    
    // Load factor limits
    auto g_limits = calculateLoadFactorLimits(state.airspeed, weight_kg, state.altitude);
    limits.min_load_factor = g_limits.first;
    limits.max_load_factor = g_limits.second;
    
    // Maneuvering speeds
    limits.corner_speed = calculateCornerSpeed(weight_kg, state.altitude);
    
    // Bank angle limits (adjusted for configuration)
    if (state.flap_position_deg > 0) {
        limits.max_bank_angle = 25.0;  // Reduced bank limit with flaps
    } else {
        limits.max_bank_angle = aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit;
    }
    
    // Angle of attack limits
    double base_stall_aoa = aircraft_config_.stall_params.base_stall_aoa_deg;
    double flap_aoa_increase = state.flap_position_deg * 0.1;  // Flaps increase stall AoA
    limits.max_aoa = base_stall_aoa + flap_aoa_increase;
    limits.stick_shaker_aoa = limits.max_aoa - aircraft_config_.stall_params.warning_margin_deg;
    limits.stick_pusher_aoa = limits.max_aoa - aircraft_config_.stall_params.protection_margin_deg;
    limits.min_aoa = aircraft_config_.envelope_limits.min_aoa_deg.hard_limit;
    
    // Pitch limits (adjusted for CG)
    limits.max_pitch_up = aircraft_config_.envelope_limits.max_pitch_up_deg.hard_limit;
    limits.max_pitch_down = aircraft_config_.envelope_limits.max_pitch_down_deg.hard_limit;
    
    // Adjust all limits for CG position
    limits = adjustForCG(limits, state.center_of_gravity_pct);
    
    // Validate limits for safety
    if (!validateLimits(limits)) {
        // Log warning but continue with safe defaults
        limits.min_speed = 140.0;
        limits.max_speed = 350.0;
    }
    
    return limits;
}

Knots FlightEnvelopeCalculator::calculateVmoMmoLimit(Feet altitude_ft, double mach_number) const {
    // VMO is constant up to crossover altitude
    // Above crossover, MMO becomes limiting
    
    const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
    const double mmo = 0.82;  // Typical MMO
    
    // Calculate crossover altitude where VMO = MMO
    // This is approximately 28,000 ft for VMO=350 kts, MMO=0.82
    const Feet crossover_altitude = 28000.0;
    
    if (altitude_ft < crossover_altitude) {
        return vmo;
    } else {
        // Convert MMO to IAS at current altitude
        Knots mmo_ias = machToIAS(mmo, altitude_ft);
        return std::min(vmo, mmo_ias);
    }
}

Knots FlightEnvelopeCalculator::calculateStallSpeed(double weight_kg, double flap_position_deg,
                                                   Degrees bank_angle_deg, double cg_percent) const {
    // Basic stall speed calculation: Vs = sqrt(2 * W / (rho * S * CLmax))
    
    // Get flap configuration
    auto flap_config = getFlapConfiguration(flap_position_deg);
    
    // Base CLmax for clean configuration
    double cl_max_base = 1.5;  // Typical value
    double cl_max = cl_max_base * flap_config.lift_coefficient_mult;
    
    // Adjust for bank angle (load factor in turn)
    double bank_rad = bank_angle_deg * M_PI / 180.0;
    double load_factor = 1.0 / std::cos(bank_rad);
    if (load_factor > 3.0) load_factor = 3.0;  // Limit to reasonable values
    
    // Sea level air density (we'll use IAS)
    const double rho0 = 1.225;  // kg/m³
    
    // Calculate stall speed
    double vs_ms = std::sqrt(2.0 * weight_kg * GRAVITY_M_S2 * load_factor / 
                            (rho0 * aircraft_config_.wing_area_m2 * cl_max));
    
    // Convert to knots
    Knots vs_knots = vs_ms / KNOTS_TO_M_S;
    
    // CG adjustment (aft CG reduces stall speed slightly)
    double cg_factor = 1.0 - (cg_percent - 25.0) * 0.002;  // 0.2% per 1% MAC
    vs_knots *= cg_factor;
    
    return vs_knots;
}

std::pair<double, double> FlightEnvelopeCalculator::calculateLoadFactorLimits(
    Knots airspeed_knots, double weight_kg, Feet altitude_ft) const {
    
    // Basic structural limits
    double max_g = aircraft_config_.envelope_limits.max_load_factor_g.hard_limit;
    double min_g = aircraft_config_.envelope_limits.min_load_factor_g.hard_limit;
    
    // Adjust for speed (V-n diagram)
    Knots vs = calculateStallSpeed(weight_kg, 0.0, 0.0, 25.0);  // Clean stall speed
    Knots va = calculateManeuveringSpeed(weight_kg);
    
    if (airspeed_knots < vs) {
        // Below stall speed - no meaningful g-limits
        max_g = 1.0;
        min_g = 1.0;
    } else if (airspeed_knots < va) {
        // Between Vs and Va - g-limit proportional to speed squared
        double speed_ratio = airspeed_knots / vs;
        max_g = 1.0 + (max_g - 1.0) * (speed_ratio * speed_ratio - 1.0) / 
                ((va / vs) * (va / vs) - 1.0);
        min_g = 1.0 + (min_g - 1.0) * (speed_ratio * speed_ratio - 1.0) / 
                ((va / vs) * (va / vs) - 1.0);
    }
    // Above Va - full structural limits apply
    
    // Apply safety margin
    max_g -= LOAD_FACTOR_MARGIN;
    min_g += LOAD_FACTOR_MARGIN;
    
    return std::make_pair(min_g, max_g);
}

FlapConfiguration FlightEnvelopeCalculator::getFlapConfiguration(double flap_position_deg) const {
    // Find the configuration that matches or exceeds the current position
    for (const auto& config : flap_configurations_) {
        if (flap_position_deg <= config.position_deg + 0.5) {
            return config;
        }
    }
    
    // Return last (most restrictive) configuration if position exceeds all
    return flap_configurations_.back();
}

void FlightEnvelopeCalculator::setFlapConfigurations(const std::vector<FlapConfiguration>& configs) {
    flap_configurations_ = configs;
}

Knots FlightEnvelopeCalculator::calculateManeuveringSpeed(double weight_kg) const {
    // Va = Vs * sqrt(n_max)
    // Where n_max is the maximum positive load factor
    
    Knots vs = calculateStallSpeed(weight_kg, 0.0, 0.0, 25.0);  // Clean stall
    double n_max = aircraft_config_.envelope_limits.max_load_factor_g.hard_limit;
    
    return vs * std::sqrt(n_max);
}

Knots FlightEnvelopeCalculator::calculateCornerSpeed(double weight_kg, Feet altitude_ft) const {
    // Corner speed is where max g and max CL intersect
    // Vc = sqrt(n_max * 2 * W / (rho * S * CLmax))
    
    double n_max = aircraft_config_.envelope_limits.max_load_factor_g.hard_limit;
    double cl_max = 1.5;  // Clean configuration
    double rho_ratio = calculateDensityRatio(altitude_ft);
    const double rho0 = 1.225;  // kg/m³
    double rho = rho0 * rho_ratio;
    
    double vc_ms = std::sqrt(n_max * 2.0 * weight_kg * GRAVITY_M_S2 / 
                            (rho * aircraft_config_.wing_area_m2 * cl_max));
    
    return vc_ms / KNOTS_TO_M_S;
}

Knots FlightEnvelopeCalculator::machToIAS(double mach, Feet altitude_ft) const {
    // Convert Mach number to indicated airspeed
    // Using standard atmosphere relationships
    
    double altitude_m = altitude_ft * FEET_TO_METERS;
    double temp_k = SEA_LEVEL_TEMP_K + TEMP_LAPSE_RATE_K_PER_M * altitude_m;
    double a = std::sqrt(1.4 * GAS_CONSTANT_R * temp_k);  // Speed of sound
    
    double tas_ms = mach * a;  // True airspeed
    
    // Convert TAS to IAS using density ratio
    double rho_ratio = calculateDensityRatio(altitude_ft);
    double ias_ms = tas_ms * std::sqrt(rho_ratio);
    
    return ias_ms / KNOTS_TO_M_S;
}

double FlightEnvelopeCalculator::calculateDensityRatio(Feet altitude_ft) const {
    // Standard atmosphere density ratio calculation
    double altitude_m = altitude_ft * FEET_TO_METERS;
    
    if (altitude_m > 11000.0) {
        // Above tropopause - different calculation
        return 0.2234;  // Simplified for now
    }
    
    double temp_ratio = 1.0 + TEMP_LAPSE_RATE_K_PER_M * altitude_m / SEA_LEVEL_TEMP_K;
    double pressure_ratio = std::pow(temp_ratio, -GRAVITY_M_S2 / (TEMP_LAPSE_RATE_K_PER_M * GAS_CONSTANT_R));
    
    return pressure_ratio * temp_ratio;  // rho/rho0 = (p/p0) * (T0/T)
}

double FlightEnvelopeCalculator::calculateLiftCoefficient(double flap_position_deg, Degrees aoa_deg) const {
    // Simplified lift coefficient calculation
    auto flap_config = getFlapConfiguration(flap_position_deg);
    
    // Linear approximation: CL = CL_alpha * alpha + CL0
    const double cl_alpha = 0.1;  // per degree
    const double cl0 = 0.2;       // zero-lift coefficient
    
    double cl = cl0 + cl_alpha * aoa_deg;
    cl *= flap_config.lift_coefficient_mult;
    
    return cl;
}

DynamicEnvelopeLimits FlightEnvelopeCalculator::adjustForCG(const DynamicEnvelopeLimits& limits,
                                                           double cg_percent) const {
    DynamicEnvelopeLimits adjusted = limits;
    
    // CG effects on stability and control
    // Forward CG: More stable, reduced pitch authority
    // Aft CG: Less stable, increased pitch authority
    
    // Nominal CG is typically 25% MAC
    double cg_deviation = cg_percent - 25.0;
    
    // Pitch authority factor (1.0 at nominal, <1.0 forward, >1.0 aft)
    adjusted.cg_pitch_authority_factor = 1.0 + cg_deviation * 0.01;
    
    // Stability margin (higher is more stable)
    adjusted.cg_stability_margin = 10.0 - cg_deviation * 0.3;
    
    // Adjust pitch limits based on CG
    if (cg_deviation < 0) {
        // Forward CG - reduce pitch up authority
        adjusted.max_pitch_up *= (1.0 + cg_deviation * 0.02);
    } else {
        // Aft CG - may need to limit pitch down
        adjusted.max_pitch_down *= (1.0 - cg_deviation * 0.01);
    }
    
    // Adjust stall AoA for CG (aft CG reduces stall AoA)
    adjusted.max_aoa -= cg_deviation * 0.1;
    adjusted.stick_shaker_aoa -= cg_deviation * 0.1;
    adjusted.stick_pusher_aoa -= cg_deviation * 0.1;
    
    return adjusted;
}

bool FlightEnvelopeCalculator::validateLimits(const DynamicEnvelopeLimits& limits) const {
    // Sanity checks on calculated limits
    
    if (limits.min_speed < 50.0 || limits.min_speed > 300.0) return false;
    if (limits.max_speed < 150.0 || limits.max_speed > 500.0) return false;
    if (limits.min_speed >= limits.max_speed) return false;
    
    if (limits.max_load_factor < 1.5 || limits.max_load_factor > 5.0) return false;
    if (limits.min_load_factor > -0.5 || limits.min_load_factor < -3.0) return false;
    
    if (limits.max_aoa < 5.0 || limits.max_aoa > 25.0) return false;
    if (limits.max_bank_angle < 15.0 || limits.max_bank_angle > 70.0) return false;
    
    if (limits.vstall_current < 50.0 || limits.vstall_current > 250.0) return false;
    
    return true;
}

} // namespace ap