#include "flight_envelope_calculator.h"
#include "stall_configuration_schedule.h"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>

namespace ap {

namespace {

double getBankAngleDegrees(const AircraftState& state) {
    if (std::isfinite(state.bank_angle) && state.bank_angle != 0.0) {
        return state.bank_angle;
    }
    return std::isfinite(state.attitude.roll) ? state.attitude.roll : 0.0;
}

double getBankLoadFactor(const AircraftState& state) {
    const double bank_angle_rad = std::clamp(
        std::abs(getBankAngleDegrees(state)), 0.0, 80.0) * M_PI / 180.0;
    return 1.0 / std::max(0.17, std::cos(bank_angle_rad));
}

double getEffectiveLoadFactor(const AircraftState& state) {
    const double measured_load_factor = state.normalLoadFactorG();
    return std::max({
        1.0,
        getBankLoadFactor(state),
        std::isfinite(measured_load_factor) ? measured_load_factor : 1.0});
}

}  // namespace

FlightEnvelopeCalculator::FlightEnvelopeCalculator(const AircraftConfiguration& config)
    : aircraft_config_(config),
      flap_configurations_(config.flight_envelope_params.flap_configurations) {
}

StatusCode FlightEnvelopeCalculator::initialize() {
    if (!validateFlightEnvelopeParameters(aircraft_config_.flight_envelope_params) ||
        !validateEnvelopeLimits(aircraft_config_.envelope_limits) ||
        !validateStallProtectionParameters(aircraft_config_.stall_params)) {
        return StatusCode::INVALID_CONFIGURATION;
    }

    return StatusCode::SUCCESS;
}

DynamicEnvelopeLimits FlightEnvelopeCalculator::calculateLimits(const AircraftState& state) const {
    DynamicEnvelopeLimits limits;

    // Basic VMO/MMO calculation
    limits.vmo = aircraft_config_.envelope_limits.max_operating_speed;
    limits.mmo = aircraft_config_.flight_envelope_params.mmo;
    limits.current_vmo_mmo = calculateVmoMmoLimit(state.altitude, state.mach_number);

    // Configuration-dependent speed limits
    auto flap_config = getFlapConfiguration(state.flap_position_deg);
    limits.vfe = flap_config.max_speed_knots;

    limits.vle = aircraft_config_.flight_envelope_params.vle;
    limits.vlo_extend = aircraft_config_.flight_envelope_params.vlo_extend;
    limits.vlo_retract = aircraft_config_.flight_envelope_params.vlo_retract;

    // Calculate temperature adjustment factors per FR-FEP-01/FR-FEP-05
    limits.temperature_adjustment = calculateTemperatureAdjustment(state.altitude, state.temperature_c);

    // Calculate indicated stall speeds with temperature correction
    const bool state_weight_is_valid = std::isfinite(state.weight_kg) && state.weight_kg > 0.0;
    const bool legacy_weight_is_valid = std::isfinite(state.weight) && state.weight > 0.0;
    const bool measured_weight_is_valid = state_weight_is_valid || legacy_weight_is_valid;
    const double measured_weight_kg = state_weight_is_valid
        ? state.weight_kg
        : state.weight;
    const double weight_kg = measured_weight_is_valid
        ? measured_weight_kg
        : aircraft_config_.mass_kg;
    const double effective_load_factor = getEffectiveLoadFactor(state);
    const double load_speed_factor = std::sqrt(effective_load_factor);
    const StallConfigurationData stall_configuration = getStallConfigurationData(
        state.flap_position_deg,
        state.gear_extended || state.gear_down,
        aircraft_config_.stall_params);
    const Knots clean_physical_stall_speed = calculateStallSpeed(
        weight_kg, 0.0, 0.0, state.center_of_gravity_pct);
    const Knots zero_bank_flap_stall_speed = calculateStallSpeed(
        weight_kg, state.flap_position_deg, 0.0, state.center_of_gravity_pct);
    const double physical_flap_speed_factor =
        std::isfinite(clean_physical_stall_speed) && clean_physical_stall_speed > 0.0
            ? zero_bank_flap_stall_speed / clean_physical_stall_speed
            : 1.0;
    const double configured_speed_factor = std::max(
        stall_configuration.stall_speed_factor,
        physical_flap_speed_factor);
    const double reference_weight_kg =
        std::isfinite(aircraft_config_.mtow_kg) && aircraft_config_.mtow_kg > 0.0
            ? aircraft_config_.mtow_kg
            : aircraft_config_.mass_kg;
    const double calibrated_weight_factor =
        measured_weight_is_valid &&
        std::isfinite(reference_weight_kg) && reference_weight_kg > 0.0
            ? std::sqrt(std::clamp(weight_kg / reference_weight_kg, 0.25, 4.0))
            : 1.0;
    limits.vstall_current = aircraft_config_.stall_params.base_stall_speed_kts *
        calibrated_weight_factor * configured_speed_factor * load_speed_factor;
    Knots flap_lift_stall_speed = zero_bank_flap_stall_speed *
        std::sqrt(std::min(3.0, getBankLoadFactor(state)));
    limits.vs = clean_physical_stall_speed;
    limits.vs0 = calculateStallSpeed(weight_kg, 30.0, 0.0, state.center_of_gravity_pct);
    limits.vs1 = calculateStallSpeed(weight_kg, 5.0, 0.0, state.center_of_gravity_pct);
    if (limits.temperature_adjustment.temperature_data_valid) {
        const double stall_speed_factor = limits.temperature_adjustment.stall_speed_factor;
        limits.vstall_current *= stall_speed_factor;
        flap_lift_stall_speed *= stall_speed_factor;
        limits.vs *= stall_speed_factor;
        limits.vs0 *= stall_speed_factor;
        limits.vs1 *= stall_speed_factor;
    }

    // Minimum speed with margin
    limits.min_speed = std::max(
        std::max(limits.vstall_current, flap_lift_stall_speed) * STALL_MARGIN_FACTOR,
        aircraft_config_.envelope_limits.min_speed_knots.hard_limit);
    
    // Maximum speed (lesser of VMO/MMO and configuration limits)
    limits.max_speed = std::min({
        limits.current_vmo_mmo,
        limits.vfe,
        aircraft_config_.envelope_limits.max_speed_knots.hard_limit});
    if (state.gear_in_transit) {
        limits.max_speed = std::min(
            limits.max_speed,
            std::min(limits.vlo_extend, limits.vlo_retract));
    } else if (state.gear_extended || state.gear_down) {
        limits.max_speed = std::min(limits.max_speed, limits.vle);
    }
    
    // Load factor limits
    auto g_limits = calculateLoadFactorLimits(state.airspeed, weight_kg, state.altitude);
    limits.min_load_factor = g_limits.first;
    limits.max_load_factor = g_limits.second;
    
    // Maneuvering speeds
    limits.corner_speed = calculateCornerSpeed(weight_kg, state.altitude);
    
    // Bank angle limits (adjusted for configuration and temperature effects on control effectiveness)
    double control_factor = limits.temperature_adjustment.control_effectiveness_factor;
    if (state.flap_position_deg > 0) {
        limits.max_bank_angle = aircraft_config_.flight_envelope_params.max_bank_angle_with_flaps_deg;
    } else {
        limits.max_bank_angle = aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit;
    }
    limits.max_bank_angle = std::min(
        limits.max_bank_angle,
        aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit);
    // Reduce bank angle limits when control effectiveness is degraded due to hot/thin air
    if (state.flap_position_deg <= 0.0 &&
        control_factor < 1.0 && limits.temperature_adjustment.temperature_data_valid) {
        limits.max_bank_angle *= control_factor;
        limits.max_bank_angle = std::min(
            aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit,
            std::max(limits.max_bank_angle, 20.0));
    }

    // Angle of attack limits
    limits.critical_stall_aoa =
        calculateCriticalStallAoA(state, stall_configuration.stall_aoa_deg);
    limits.max_aoa = std::min(
        aircraft_config_.envelope_limits.max_aoa_deg.hard_limit,
        limits.critical_stall_aoa);
    limits.stick_shaker_aoa =
        limits.critical_stall_aoa - stall_configuration.warning_margin_deg;
    limits.stick_pusher_aoa =
        limits.critical_stall_aoa - stall_configuration.protection_margin_deg;
    limits.min_aoa = aircraft_config_.envelope_limits.min_aoa_deg.hard_limit;

    // Pitch limits (adjusted for CG and temperature effects on control effectiveness)
    limits.max_pitch_up = aircraft_config_.envelope_limits.max_pitch_up_deg.hard_limit;
    limits.max_pitch_down = -std::abs(aircraft_config_.envelope_limits.max_pitch_down_deg.hard_limit);
    // Reduce pitch authority when control effectiveness is degraded
    if (control_factor < 1.0 && limits.temperature_adjustment.temperature_data_valid) {
        limits.max_pitch_up *= control_factor;
        limits.max_pitch_down *= control_factor;
        limits.max_pitch_up = std::min(
            aircraft_config_.envelope_limits.max_pitch_up_deg.hard_limit,
            std::max(limits.max_pitch_up, 15.0));
        limits.max_pitch_down = std::max(
            -std::abs(aircraft_config_.envelope_limits.max_pitch_down_deg.hard_limit),
            std::min(limits.max_pitch_down, -10.0));
    }
    
    // Adjust all limits for CG position
    limits = adjustForCG(limits, state.center_of_gravity_pct);

    // Validate limits for safety
    if (!validateLimits(limits)) {
        // Preserve the calculated configuration limits when sanity checks fail.
        limits.min_speed = std::max(
            limits.min_speed,
            aircraft_config_.envelope_limits.min_speed_knots.hard_limit);
        limits.max_speed = std::min(
            limits.max_speed,
            aircraft_config_.envelope_limits.max_speed_knots.hard_limit);
    }
    
    return limits;
}

Degrees FlightEnvelopeCalculator::calculateCriticalStallAoA(
    const AircraftState& state, Degrees base_stall_aoa) {
    double critical_stall_aoa = base_stall_aoa;

    double center_of_gravity_pct = state.center_of_gravity_pct;
    if (!std::isfinite(center_of_gravity_pct) || center_of_gravity_pct == 25.0) {
        center_of_gravity_pct = std::isfinite(state.cg_mac) && state.cg_mac > 0.0
            ? state.cg_mac : 25.0;
    }
    critical_stall_aoa -= (center_of_gravity_pct - 25.0) * 0.1;

    if (std::isfinite(state.mach_number) && state.mach_number > 0.4) {
        critical_stall_aoa -= (state.mach_number - 0.4) * 5.0;
    }

    const double effective_load_factor = getEffectiveLoadFactor(state);
    if (effective_load_factor > 1.0) {
        critical_stall_aoa -= 2.0 * (std::sqrt(effective_load_factor) - 1.0);
    }

    return critical_stall_aoa;
}

Degrees FlightEnvelopeCalculator::angleOfAttackMargin(
    const AircraftState& state, const AircraftConfiguration& config) {
    if (!state.sensor_status.any_aoa_valid || state.sensor_status.all_aoa_invalid ||
        !std::isfinite(state.angle_of_attack)) {
        return std::numeric_limits<double>::infinity();
    }
    const auto schedule = getStallConfigurationData(
        state.flap_position_deg, state.gear_extended || state.gear_down, config.stall_params);
    const auto critical = calculateCriticalStallAoA(state, schedule.stall_aoa_deg);
    return std::min(config.envelope_limits.max_aoa_deg.hard_limit, critical) -
           state.angle_of_attack;
}

double FlightEnvelopeCalculator::loadFactorMargin(
    const AircraftState& state, const AircraftConfiguration& config) {
    const double load = state.normalLoadFactorG();
    if (!std::isfinite(load)) {
        return std::numeric_limits<double>::infinity();
    }
    return std::min(config.envelope_limits.max_load_factor_g.hard_limit - load,
                    load - config.envelope_limits.min_load_factor_g.hard_limit);
}

Knots FlightEnvelopeCalculator::calculateVmoMmoLimit(Feet altitude_ft, double) const {
    const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
    const double mmo = aircraft_config_.flight_envelope_params.mmo;
    const Feet crossover_altitude =
        aircraft_config_.flight_envelope_params.mach_crossover_altitude_ft;

    if (altitude_ft < crossover_altitude) {
        return vmo;
    } else {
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
    double cl_max_base = aircraft_config_.flight_envelope_params.clean_max_lift_coefficient;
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
    Knots airspeed_knots, double weight_kg, Feet) const {
    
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
    
    return std::make_pair(min_g, max_g);
}

FlapConfiguration FlightEnvelopeCalculator::getFlapConfiguration(double flap_position_deg) const {
    if (flap_configurations_.empty()) {
        return FlapConfiguration{};
    }

    // Find the configuration that matches or exceeds the current position
    for (const auto& config : flap_configurations_) {
        if (flap_position_deg <= config.position_deg + 0.5) {
            return config;
        }
    }
    
    // Return last (most restrictive) configuration if position exceeds all
    return flap_configurations_.back();
}

StatusCode FlightEnvelopeCalculator::setFlapConfigurations(
    const std::vector<FlapConfiguration>& configs) {
    FlightEnvelopeParameters candidate = aircraft_config_.flight_envelope_params;
    candidate.flap_configurations = configs;
    if (!validateFlightEnvelopeParameters(candidate)) {
        return StatusCode::INVALID_CONFIGURATION;
    }

    aircraft_config_.flight_envelope_params = candidate;
    flap_configurations_ = configs;
    return StatusCode::SUCCESS;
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
    double cl_max = aircraft_config_.flight_envelope_params.clean_max_lift_coefficient;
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
    
    double temp_k = calculateISATemperature(altitude_ft) + 273.15;
    double a = std::sqrt(1.4 * GAS_CONSTANT_R * temp_k);  // Speed of sound
    
    double tas_ms = mach * a;  // True airspeed
    
    // Convert TAS to IAS using density ratio
    double rho_ratio = calculateDensityRatio(altitude_ft);
    double ias_ms = tas_ms * std::sqrt(rho_ratio);
    
    return ias_ms / KNOTS_TO_M_S;
}

double FlightEnvelopeCalculator::calculateDensityRatio(Feet altitude_ft) const {
    return calculateDensityRatioWithTemperature(altitude_ft,
                                                calculateISATemperature(altitude_ft));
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

double FlightEnvelopeCalculator::calculateISATemperature(Feet altitude_ft) const {
    double altitude_m = altitude_ft * FEET_TO_METERS;

    // Standard atmosphere temperature model
    // Below tropopause (11,000 m): T = T0 + L * h where L = -0.0065 K/m
    // Above tropopause: T = constant at 216.65 K (-56.5 C)
    const double TROPOPAUSE_ALT_M = 11000.0;
    const double TROPOPAUSE_TEMP_K = 216.65;

    double temp_k;
    if (altitude_m <= TROPOPAUSE_ALT_M) {
        temp_k = SEA_LEVEL_TEMP_K + TEMP_LAPSE_RATE_K_PER_M * altitude_m;
    } else {
        temp_k = TROPOPAUSE_TEMP_K;
    }

    return temp_k - 273.15;  // Convert to Celsius
}

double FlightEnvelopeCalculator::calculateDensityRatioWithTemperature(Feet altitude_ft,
                                                                       double temperature_c) const {
    double altitude_m = altitude_ft * FEET_TO_METERS;

    // Calculate ISA temperature at this altitude
    double isa_temp_c = calculateISATemperature(altitude_ft);
    double isa_temp_k = isa_temp_c + 273.15;
    double actual_temp_k = temperature_c + 273.15;

    // Prevent division by zero or negative temperatures
    if (actual_temp_k < 200.0) actual_temp_k = 200.0;
    if (isa_temp_k < 200.0) isa_temp_k = 200.0;

    // Calculate pressure ratio using ISA model (pressure not affected by local temperature)
    double pressure_ratio;
    const double TROPOPAUSE_ALT_M = 11000.0;

    if (altitude_m <= TROPOPAUSE_ALT_M) {
        double temp_ratio_isa = 1.0 + TEMP_LAPSE_RATE_K_PER_M * altitude_m / SEA_LEVEL_TEMP_K;
        pressure_ratio = std::pow(temp_ratio_isa,
                                  -GRAVITY_M_S2 / (TEMP_LAPSE_RATE_K_PER_M * GAS_CONSTANT_R));
    } else {
        // Above tropopause: pressure continues to decrease exponentially
        double temp_ratio_tropo = 1.0 + TEMP_LAPSE_RATE_K_PER_M * TROPOPAUSE_ALT_M / SEA_LEVEL_TEMP_K;
        double pressure_at_tropo = std::pow(temp_ratio_tropo,
                                            -GRAVITY_M_S2 / (TEMP_LAPSE_RATE_K_PER_M * GAS_CONSTANT_R));
        double altitude_above_tropo = altitude_m - TROPOPAUSE_ALT_M;
        const double TROPOPAUSE_TEMP_K = 216.65;
        pressure_ratio = pressure_at_tropo *
                         std::exp(-GRAVITY_M_S2 * altitude_above_tropo / (GAS_CONSTANT_R * TROPOPAUSE_TEMP_K));
    }

    // Density ratio using ideal gas law: rho/rho0 = (p/p0) * (T0/T_actual)
    // where T_actual is the actual temperature, not ISA
    double density_ratio = pressure_ratio * (SEA_LEVEL_TEMP_K / actual_temp_k);

    return density_ratio;
}

Knots FlightEnvelopeCalculator::calculateStallSpeedWithTemperature(
    double weight_kg, double flap_position_deg, Degrees bank_angle_deg,
    double cg_percent, Feet altitude_ft, double temperature_c) const {

    // Get flap configuration
    auto flap_config = getFlapConfiguration(flap_position_deg);

    // Base CLmax for clean configuration
    double cl_max_base = aircraft_config_.flight_envelope_params.clean_max_lift_coefficient;
    double cl_max = cl_max_base * flap_config.lift_coefficient_mult;

    // Adjust for bank angle (load factor in turn)
    double bank_rad = bank_angle_deg * M_PI / 180.0;
    double load_factor = 1.0 / std::cos(bank_rad);
    if (load_factor > 3.0) load_factor = 3.0;

    // Calculate density ratio with actual temperature
    double rho_ratio = calculateDensityRatioWithTemperature(altitude_ft, temperature_c);
    const double rho0 = 1.225;  // Sea level density kg/m3
    double rho = rho0 * rho_ratio;

    // Stall speed formula: Vs = sqrt(2 * W * n / (rho * S * CLmax))
    double vs_ms = std::sqrt(2.0 * weight_kg * GRAVITY_M_S2 * load_factor /
                             (rho * aircraft_config_.wing_area_m2 * cl_max));

    Knots vs_knots = vs_ms / KNOTS_TO_M_S;

    // CG adjustment (aft CG reduces stall speed slightly)
    double cg_factor = 1.0 - (cg_percent - 25.0) * 0.002;
    vs_knots *= cg_factor;

    return vs_knots;
}

TemperatureAdjustment FlightEnvelopeCalculator::calculateTemperatureAdjustment(
    Feet altitude_ft, double temperature_c) const {

    TemperatureAdjustment adjustment;

    // Validate temperature is within reasonable range
    // Atmospheric temperatures range from about -90C to +60C
    if (temperature_c < -100.0 || temperature_c > 70.0) {
        adjustment.temperature_data_valid = false;
        return adjustment;
    }

    // Calculate ISA temperature at this altitude
    double isa_temp_c = calculateISATemperature(altitude_ft);
    adjustment.isa_deviation_c = temperature_c - isa_temp_c;

    // Calculate density ratios
    adjustment.density_ratio_isa = calculateDensityRatio(altitude_ft);
    adjustment.density_ratio_actual = calculateDensityRatioWithTemperature(altitude_ft, temperature_c);

    // Stall speed factor: Vs proportional to 1/sqrt(rho)
    // Higher temperature = lower density = higher stall speed
    if (adjustment.density_ratio_actual > 0.0 && adjustment.density_ratio_isa > 0.0) {
        adjustment.stall_speed_factor = std::sqrt(adjustment.density_ratio_isa /
                                                   adjustment.density_ratio_actual);
    } else {
        adjustment.stall_speed_factor = 1.0;
    }

    // Control effectiveness factor: proportional to dynamic pressure (rho * V^2)
    // At constant IAS, dynamic pressure decreases with temperature increase
    // This affects control surface effectiveness
    if (adjustment.density_ratio_isa > 0.0) {
        adjustment.control_effectiveness_factor = adjustment.density_ratio_actual /
                                                   adjustment.density_ratio_isa;
        // Clamp to reasonable range
        adjustment.control_effectiveness_factor = std::max(0.7, std::min(1.3,
            adjustment.control_effectiveness_factor));
    } else {
        adjustment.control_effectiveness_factor = 1.0;
    }

    adjustment.temperature_data_valid = true;
    return adjustment;
}

double FlightEnvelopeCalculator::calculateControlEffectivenessFactor(
    Feet altitude_ft, double temperature_c) const {

    TemperatureAdjustment adjustment = calculateTemperatureAdjustment(altitude_ft, temperature_c);

    if (!adjustment.temperature_data_valid) {
        return 1.0;  // Default to nominal if temperature data invalid
    }

    return adjustment.control_effectiveness_factor;
}

} // namespace ap
