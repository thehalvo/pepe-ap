#include "stick_pusher_force_calibration.h"
#include "certification.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <sstream>

namespace ap {

StickPusherForceCalibration::StickPusherForceCalibration(const AircraftConfiguration& config)
    : aircraft_config_(config) {
    initializeDefaultTables();
}

StatusCode StickPusherForceCalibration::initialize() {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Initialize stick pusher force calibration for different flight conditions");

    // Validate aircraft configuration parameters
    if (aircraft_config_.mtow_lbs <= 0 || aircraft_config_.mac_feet <= 0) {
        std::cerr << "Invalid aircraft configuration for force calibration" << std::endl;
        return StatusCode::INVALID_PARAMETER;
    }

    // Initialize phase-specific schedules if not already loaded
    if (calibration_tables_.phase_schedules.empty()) {
        initializeDefaultTables();
    }

    // Validate all calibration points against safety limits
    for (const auto& [phase, calibration] : calibration_tables_.phase_schedules) {
        if (!validateCalibration(calibration)) {
            std::cerr << "Invalid calibration for flight phase: "
                      << static_cast<int>(phase) << std::endl;
            return StatusCode::INVALID_CONFIGURATION;
        }
    }

    return StatusCode::OK;
}

ForceCalibrationPoint StickPusherForceCalibration::calculateCalibratedForce(
    double aoa_margin_deg,
    const FlightConditionParameters& conditions,
    double flap_position_deg,
    bool gear_extended,
    ForceSchedulePhase flight_phase) const {

    AP_REQUIREMENT_TRACE("STALL-2.2", "Calculate calibrated stick pusher force for current flight conditions");

    // Get base calibration for configuration
    std::pair<double, bool> config_key{flap_position_deg, gear_extended};
    ForceCalibrationPoint base_calibration;

    // Find closest configuration match
    auto config_it = calibration_tables_.config_forces.find(config_key);
    if (config_it != calibration_tables_.config_forces.end()) {
        base_calibration = config_it->second;
    } else {
        // Find nearest configuration and interpolate
        double min_diff = std::numeric_limits<double>::max();
        for (const auto& [key, cal] : calibration_tables_.config_forces) {
            if (key.second == gear_extended) {
                double diff = std::abs(key.first - flap_position_deg);
                if (diff < min_diff) {
                    min_diff = diff;
                    base_calibration = cal;
                }
            }
        }
    }

    // Apply phase-specific schedule
    auto phase_it = calibration_tables_.phase_schedules.find(flight_phase);
    if (phase_it != calibration_tables_.phase_schedules.end()) {
        const auto& phase_cal = phase_it->second;
        base_calibration.base_force *= phase_cal.base_force;
        base_calibration.initial_force_ratio *= phase_cal.initial_force_ratio;
        base_calibration.ramp_time_sec = std::min(base_calibration.ramp_time_sec,
                                                  phase_cal.ramp_time_sec);
    }

    // Calculate adjustment factors
    double altitude_factor = getAltitudeAdjustmentFactor(conditions.altitude_ft,
                                                         conditions.temperature_c);
    double weight_cg_factor = getWeightCGAdjustmentFactor(conditions.weight_lbs,
                                                          conditions.cg_position_mac);
    double asymmetric_factor = getAsymmetricAdjustmentFactor(conditions.engine_failure,
                                                             conditions.crosswind_component_kt,
                                                             conditions.bank_angle_deg);
    double aoa_margin_factor = calculateAoAMarginFactor(aoa_margin_deg,
                                                        aircraft_config_.stall_params.protection_margin_deg);

    // Apply all adjustments
    ForceCalibrationPoint calibrated = applyAdjustments(base_calibration,
                                                        altitude_factor,
                                                        weight_cg_factor,
                                                        asymmetric_factor,
                                                        aoa_margin_factor);

    // Apply ice contamination if present
    if (conditions.ice_accretion_factor > 0.0) {
        calibrated = applyIceAdjustments(calibrated, conditions.ice_accretion_factor);
    }

    // Apply load factor adjustment for maneuvering
    if (conditions.load_factor_g > 1.1) {
        double load_factor_mult = 1.0 + 0.2 * (conditions.load_factor_g - 1.0);
        calibrated.base_force *= load_factor_mult;
        calibrated.ramp_time_sec /= std::sqrt(load_factor_mult); // Faster response in maneuver
    }

    // Validate final calibration
    if (!validateCalibration(calibrated)) {
        std::cerr << "Force calibration exceeded safety limits, clamping values" << std::endl;

        // Clamp to safety limits
        calibrated.base_force = std::clamp(calibrated.base_force,
                                           calibration_tables_.safety_limits.min_force,
                                           calibration_tables_.safety_limits.max_force);
        calibrated.force_gradient = std::min(calibrated.force_gradient,
                                            calibration_tables_.safety_limits.max_force_gradient);
        calibrated.initial_force_ratio = std::min(calibrated.initial_force_ratio,
                                                  calibration_tables_.safety_limits.max_initial_force);
        calibrated.ramp_time_sec = std::max(calibrated.ramp_time_sec,
                                           calibration_tables_.safety_limits.min_ramp_time);
    }

    return calibrated;
}

double StickPusherForceCalibration::getAltitudeAdjustmentFactor(
    double altitude_ft, double temperature_c) const {

    // Calculate density altitude effect
    double std_temp_c = 15.0 - 0.0019812 * altitude_ft; // Standard temperature
    double temp_deviation = temperature_c - std_temp_c;
    double density_altitude = altitude_ft + 118.8 * temp_deviation;

    // Force reduction at high altitude (reduced control effectiveness)
    double altitude_factor = 1.0;
    if (density_altitude > 5000.0) {
        // Increase force by 2% per 1000ft above 5000ft density altitude
        altitude_factor = 1.0 + 0.02 * (density_altitude - 5000.0) / 1000.0;
        altitude_factor = std::min(altitude_factor, 1.5); // Max 50% increase
    }

    // Use table lookup if available
    if (!calibration_tables_.altitude_temp_factors.empty()) {
        altitude_factor *= interpolateTableValue(calibration_tables_.altitude_temp_factors,
                                                altitude_ft, temperature_c);
    }

    return altitude_factor;
}

double StickPusherForceCalibration::getWeightCGAdjustmentFactor(
    double weight_lbs, double cg_position_mac) const {

    // Normalize weight to MTOW ratio
    double weight_ratio = weight_lbs / aircraft_config_.mtow_lbs;
    weight_ratio = std::clamp(weight_ratio, 0.5, 1.1); // Reasonable bounds

    // CG effects on stick force
    double cg_factor = 1.0;
    double cg_neutral = 0.25; // 25% MAC typical neutral point

    if (cg_position_mac < cg_neutral) {
        // Forward CG - higher stick forces needed
        cg_factor = 1.0 + 2.0 * (cg_neutral - cg_position_mac);
    } else {
        // Aft CG - lower stick forces (but maintain minimum)
        cg_factor = 1.0 - 0.5 * (cg_position_mac - cg_neutral);
        cg_factor = std::max(cg_factor, 0.7); // Minimum 70% force
    }

    // Combined weight and CG effect
    double combined_factor = weight_ratio * cg_factor;

    // Use table lookup if available
    if (!calibration_tables_.weight_cg_factors.empty()) {
        combined_factor *= interpolateTableValue(calibration_tables_.weight_cg_factors,
                                                weight_lbs, cg_position_mac);
    }

    return combined_factor;
}

double StickPusherForceCalibration::getAsymmetricAdjustmentFactor(
    bool engine_failure,
    double crosswind_kt,
    double bank_angle_deg) const {

    double factor = 1.0;

    // Engine failure adjustment
    if (engine_failure) {
        factor *= calibration_tables_.asymmetric_factors.engine_failure_mult;
    }

    // Crosswind adjustment (increase force to maintain control)
    if (std::abs(crosswind_kt) > 5.0) {
        factor *= 1.0 + calibration_tables_.asymmetric_factors.crosswind_gradient *
                  (std::abs(crosswind_kt) - 5.0);
    }

    // Bank angle adjustment (coordinated turn effects)
    if (std::abs(bank_angle_deg) > 15.0) {
        factor *= 1.0 + calibration_tables_.asymmetric_factors.bank_angle_gradient *
                  (std::abs(bank_angle_deg) - 15.0);
    }

    return std::min(factor, 1.8); // Maximum 80% increase
}

ForceCalibrationPoint StickPusherForceCalibration::getPhaseSchedule(
    ForceSchedulePhase phase) const {

    auto it = calibration_tables_.phase_schedules.find(phase);
    if (it != calibration_tables_.phase_schedules.end()) {
        return it->second;
    }

    // Default to cruise phase if not found
    return calibration_tables_.phase_schedules.at(ForceSchedulePhase::CRUISE);
}

ForceCalibrationPoint StickPusherForceCalibration::applyIceAdjustments(
    const ForceCalibrationPoint& base_calibration,
    double ice_factor) const {

    ForceCalibrationPoint adjusted = base_calibration;

    // Increase base force with ice contamination
    adjusted.base_force *= 1.0 + calibration_tables_.ice_factors.force_increase_gradient * ice_factor;
    adjusted.base_force += calibration_tables_.ice_factors.initial_force_increase * ice_factor;

    // Increase buffet simulation with ice
    adjusted.modulation_amplitude += calibration_tables_.ice_factors.modulation_amp_increase * ice_factor;
    adjusted.modulation_frequency = 12.0 + 4.0 * ice_factor; // 12-16 Hz with ice

    // Faster activation with ice (reduced margin)
    adjusted.ramp_time_sec *= 1.0 - calibration_tables_.ice_factors.ramp_time_reduction * ice_factor;
    adjusted.ramp_time_sec = std::max(adjusted.ramp_time_sec, 0.5); // Min 0.5 seconds

    // Increase initial force ratio for immediate response
    adjusted.initial_force_ratio = std::min(0.5 + 0.3 * ice_factor, 0.8);

    return adjusted;
}

bool StickPusherForceCalibration::validateCalibration(
    const ForceCalibrationPoint& calibration) const {

    return calibration.base_force >= calibration_tables_.safety_limits.min_force &&
           calibration.base_force <= calibration_tables_.safety_limits.max_force &&
           calibration.force_gradient <= calibration_tables_.safety_limits.max_force_gradient &&
           calibration.initial_force_ratio <= calibration_tables_.safety_limits.max_initial_force &&
           calibration.ramp_time_sec >= calibration_tables_.safety_limits.min_ramp_time &&
           calibration.max_force_limit <= calibration_tables_.safety_limits.max_force;
}

double StickPusherForceCalibration::getMinimumEffectiveForce(
    const FlightConditionParameters& conditions) const {

    // Base minimum force
    double min_force = calibration_tables_.safety_limits.min_force;

    // Increase minimum for critical conditions
    if (conditions.engine_failure) {
        min_force *= 1.2;
    }

    if (conditions.ice_accretion_factor > 0.2) {
        min_force *= 1.0 + 0.5 * conditions.ice_accretion_factor;
    }

    if (conditions.altitude_ft > 20000.0) {
        min_force *= 1.0 + 0.1 * (conditions.altitude_ft - 20000.0) / 10000.0;
    }

    return std::min(min_force, 0.5); // Cap at 50% force
}

StatusCode StickPusherForceCalibration::loadCalibrationTables(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open calibration file: " << filename << std::endl;
        return StatusCode::FILE_NOT_FOUND;
    }

    // TODO: Implement file parsing for calibration tables
    // For now, use default tables

    return StatusCode::OK;
}

void StickPusherForceCalibration::initializeDefaultTables() {
    // Configuration-specific base forces
    // Format: {flap_position, gear_extended} -> calibration
    calibration_tables_.config_forces = {
        // Clean configuration
        {{0.0, false}, {0.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0}},

        // Approach configurations
        {{15.0, false}, {0.55, 0.12, 0.35, 1.3, 0.05, 8.0, 1.0}},
        {{15.0, true}, {0.58, 0.13, 0.35, 1.3, 0.05, 8.0, 1.0}},

        // Landing configurations
        {{25.0, true}, {0.62, 0.15, 0.4, 1.2, 0.08, 10.0, 1.0}},
        {{30.0, true}, {0.65, 0.15, 0.4, 1.1, 0.1, 10.0, 1.0}},
        {{40.0, true}, {0.7, 0.18, 0.45, 1.0, 0.12, 12.0, 1.0}}
    };

    // Phase-specific schedules
    calibration_tables_.phase_schedules = {
        {ForceSchedulePhase::TAKEOFF,   {0.7, 0.1, 0.25, 2.0, 0.0, 0.0, 0.8}},   // Reduced to prevent rotation issues
        {ForceSchedulePhase::CLIMB,     {0.9, 0.12, 0.3, 1.5, 0.0, 0.0, 1.0}},   // Near normal
        {ForceSchedulePhase::CRUISE,    {1.0, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0}},    // Normal baseline
        {ForceSchedulePhase::DESCENT,   {1.0, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0}},    // Normal
        {ForceSchedulePhase::APPROACH,  {1.1, 0.15, 0.35, 1.2, 0.05, 8.0, 1.0}}, // Enhanced for safety
        {ForceSchedulePhase::LANDING,   {1.15, 0.15, 0.4, 1.0, 0.08, 10.0, 1.0}},// Quick response
        {ForceSchedulePhase::GO_AROUND, {0.85, 0.12, 0.3, 1.3, 0.0, 0.0, 0.9}}   // Balanced for climb
    };

    // Asymmetric condition factors
    calibration_tables_.asymmetric_factors = {
        1.3,    // engine_failure_mult - 30% increase
        0.015,  // crosswind_gradient - 1.5% per knot
        0.01    // bank_angle_gradient - 1% per degree
    };

    // Ice contamination factors
    calibration_tables_.ice_factors = {
        0.5,    // force_increase_gradient - 50% increase at full ice
        0.1,    // initial_force_increase - 10% base increase
        0.15,   // modulation_amp_increase - Buffet increase
        0.3     // ramp_time_reduction - 30% faster with ice
    };

    // Safety limits
    calibration_tables_.safety_limits = {
        0.2,    // min_force - 20% minimum
        1.0,    // max_force - 100% maximum
        0.3,    // max_force_gradient - 30% per degree AoA
        0.8,    // max_initial_force - 80% initial
        0.5     // min_ramp_time - 0.5 seconds minimum
    };
}

double StickPusherForceCalibration::interpolateTableValue(
    const std::map<double, std::map<double, double>>& table,
    double x, double y) const {

    // Simple bilinear interpolation
    // Find surrounding points
    auto x_lower = table.lower_bound(x);
    auto x_upper = x_lower;

    if (x_lower == table.begin()) {
        x_upper = std::next(x_lower);
    } else if (x_lower == table.end()) {
        x_lower = std::prev(x_lower);
        x_upper = x_lower;
    } else {
        x_upper = x_lower;
        x_lower = std::prev(x_lower);
    }

    // Interpolate in x direction for both bounds
    auto interpolate_y = [](const std::map<double, double>& y_map, double y_val) -> double {
        auto y_lower = y_map.lower_bound(y_val);
        if (y_lower == y_map.begin()) {
            return y_lower->second;
        } else if (y_lower == y_map.end()) {
            return std::prev(y_lower)->second;
        }

        auto y_upper = y_lower;
        y_lower = std::prev(y_lower);

        double y_ratio = (y_val - y_lower->first) / (y_upper->first - y_lower->first);
        return y_lower->second + y_ratio * (y_upper->second - y_lower->second);
    };

    double val_lower = interpolate_y(x_lower->second, y);
    double val_upper = interpolate_y(x_upper->second, y);

    if (x_lower == x_upper) {
        return val_lower;
    }

    double x_ratio = (x - x_lower->first) / (x_upper->first - x_lower->first);
    return val_lower + x_ratio * (val_upper - val_lower);
}

ForceCalibrationPoint StickPusherForceCalibration::applyAdjustments(
    const ForceCalibrationPoint& base,
    double altitude_factor,
    double weight_cg_factor,
    double asymmetric_factor,
    double aoa_margin_factor) const {

    ForceCalibrationPoint adjusted = base;

    // Apply all adjustment factors
    double total_factor = altitude_factor * weight_cg_factor *
                         asymmetric_factor * aoa_margin_factor;

    adjusted.base_force *= total_factor;
    adjusted.force_gradient *= std::sqrt(total_factor); // Less aggressive scaling for gradient

    // Adjust timing based on urgency
    if (total_factor > 1.2) {
        // More urgent conditions - faster response
        adjusted.ramp_time_sec /= std::sqrt(total_factor);
        adjusted.initial_force_ratio = std::min(adjusted.initial_force_ratio * 1.2, 0.8);
    }

    return adjusted;
}

double StickPusherForceCalibration::calculateAoAMarginFactor(
    double aoa_margin_deg, double protection_margin_deg) const {

    if (aoa_margin_deg >= protection_margin_deg) {
        return 0.0; // No force needed above protection margin
    }

    // Normalized margin (0 = at stall, 1 = at protection margin)
    double normalized = std::max(0.0, aoa_margin_deg) / protection_margin_deg;

    // Exponential increase as approaching stall
    return 1.0 + 2.0 * std::pow(1.0 - normalized, 2.0);
}

ForceSchedulePhase StickPusherForceCalibration::determineFlightPhase(
    const FlightConditionParameters& conditions,
    double flap_position_deg,
    bool gear_extended) const {

    // Simple phase determination logic
    if (conditions.altitude_ft < 1000.0 && conditions.weight_lbs > aircraft_config_.mtow_lbs * 0.9) {
        return ForceSchedulePhase::TAKEOFF;
    }

    if (gear_extended && flap_position_deg > 20.0) {
        if (conditions.altitude_ft < 500.0) {
            return ForceSchedulePhase::LANDING;
        }
        return ForceSchedulePhase::APPROACH;
    }

    if (conditions.altitude_ft > 10000.0) {
        return ForceSchedulePhase::CRUISE;
    }

    // TODO: Add more sophisticated phase detection
    return ForceSchedulePhase::CRUISE;
}

std::unique_ptr<StickPusherForceCalibration> createForceCalibration(
    const AircraftConfiguration& config) {
    return std::make_unique<StickPusherForceCalibration>(config);
}

} // namespace ap