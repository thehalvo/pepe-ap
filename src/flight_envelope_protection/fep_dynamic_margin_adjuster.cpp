#include "fep_dynamic_margin_adjuster.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

FEPDynamicMarginAdjuster::FEPDynamicMarginAdjuster(
    const AircraftConfiguration& config,
    const MarginAdjustmentConfig& adjustment_config)
    : aircraft_config_(config),
      adjustment_config_(adjustment_config),
      initialized_(false),
      max_calculation_time_ms_(0.0),
      total_calculation_time_ms_(0.0),
      calculation_count_(0) {

    // Initialize previous margins with baseline
    previous_margins_ = getBaselineMargins();
    last_calculation_time_ = std::chrono::steady_clock::now();

    // Reserve space for history
    margin_history_.reserve(MAX_HISTORY_SIZE);
}

StatusCode FEPDynamicMarginAdjuster::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate configuration
    if (adjustment_config_.min_speed_margin_kts <= 0.0 ||
        adjustment_config_.max_speed_margin_kts <= adjustment_config_.min_speed_margin_kts) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Invalid margin adjustment configuration: speed margins");
        return StatusCode::INVALID_ARGUMENT;
    }

    if (adjustment_config_.min_aoa_margin_deg <= 0.0 ||
        adjustment_config_.max_aoa_margin_deg <= adjustment_config_.min_aoa_margin_deg) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Invalid margin adjustment configuration: AoA margins");
        return StatusCode::INVALID_ARGUMENT;
    }

    // Initialize baseline margins
    previous_margins_ = getBaselineMargins();

    // Initialize timing tracking
    max_calculation_time_ms_ = 0.0;
    total_calculation_time_ms_ = 0.0;
    calculation_count_ = 0;
    recent_calculation_times_.clear();
    recent_calculation_times_.reserve(100);

    initialized_ = true;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Dynamic Margin Adjuster initialized with strategy: " +
               std::to_string(static_cast<int>(adjustment_config_.strategy)));

    return StatusCode::OK;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateDynamicMargins(
    const AircraftState& state,
    const FlightConditionFactors& flight_factors,
    const AircraftConfigFactors& config_factors) {

    auto start_time = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "Margin adjuster not initialized, returning baseline margins");
        return getBaselineMargins();
    }

    // Start with baseline margins
    DynamicMargins margins = getBaselineMargins();
    margins.calculation_time = start_time;
    margins.safety_factor = 1.0;
    std::ostringstream rationale;

    // Apply adjustments based on strategy
    switch (adjustment_config_.strategy) {
        case MarginStrategy::CONSERVATIVE:
            // Use maximum margins for all conditions
            margins.min_speed_warning_margin_kts = adjustment_config_.max_speed_margin_kts;
            margins.max_speed_warning_margin_kts = adjustment_config_.max_speed_margin_kts;
            margins.max_aoa_warning_margin_deg = adjustment_config_.max_aoa_margin_deg;
            margins.safety_factor = 1.5;
            rationale << "Conservative strategy: maximum margins";
            break;

        case MarginStrategy::NOMINAL:
            // Use baseline margins from aircraft configuration
            rationale << "Nominal strategy: baseline margins";
            break;

        case MarginStrategy::AGGRESSIVE:
            // Use minimum safe margins (not recommended for production)
            margins.min_speed_warning_margin_kts = adjustment_config_.min_speed_margin_kts;
            margins.max_speed_warning_margin_kts = adjustment_config_.min_speed_margin_kts;
            margins.max_aoa_warning_margin_deg = adjustment_config_.min_aoa_margin_deg;
            margins.safety_factor = 0.8;
            rationale << "Aggressive strategy: minimum margins";
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Using aggressive margin strategy - not recommended for normal operations");
            break;

        case MarginStrategy::ADAPTIVE:
            // Calculate adaptive margins based on all factors
            std::vector<DynamicMargins> adjustments;

            // Phase-based adjustment
            if (adjustment_config_.enable_phase_adjustment) {
                DynamicMargins phase_adj = calculatePhaseAdjustment(flight_factors.phase, margins);
                adjustments.push_back(phase_adj);
                rationale << "Phase(" << static_cast<int>(flight_factors.phase) << ") ";
            }

            // Weather-based adjustment
            if (adjustment_config_.enable_weather_adjustment) {
                DynamicMargins weather_adj = calculateWeatherAdjustment(flight_factors, margins);
                adjustments.push_back(weather_adj);
                if (flight_factors.turbulence != EnvironmentalCondition::CALM) {
                    rationale << "Turb(" << static_cast<int>(flight_factors.turbulence) << ") ";
                }
            }

            // Configuration-based adjustment
            if (adjustment_config_.enable_config_adjustment) {
                DynamicMargins config_adj = calculateConfigAdjustment(config_factors, margins);
                adjustments.push_back(config_adj);
                if (config_factors.flaps_extended || config_factors.gear_extended) {
                    rationale << "Config(F" << config_factors.flap_position
                             << "G" << config_factors.gear_extended << ") ";
                }
            }

            // Weight/CG adjustment
            if (adjustment_config_.enable_weight_adjustment) {
                DynamicMargins weight_adj = calculateWeightCGAdjustment(config_factors, margins);
                adjustments.push_back(weight_adj);
                rationale << "Wt(" << std::fixed << std::setprecision(2)
                         << config_factors.weight_ratio << ") ";
            }

            // Sensor health adjustment
            if (adjustment_config_.enable_sensor_health_adjustment) {
                DynamicMargins sensor_adj = calculateSensorHealthAdjustment(flight_factors, margins);
                adjustments.push_back(sensor_adj);
                if (flight_factors.sensor_degradation > 0.1) {
                    rationale << "Sensor(" << flight_factors.sensor_degradation << ") ";
                }
            }

            // Temperature adjustment per FR-FEP-01/FR-FEP-05
            if (adjustment_config_.enable_temperature_adjustment && flight_factors.temperature_valid) {
                DynamicMargins temp_adj = calculateTemperatureAdjustment(flight_factors, margins);
                adjustments.push_back(temp_adj);
                if (std::abs(flight_factors.isa_deviation_c) > 10.0) {
                    rationale << "Temp(ISA" << std::showpos << static_cast<int>(flight_factors.isa_deviation_c)
                             << std::noshowpos << "C) ";
                }
            }

            // Combine all adjustments
            if (!adjustments.empty()) {
                margins = combineAdjustments(adjustments);
            }
            break;
    }

    // Apply safety constraints (must never go below minimum safe margins)
    margins = applySafetyConstraints(margins);

    // Apply rate limiting to prevent oscillation
    if (adjustment_config_.enable_adjustment_rate_limiting && calculation_count_ > 0) {
        auto now = std::chrono::steady_clock::now();
        double delta_time = std::chrono::duration<double>(now - last_calculation_time_).count();
        margins = applyRateLimiting(margins, previous_margins_, delta_time);
        last_calculation_time_ = now;
    }

    // Validate margins
    if (!validateMargins(margins)) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Calculated margins failed validation, using baseline");
        margins = getBaselineMargins();
        rationale.str("");
        rationale << "Validation failed - using baseline";
    }

    // Store rationale
    margins.adjustment_rationale = rationale.str();

    // Store for next iteration
    previous_margins_ = margins;

    // Add to history
    if (margin_history_.size() >= MAX_HISTORY_SIZE) {
        margin_history_.erase(margin_history_.begin());
    }
    margin_history_.push_back(margins);

    // Record timing
    auto end_time = std::chrono::steady_clock::now();
    double calc_time = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    recordTiming(calc_time);

    // Check timing requirement
    if (adjustment_config_.enforce_200ms_timing && calc_time > 200.0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "CRITICAL: Margin calculation exceeded 200ms requirement: " +
                    std::to_string(calc_time) + "ms (DO 178C Section 4.2)");
    }

    return margins;
}

DynamicMargins FEPDynamicMarginAdjuster::calculatePhaseAdjustment(
    FlightPhase phase,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;

    switch (phase) {
        case FlightPhase::TAXI:
        case FlightPhase::ROLLOUT:
            // Ground operations - minimal adjustments
            adjusted.safety_factor = 1.0;
            break;

        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::INITIAL_CLIMB:
            // Critical phase - increase margins
            adjusted.min_speed_warning_margin_kts *= adjustment_config_.takeoff_landing_factor;
            adjusted.max_aoa_warning_margin_deg *= adjustment_config_.takeoff_landing_factor;
            adjusted.max_bank_warning_margin_deg *= 1.5;  // Extra conservative on bank
            adjusted.safety_factor = adjustment_config_.takeoff_landing_factor;
            break;

        case FlightPhase::LANDING:
        case FlightPhase::APPROACH:
            // Critical phase - increase margins
            adjusted.min_speed_warning_margin_kts *= adjustment_config_.takeoff_landing_factor;
            adjusted.max_aoa_warning_margin_deg *= adjustment_config_.takeoff_landing_factor;
            adjusted.max_pitch_down_warning_margin_deg *= 1.3;  // Prevent excessive nose-down
            adjusted.safety_factor = adjustment_config_.takeoff_landing_factor;
            break;

        case FlightPhase::CLIMB:
        case FlightPhase::DESCENT:
            // Transitional phases - slight margin increase
            adjusted.min_speed_warning_margin_kts *= 1.1;
            adjusted.max_aoa_warning_margin_deg *= 1.1;
            adjusted.safety_factor = 1.1;
            break;

        case FlightPhase::CRUISE:
            // Stable phase - nominal margins
            adjusted.safety_factor = 1.0;
            break;

        case FlightPhase::EMERGENCY:
            // Emergency - maximum margins
            adjusted.min_speed_warning_margin_kts *= 1.5;
            adjusted.max_speed_warning_margin_kts *= 1.5;
            adjusted.max_aoa_warning_margin_deg *= 1.5;
            adjusted.max_bank_warning_margin_deg *= 1.5;
            adjusted.max_load_factor_warning_margin *= 1.5;
            adjusted.safety_factor = 1.5;
            break;
    }

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateWeatherAdjustment(
    const FlightConditionFactors& factors,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;
    double weather_factor = 1.0;

    // Turbulence adjustment
    switch (factors.turbulence) {
        case EnvironmentalCondition::CALM:
            weather_factor = 1.0;
            break;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            weather_factor = 1.1;
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            weather_factor = adjustment_config_.turbulence_factor * 0.8;  // ~1.2
            break;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            weather_factor = adjustment_config_.turbulence_factor;  // 1.5
            break;
        default:
            weather_factor = 1.0;
            break;
    }

    // Icing adjustment
    if (factors.icing_detected) {
        weather_factor *= adjustment_config_.icing_factor;  // Additional 1.3x
        // Icing particularly affects stall speed
        adjusted.min_speed_warning_margin_kts *= 1.4;
        adjusted.max_aoa_warning_margin_deg *= 1.4;
    }

    // Windshear adjustment
    if (factors.windshear_detected) {
        weather_factor *= adjustment_config_.windshear_factor;  // Additional 1.4x
        // Windshear requires larger speed margins
        adjusted.min_speed_warning_margin_kts *= 1.5;
        adjusted.max_speed_warning_margin_kts *= 1.3;
    }

    // Heavy rain adjustment
    if (factors.heavy_rain) {
        weather_factor *= 1.15;
        // Rain affects lift and control effectiveness
        adjusted.max_aoa_warning_margin_deg *= 1.2;
    }

    // Gust intensity adjustment
    if (factors.gust_intensity > 0.1) {
        double gust_factor = 1.0 + (factors.gust_intensity * 0.3);  // Up to 1.3x
        adjusted.min_speed_warning_margin_kts *= gust_factor;
        adjusted.max_aoa_warning_margin_deg *= gust_factor;
    }

    // Apply combined weather factor to all margins
    adjusted.min_speed_warning_margin_kts *= weather_factor;
    adjusted.max_speed_warning_margin_kts *= weather_factor;
    adjusted.max_aoa_warning_margin_deg *= weather_factor;
    adjusted.max_bank_warning_margin_deg *= weather_factor;
    adjusted.max_pitch_up_warning_margin_deg *= weather_factor;
    adjusted.max_pitch_down_warning_margin_deg *= weather_factor;
    adjusted.max_load_factor_warning_margin *= weather_factor;
    adjusted.min_load_factor_warning_margin *= weather_factor;

    adjusted.safety_factor = weather_factor;

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateConfigAdjustment(
    const AircraftConfigFactors& factors,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;
    double config_factor = 1.0;

    // Flaps configuration
    if (factors.flaps_extended) {
        // More flaps = lower stall speed but different handling
        double flap_factor = 1.0 + (factors.flap_position * 0.05);  // 5% per position
        adjusted.min_speed_warning_margin_kts *= flap_factor;
        adjusted.max_bank_warning_margin_deg *= 1.2;  // Limit bank with flaps
        config_factor *= flap_factor;
    }

    // Gear configuration
    if (factors.gear_extended) {
        // Gear down increases drag and affects handling
        adjusted.min_speed_warning_margin_kts *= 1.1;
        adjusted.max_speed_warning_margin_kts *= 0.9;  // Reduce max speed margin with gear
        config_factor *= 1.1;
    }

    // High altitude operations
    if (factors.high_altitude) {
        // Reduced air density affects control effectiveness
        adjusted.max_bank_warning_margin_deg *= 1.15;
        adjusted.max_load_factor_warning_margin *= 1.1;
        config_factor *= 1.1;
    }

    adjusted.safety_factor = config_factor;

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateWeightCGAdjustment(
    const AircraftConfigFactors& factors,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;

    // Heavy weight adjustment
    if (factors.weight_ratio > 0.85) {  // Above 85% of max weight
        double weight_factor = adjustment_config_.heavy_weight_factor;
        adjusted.min_speed_warning_margin_kts *= weight_factor;
        adjusted.max_load_factor_warning_margin *= weight_factor;
        adjusted.safety_factor = weight_factor;
    }
    // Light weight - can be more aggressive
    else if (factors.weight_ratio < 0.60) {  // Below 60% of max weight
        adjusted.min_speed_warning_margin_kts *= 0.95;
        adjusted.safety_factor = 0.95;
    }

    // Aft CG adjustment (more critical)
    if (factors.cg_position_percent > 30.0) {  // Aft of 30% MAC
        adjusted.max_aoa_warning_margin_deg *= 1.15;
        adjusted.max_pitch_up_warning_margin_deg *= 1.15;
        adjusted.safety_factor *= 1.15;
    }
    // Forward CG adjustment
    else if (factors.cg_position_percent < 20.0) {  // Forward of 20% MAC
        adjusted.min_aoa_warning_margin_deg *= 1.1;
        adjusted.max_pitch_down_warning_margin_deg *= 1.1;
        adjusted.safety_factor *= 1.1;
    }

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateSensorHealthAdjustment(
    const FlightConditionFactors& factors,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;

    // Sensor degradation adjustment
    if (factors.sensor_degradation > 0.1) {  // More than 10% degradation
        double sensor_factor = 1.0 + (factors.sensor_degradation *
                                     (adjustment_config_.degraded_sensor_factor - 1.0));

        // Apply to all margins since we trust sensors less
        adjusted.min_speed_warning_margin_kts *= sensor_factor;
        adjusted.max_speed_warning_margin_kts *= sensor_factor;
        adjusted.max_aoa_warning_margin_deg *= sensor_factor;
        adjusted.max_bank_warning_margin_deg *= sensor_factor;
        adjusted.max_pitch_up_warning_margin_deg *= sensor_factor;
        adjusted.max_pitch_down_warning_margin_deg *= sensor_factor;
        adjusted.max_load_factor_warning_margin *= sensor_factor;
        adjusted.min_load_factor_warning_margin *= sensor_factor;

        adjusted.safety_factor = sensor_factor;
    }

    // System health adjustment
    if (factors.system_health < 0.9) {  // Below 90% health
        double health_factor = 1.0 + ((1.0 - factors.system_health) * 0.5);  // Up to 1.5x

        adjusted.min_speed_warning_margin_kts *= health_factor;
        adjusted.max_aoa_warning_margin_deg *= health_factor;
        adjusted.safety_factor *= health_factor;
    }

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::calculateTemperatureAdjustment(
    const FlightConditionFactors& factors,
    const DynamicMargins& baseline) {

    DynamicMargins adjusted = baseline;

    if (!factors.temperature_valid) {
        return adjusted;
    }

    double isa_deviation = factors.isa_deviation_c;
    double temp_factor = 1.0;

    // Hot conditions: air density decreases, stall speeds increase, control effectiveness decreases
    // This requires increased safety margins
    if (isa_deviation >= adjustment_config_.extreme_hot_threshold_c) {
        // Extreme hot day (ISA+25C or more)
        temp_factor = adjustment_config_.extreme_hot_factor;
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "Extreme hot day detected (ISA+" + std::to_string(static_cast<int>(isa_deviation)) +
                   "C), applying factor " + std::to_string(temp_factor));
    } else if (isa_deviation >= adjustment_config_.hot_threshold_c) {
        // Hot day (ISA+15C to ISA+25C), interpolate factor
        double hot_ratio = (isa_deviation - adjustment_config_.hot_threshold_c) /
                          (adjustment_config_.extreme_hot_threshold_c - adjustment_config_.hot_threshold_c);
        temp_factor = adjustment_config_.hot_day_factor +
                     hot_ratio * (adjustment_config_.extreme_hot_factor - adjustment_config_.hot_day_factor);
    } else if (isa_deviation <= adjustment_config_.cold_threshold_c) {
        // Cold day: air density increases, performance improves
        // Can use slightly reduced margins but still be conservative
        temp_factor = adjustment_config_.cold_day_factor;
    }

    // Apply temperature factor to speed margins (most affected by density changes)
    // Hot = higher stall speeds, so increase minimum speed warning margin
    adjusted.min_speed_warning_margin_kts *= temp_factor;

    // Reduce max speed margin in hot conditions (reduced VMO/MMO margin at altitude)
    if (temp_factor > 1.0) {
        adjusted.max_speed_warning_margin_kts *= (2.0 - temp_factor);  // Inverse relationship
        adjusted.max_speed_warning_margin_kts = std::max(3.0, adjusted.max_speed_warning_margin_kts);
    }

    // Apply to angle of attack margins
    // Hot conditions affect the relationship between IAS and true airspeed
    adjusted.max_aoa_warning_margin_deg *= temp_factor;
    adjusted.min_aoa_warning_margin_deg *= temp_factor;

    // Apply to bank angle margins (reduced control effectiveness in hot/thin air)
    if (temp_factor > 1.0) {
        adjusted.max_bank_warning_margin_deg *= temp_factor;
    }

    // Apply to pitch margins (control surface effectiveness reduced in hot conditions)
    if (temp_factor > 1.0) {
        adjusted.max_pitch_up_warning_margin_deg *= temp_factor;
        adjusted.max_pitch_down_warning_margin_deg *= temp_factor;
    }

    // Apply to load factor margins (structural limits unchanged but approach different in thin air)
    if (temp_factor > 1.0) {
        adjusted.max_load_factor_warning_margin *= (1.0 + (temp_factor - 1.0) * 0.5);
    }

    adjusted.safety_factor = temp_factor;

    return adjusted;
}

DynamicMargins FEPDynamicMarginAdjuster::applySafetyConstraints(const DynamicMargins& margins) {
    DynamicMargins constrained = margins;

    // Speed margin constraints
    constrained.min_speed_warning_margin_kts = std::max(
        adjustment_config_.min_speed_margin_kts,
        std::min(adjustment_config_.max_speed_margin_kts, margins.min_speed_warning_margin_kts));

    constrained.max_speed_warning_margin_kts = std::max(
        adjustment_config_.min_speed_margin_kts,
        std::min(adjustment_config_.max_speed_margin_kts, margins.max_speed_warning_margin_kts));

    // AoA margin constraints
    constrained.max_aoa_warning_margin_deg = std::max(
        adjustment_config_.min_aoa_margin_deg,
        std::min(adjustment_config_.max_aoa_margin_deg, margins.max_aoa_warning_margin_deg));

    constrained.min_aoa_warning_margin_deg = std::max(
        0.5,  // Never less than 0.5 degrees
        std::min(3.0, margins.min_aoa_warning_margin_deg));

    // Bank angle margin constraints
    constrained.max_bank_warning_margin_deg = std::max(
        3.0,  // Never less than 3 degrees
        std::min(10.0, margins.max_bank_warning_margin_deg));

    // Pitch margin constraints
    constrained.max_pitch_up_warning_margin_deg = std::max(
        3.0,  // Never less than 3 degrees
        std::min(10.0, margins.max_pitch_up_warning_margin_deg));

    constrained.max_pitch_down_warning_margin_deg = std::max(
        3.0,  // Never less than 3 degrees
        std::min(10.0, margins.max_pitch_down_warning_margin_deg));

    // Load factor margin constraints
    constrained.max_load_factor_warning_margin = std::max(
        0.1,  // Never less than 0.1g
        std::min(0.5, margins.max_load_factor_warning_margin));

    constrained.min_load_factor_warning_margin = std::max(
        0.1,  // Never less than 0.1g
        std::min(0.5, margins.min_load_factor_warning_margin));

    constrained.safety_factor = std::clamp(margins.safety_factor, 0.5, 2.0);

    return constrained;
}

DynamicMargins FEPDynamicMarginAdjuster::applyRateLimiting(
    const DynamicMargins& new_margins,
    const DynamicMargins& previous_margins,
    double delta_time) {

    if (delta_time <= 0.0) {
        return new_margins;
    }

    DynamicMargins limited = new_margins;
    double max_change = adjustment_config_.max_margin_change_rate * delta_time;

    // Rate limit speed margins
    double speed_change = new_margins.min_speed_warning_margin_kts -
                         previous_margins.min_speed_warning_margin_kts;
    if (std::abs(speed_change) > max_change) {
        limited.min_speed_warning_margin_kts = previous_margins.min_speed_warning_margin_kts +
                                               (speed_change > 0 ? max_change : -max_change);
    }

    speed_change = new_margins.max_speed_warning_margin_kts -
                  previous_margins.max_speed_warning_margin_kts;
    if (std::abs(speed_change) > max_change) {
        limited.max_speed_warning_margin_kts = previous_margins.max_speed_warning_margin_kts +
                                               (speed_change > 0 ? max_change : -max_change);
    }

    // Rate limit AoA margins
    double aoa_change = new_margins.max_aoa_warning_margin_deg -
                       previous_margins.max_aoa_warning_margin_deg;
    if (std::abs(aoa_change) > max_change) {
        limited.max_aoa_warning_margin_deg = previous_margins.max_aoa_warning_margin_deg +
                                            (aoa_change > 0 ? max_change : -max_change);
    }

    return limited;
}

DynamicMargins FEPDynamicMarginAdjuster::combineAdjustments(
    const std::vector<DynamicMargins>& adjustments) {

    if (adjustments.empty()) {
        return getBaselineMargins();
    }

    if (adjustments.size() == 1) {
        return adjustments[0];
    }

    DynamicMargins baseline = getBaselineMargins();
    DynamicMargins combined = baseline;

    const auto combineField = [&adjustments, &baseline](double DynamicMargins::*field) {
        double value = baseline.*field;
        for (const auto& adjustment : adjustments) {
            const double base_value = baseline.*field;
            if (std::abs(base_value) > 1.0e-9) {
                value *= (adjustment.*field) / base_value;
            }
        }
        return value;
    };

    combined.min_speed_warning_margin_kts = combineField(
        &DynamicMargins::min_speed_warning_margin_kts);
    combined.max_speed_warning_margin_kts = combineField(
        &DynamicMargins::max_speed_warning_margin_kts);
    combined.max_aoa_warning_margin_deg = combineField(
        &DynamicMargins::max_aoa_warning_margin_deg);
    combined.min_aoa_warning_margin_deg = combineField(
        &DynamicMargins::min_aoa_warning_margin_deg);
    combined.max_bank_warning_margin_deg = combineField(
        &DynamicMargins::max_bank_warning_margin_deg);
    combined.max_pitch_up_warning_margin_deg = combineField(
        &DynamicMargins::max_pitch_up_warning_margin_deg);
    combined.max_pitch_down_warning_margin_deg = combineField(
        &DynamicMargins::max_pitch_down_warning_margin_deg);
    combined.max_load_factor_warning_margin = combineField(
        &DynamicMargins::max_load_factor_warning_margin);
    combined.min_load_factor_warning_margin = combineField(
        &DynamicMargins::min_load_factor_warning_margin);

    combined.safety_factor = 1.0;
    for (const auto& adjustment : adjustments) {
        combined.safety_factor *= adjustment.safety_factor;
    }

    return combined;
}

bool FEPDynamicMarginAdjuster::validateMargins(const DynamicMargins& margins) {
    // Check for NaN or infinity
    if (!std::isfinite(margins.min_speed_warning_margin_kts) ||
        !std::isfinite(margins.max_speed_warning_margin_kts) ||
        !std::isfinite(margins.max_aoa_warning_margin_deg) ||
        !std::isfinite(margins.safety_factor)) {
        return false;
    }

    // Check for negative values
    if (margins.min_speed_warning_margin_kts <= 0.0 ||
        margins.max_speed_warning_margin_kts <= 0.0 ||
        margins.max_aoa_warning_margin_deg <= 0.0) {
        return false;
    }

    // Check safety factor is reasonable
    if (margins.safety_factor < 0.5 || margins.safety_factor > 2.0) {
        return false;
    }

    return true;
}

void FEPDynamicMarginAdjuster::recordTiming(double calculation_time_ms) {
    calculation_count_++;
    total_calculation_time_ms_ += calculation_time_ms;
    max_calculation_time_ms_ = std::max(max_calculation_time_ms_, calculation_time_ms);

    // Keep last 100 measurements for analysis
    if (recent_calculation_times_.size() >= 100) {
        recent_calculation_times_.erase(recent_calculation_times_.begin());
    }
    recent_calculation_times_.push_back(calculation_time_ms);
}

DynamicMargins FEPDynamicMarginAdjuster::getBaselineMargins() const {
    DynamicMargins baseline;

    // Initialize from aircraft configuration
    baseline.min_speed_warning_margin_kts = 10.0;  // Standard 10 knot margin
    baseline.max_speed_warning_margin_kts =
        aircraft_config_.envelope_limits.vmo_overspeed_margin_knots;

    baseline.max_aoa_warning_margin_deg =
        aircraft_config_.stall_params.warning_margin_deg;
    baseline.min_aoa_warning_margin_deg = 1.0;

    baseline.max_bank_warning_margin_deg = 5.0;
    baseline.max_pitch_up_warning_margin_deg = 5.0;
    baseline.max_pitch_down_warning_margin_deg = 5.0;
    baseline.max_load_factor_warning_margin = 0.2;
    baseline.min_load_factor_warning_margin = 0.2;

    baseline.adjustment_rationale = "Baseline margins from aircraft configuration";
    baseline.safety_factor = 1.0;
    baseline.calculation_time = std::chrono::steady_clock::now();

    return baseline;
}

void FEPDynamicMarginAdjuster::updateConfiguration(const MarginAdjustmentConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    adjustment_config_ = config;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Margin adjustment configuration updated");
}

MarginAdjustmentConfig FEPDynamicMarginAdjuster::getConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return adjustment_config_;
}

void FEPDynamicMarginAdjuster::setStrategy(MarginStrategy strategy) {
    std::lock_guard<std::mutex> lock(mutex_);
    adjustment_config_.strategy = strategy;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Margin adjustment strategy changed to: " +
               std::to_string(static_cast<int>(strategy)));
}

MarginStrategy FEPDynamicMarginAdjuster::getStrategy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return adjustment_config_.strategy;
}

std::pair<double, double> FEPDynamicMarginAdjuster::getTimingStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    double average = (calculation_count_ > 0) ?
                    (total_calculation_time_ms_ / calculation_count_) : 0.0;

    return std::make_pair(max_calculation_time_ms_, average);
}

bool FEPDynamicMarginAdjuster::meetsTimingRequirement() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return max_calculation_time_ms_ <= 200.0;  // DO-178C Section 4.2
}

std::vector<DynamicMargins> FEPDynamicMarginAdjuster::getMarginHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return margin_history_;
}

std::string FEPDynamicMarginAdjuster::generateAdjustmentReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "\n=== FEP Dynamic Margin Adjustment Report ===\n\n";

    report << "Strategy: ";
    switch (adjustment_config_.strategy) {
        case MarginStrategy::CONSERVATIVE:
            report << "CONSERVATIVE\n";
            break;
        case MarginStrategy::NOMINAL:
            report << "NOMINAL\n";
            break;
        case MarginStrategy::AGGRESSIVE:
            report << "AGGRESSIVE\n";
            break;
        case MarginStrategy::ADAPTIVE:
            report << "ADAPTIVE\n";
            break;
    }

    report << "\nTiming Statistics:\n";
    double avg_time = (calculation_count_ > 0) ?
                      (total_calculation_time_ms_ / calculation_count_) : 0.0;
    report << "  Maximum calculation time: " << std::fixed << std::setprecision(2)
           << max_calculation_time_ms_ << " ms\n";
    report << "  Average calculation time: " << avg_time << " ms\n";
    report << "  Total calculations: " << calculation_count_ << "\n";
    report << "  Meets 200ms requirement: "
           << (max_calculation_time_ms_ <= 200.0 ? "YES" : "NO") << "\n";

    if (!previous_margins_.adjustment_rationale.empty()) {
        report << "\nCurrent Adjustment Rationale:\n";
        report << "  " << previous_margins_.adjustment_rationale << "\n";
        report << "  Safety factor: " << previous_margins_.safety_factor << "\n";
    }

    report << "\nCurrent Margins:\n";
    report << "  Min speed warning: " << previous_margins_.min_speed_warning_margin_kts << " kts\n";
    report << "  Max speed warning: " << previous_margins_.max_speed_warning_margin_kts << " kts\n";
    report << "  Max AoA warning: " << previous_margins_.max_aoa_warning_margin_deg << " deg\n";
    report << "  Max bank warning: " << previous_margins_.max_bank_warning_margin_deg << " deg\n";

    return report.str();
}

// Factory implementations

std::unique_ptr<FEPDynamicMarginAdjuster> MarginAdjusterFactory::createConservative(
    const AircraftConfiguration& config) {

    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::CONSERVATIVE;
    adj_config.turbulence_factor = 2.0;      // Double margins in turbulence
    adj_config.icing_factor = 1.5;           // 50% increase in icing
    adj_config.windshear_factor = 1.6;       // 60% increase in windshear
    adj_config.takeoff_landing_factor = 1.4; // 40% increase in critical phases

    return std::make_unique<FEPDynamicMarginAdjuster>(config, adj_config);
}

std::unique_ptr<FEPDynamicMarginAdjuster> MarginAdjusterFactory::createNominal(
    const AircraftConfiguration& config) {

    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::NOMINAL;

    return std::make_unique<FEPDynamicMarginAdjuster>(config, adj_config);
}

std::unique_ptr<FEPDynamicMarginAdjuster> MarginAdjusterFactory::createAdaptive(
    const AircraftConfiguration& config) {

    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::ADAPTIVE;
    adj_config.enable_phase_adjustment = true;
    adj_config.enable_weather_adjustment = true;
    adj_config.enable_config_adjustment = true;
    adj_config.enable_weight_adjustment = true;
    adj_config.enable_sensor_health_adjustment = true;

    return std::make_unique<FEPDynamicMarginAdjuster>(config, adj_config);
}

} // namespace ap
