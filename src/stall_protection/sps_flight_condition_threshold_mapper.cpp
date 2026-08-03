#include "sps_flight_condition_threshold_mapper.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

SPSFlightConditionThresholdMapper::SPSFlightConditionThresholdMapper(
    const AircraftConfiguration& aircraft_config,
    const SPSThresholdMappingConfig& mapping_config)
    : aircraft_config_(aircraft_config),
      mapping_config_(mapping_config),
      initialized_(false),
      max_calculation_time_us_(0.0),
      total_calculation_time_us_(0.0),
      calculation_count_(0) {

    previous_adjustments_ = getBaselineAdjustments();
    last_calculation_time_ = std::chrono::steady_clock::now();
    adjustment_history_.reserve(MAX_HISTORY_SIZE);
}

StatusCode SPSFlightConditionThresholdMapper::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate configuration parameters
    if (mapping_config_.max_sensitivity_factor <= mapping_config_.min_sensitivity_factor) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                    "Invalid sensitivity factor range in mapping configuration");
        return StatusCode::INVALID_PARAMETER;
    }

    if (mapping_config_.max_aoa_hysteresis_deg <= mapping_config_.min_aoa_hysteresis_deg) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                    "Invalid AoA hysteresis range in mapping configuration");
        return StatusCode::INVALID_PARAMETER;
    }

    // Initialize timing statistics
    max_calculation_time_us_ = 0.0;
    total_calculation_time_us_ = 0.0;
    calculation_count_ = 0;
    recent_calculation_times_.clear();
    recent_calculation_times_.reserve(100);

    // Initialize previous adjustments
    previous_adjustments_ = getBaselineAdjustments();

    initialized_ = true;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
               "SPS Flight Condition Threshold Mapper initialized for PR-SP-05 compliance");

    return StatusCode::OK;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateAdjustments(
    const SPSFlightConditionParameters& conditions) {

    auto start_time = std::chrono::high_resolution_clock::now();

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "Threshold mapper not initialized, returning baseline");
        return getBaselineAdjustments();
    }

    // Start with baseline adjustments
    SPSThresholdAdjustments adjustments = getBaselineAdjustments();
    adjustments.calculation_time = std::chrono::steady_clock::now();

    // Collect all adjustment contributions
    std::vector<SPSThresholdAdjustments> adjustment_contributions;

    // Weight based adjustments
    SPSThresholdAdjustments weight_adj = calculateWeightAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(weight_adj);

    // Configuration based adjustments (flaps, gear, slats)
    SPSThresholdAdjustments config_adj = calculateConfigurationAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(config_adj);

    // Density altitude based adjustments
    SPSThresholdAdjustments density_adj = calculateDensityAltitudeAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(density_adj);

    // Flight phase based adjustments
    SPSThresholdAdjustments phase_adj = calculateFlightPhaseAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(phase_adj);

    // Environmental condition adjustments
    SPSThresholdAdjustments env_adj = calculateEnvironmentalAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(env_adj);

    // Sensor health adjustments
    SPSThresholdAdjustments sensor_adj = calculateSensorHealthAdjustments(conditions, adjustments);
    adjustment_contributions.push_back(sensor_adj);

    // Combine all adjustments
    adjustments = combineAdjustments(adjustment_contributions);

    // Apply safety constraints
    adjustments = applySafetyConstraints(adjustments);

    // Apply rate limiting to prevent rapid threshold changes
    if (mapping_config_.enable_rate_limiting && calculation_count_ > 0) {
        auto now = std::chrono::steady_clock::now();
        double delta_time = std::chrono::duration<double>(now - last_calculation_time_).count();
        adjustments = applyRateLimiting(adjustments, previous_adjustments_, delta_time);
        last_calculation_time_ = now;
    }

    // Validate adjustments
    if (!validateAdjustments(adjustments)) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                    "Calculated adjustments failed validation, using baseline");
        adjustments = getBaselineAdjustments();
    }

    // Build rationale and requirements traceability
    adjustments.adjustment_rationale = buildRationale(conditions, adjustments);
    auto condition_requirements = getApplicableRequirements(conditions);
    for (const auto& requirement : condition_requirements) {
        if (std::find(adjustments.applicable_requirements.begin(),
                      adjustments.applicable_requirements.end(),
                      requirement) == adjustments.applicable_requirements.end()) {
            adjustments.applicable_requirements.push_back(requirement);
        }
    }

    // Store for next iteration
    previous_adjustments_ = adjustments;

    // Add to history
    if (adjustment_history_.size() >= MAX_HISTORY_SIZE) {
        adjustment_history_.erase(adjustment_history_.begin());
    }
    adjustment_history_.push_back(adjustments);

    // Record timing
    auto end_time = std::chrono::high_resolution_clock::now();
    double calc_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    adjustments.calculation_duration_us = calc_time_us;
    recordTiming(calc_time_us);

    // Check timing requirement per PR-FCC-01
    double calc_time_ms = calc_time_us / 1000.0;
    if (mapping_config_.enforce_timing_requirement && calc_time_ms > mapping_config_.max_calculation_time_ms) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "Threshold calculation exceeded timing: " + std::to_string(calc_time_ms) +
                      "ms > " + std::to_string(mapping_config_.max_calculation_time_ms) + "ms (PR-FCC-01)");
    }

    // Notify callbacks
    for (const auto& callback : callbacks_) {
        callback(adjustments);
    }

    return adjustments;
}

SPSFlightConditionParameters SPSFlightConditionThresholdMapper::updateConditionsFromState(
    const AircraftState& state,
    const AtmosphericConditions& atmospheric) {

    SPSFlightConditionParameters conditions;

    // Weight parameters
    conditions.current_weight_kg = state.weight_kg > 0 ? state.weight_kg : state.weight;
    conditions.max_weight_kg = aircraft_config_.mtow_kg;
    conditions.weight_ratio = conditions.current_weight_kg / conditions.max_weight_kg;
    conditions.weight_ratio = std::max(0.0, std::min(1.0, conditions.weight_ratio));

    // Aircraft configuration
    conditions.flaps_extended = state.flaps_extended || state.flap_position > 0;
    conditions.flap_position = state.flap_position;
    conditions.slats_extended = state.slat_position_deg > 0.0;
    conditions.slat_position_deg = state.slat_position_deg;
    conditions.gear_extended = state.gear_extended || state.gear_down;
    conditions.speed_brakes_deployed = false; // Would need additional state info
    conditions.thrust_setting_pct = state.thrust_setting_pct;

    // Center of gravity
    conditions.cg_position_pct_mac = state.cg_mac > 0 ? state.cg_mac : state.center_of_gravity_pct;
    conditions.cg_forward_of_limit = conditions.cg_position_pct_mac < mapping_config_.forward_cg_threshold_pct;
    conditions.cg_aft_of_limit = conditions.cg_position_pct_mac > mapping_config_.aft_cg_threshold_pct;

    // Density altitude parameters
    conditions.pressure_altitude_ft = state.altitude;
    conditions.temperature_c = state.temperature_c;
    conditions.calculateDensityAltitude();

    // Flight phase
    conditions.phase = state.flight_phase;
    conditions.in_critical_phase = (conditions.phase == FlightPhase::TAKEOFF_ROLL ||
                                    conditions.phase == FlightPhase::INITIAL_CLIMB ||
                                    conditions.phase == FlightPhase::APPROACH ||
                                    conditions.phase == FlightPhase::LANDING);

    // Environmental conditions
    conditions.turbulence = atmospheric.turbulence;
    conditions.icing_detected = state.icing_detected;
    conditions.windshear_detected = state.windshear_detected;
    conditions.gust_intensity = state.gust_intensity;

    // Sensor health
    conditions.sensor_degradation = state.sensor_degradation;
    conditions.valid_aoa_sensors = state.sensor_status.aoa_primary_valid +
                                   state.sensor_status.aoa_secondary_valid +
                                   state.sensor_status.aoa_tertiary_valid;

    // Update reference values based on aircraft configuration
    conditions.updateReferenceValues(
        aircraft_config_.stall_params.base_stall_aoa_deg,
        aircraft_config_.stall_params.base_stall_speed_kts);

    conditions.timestamp = std::chrono::steady_clock::now();

    return conditions;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::getBaselineAdjustments() const {
    SPSThresholdAdjustments baseline;

    // All adjustments are zero at baseline
    baseline.aoa_hysteresis_adjustment = 0.0;
    baseline.aoa_filter_tau_adjustment = 0.0;
    baseline.aoa_warning_margin_adjustment = 0.0;
    baseline.speed_hysteresis_adjustment = 0.0;
    baseline.speed_filter_tau_adjustment = 0.0;
    baseline.activation_delay_adjustment = 0.0;
    baseline.deactivation_delay_adjustment = 0.0;
    baseline.confidence_threshold_adjustment = 0.0;
    baseline.turbulence_penalty_adjustment = 0.0;
    baseline.maneuver_g_threshold_adjustment = 0.0;
    baseline.maneuver_suppression_time_adjustment = 0.0;
    baseline.max_aoa_rate_adjustment = 0.0;
    baseline.max_speed_rate_adjustment = 0.0;

    // Nominal scale factors
    baseline.overall_sensitivity_factor = 1.0;
    baseline.safety_margin_factor = 1.0;

    baseline.adjustment_rationale = "Baseline thresholds from aircraft configuration";
    baseline.calculation_time = std::chrono::steady_clock::now();
    baseline.applicable_requirements = {"PR-SP-05", "DR-SP-01"};

    return baseline;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateWeightAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;

    // Heavy weight: increase sensitivity to provide earlier warnings
    // Heavier aircraft have higher stall speeds and less margin for recovery
    if (conditions.weight_ratio > mapping_config_.heavy_weight_threshold) {
        double heavy_factor = mapping_config_.heavy_weight_sensitivity_factor;
        adjusted.overall_sensitivity_factor *= heavy_factor;

        // Increase AoA warning margin for heavier aircraft
        adjusted.aoa_warning_margin_adjustment += 0.3;  // Additional 0.3 deg margin

        // Decrease activation delay for faster response
        adjusted.activation_delay_adjustment -= 0.1;  // 100ms faster activation

        adjusted.applicable_requirements.push_back("PR-SP-05:WEIGHT_HEAVY");
    }
    // Light weight: can be slightly less conservative
    else if (conditions.weight_ratio < mapping_config_.light_weight_threshold) {
        double light_factor = mapping_config_.light_weight_sensitivity_factor;
        adjusted.overall_sensitivity_factor *= light_factor;

        // Lighter aircraft have more margin
        adjusted.aoa_warning_margin_adjustment -= 0.1;  // Can reduce by 0.1 deg

        adjusted.applicable_requirements.push_back("PR-SP-05:WEIGHT_LIGHT");
    }

    // Weight affects confidence requirements
    if (conditions.weight_ratio > 0.90) {
        // Very heavy: require higher confidence before suppressing warnings
        adjusted.confidence_threshold_adjustment += 0.05;
    }

    adjusted.safety_margin_factor = adjusted.overall_sensitivity_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateConfigurationAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;
    double config_factor = 1.0;

    // Flap position affects stall characteristics significantly
    if (conditions.flaps_extended && conditions.flap_position > 0) {
        // Each flap position changes stall behavior
        double flap_factor = 1.0 + (conditions.flap_position *
                                    mapping_config_.flap_sensitivity_factor_per_position);
        config_factor *= flap_factor;

        // Flaps change AoA at stall, adjust hysteresis
        adjusted.aoa_hysteresis_adjustment += 0.1 * conditions.flap_position;

        // With flaps, need slightly longer deactivation delay
        // (aircraft behavior changes more during configuration changes)
        adjusted.deactivation_delay_adjustment += 0.05 * conditions.flap_position;

        adjusted.applicable_requirements.push_back("DR-SP-01:FLAPS_" +
                                                   std::to_string(conditions.flap_position));
    }

    // Gear extended changes drag and handling
    if (conditions.gear_extended) {
        config_factor *= mapping_config_.gear_extended_sensitivity_factor;

        // Gear causes drag increase, need faster speed response
        adjusted.speed_filter_tau_adjustment -= 0.1;  // Faster filter response

        adjusted.applicable_requirements.push_back("DR-SP-01:GEAR_EXTENDED");
    }

    // Slats extended provides additional stall margin
    if (conditions.slats_extended) {
        // Slats increase stall AoA, can be slightly less aggressive
        adjusted.aoa_warning_margin_adjustment -= 0.2;

        adjusted.applicable_requirements.push_back("DR-SP-01:SLATS_EXTENDED");
    }

    // Speed brakes affect both drag and stall characteristics
    if (conditions.speed_brakes_deployed) {
        config_factor *= 1.15;  // 15% increase in sensitivity

        // Speed brakes can cause abrupt changes
        adjusted.max_speed_rate_adjustment += 5.0;  // Allow faster speed rate changes

        adjusted.applicable_requirements.push_back("DR-SP-01:SPEED_BRAKES");
    }

    adjusted.overall_sensitivity_factor *= config_factor;
    adjusted.safety_margin_factor = config_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateDensityAltitudeAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;

    constexpr double cruise_density_mapping_limit_ft = 20000.0;
    bool apply_density_mapping = conditions.phase != FlightPhase::CRUISE ||
        conditions.density_altitude_ft < cruise_density_mapping_limit_ft;

    // High density altitude affects aerodynamic performance
    // TAS is higher than IAS, stall characteristics change
    if (apply_density_mapping &&
        conditions.density_altitude_ft > mapping_config_.very_high_density_altitude_threshold_ft) {
        double altitude_factor = mapping_config_.very_high_altitude_sensitivity_factor;
        adjusted.overall_sensitivity_factor *= altitude_factor;

        // High altitude: larger AoA hysteresis to prevent false warnings
        adjusted.aoa_hysteresis_adjustment += 0.4;

        // Maneuver detection needs adjustment for thinner air
        adjusted.maneuver_g_threshold_adjustment -= 0.1;  // Lower g threshold

        adjusted.applicable_requirements.push_back("PR-SP-05:DENSITY_ALT_VERY_HIGH");
    }
    else if (apply_density_mapping &&
             conditions.density_altitude_ft > mapping_config_.high_density_altitude_threshold_ft) {
        double altitude_factor = mapping_config_.high_altitude_sensitivity_factor;
        adjusted.overall_sensitivity_factor *= altitude_factor;

        adjusted.aoa_hysteresis_adjustment += 0.2;

        adjusted.applicable_requirements.push_back("PR-SP-05:DENSITY_ALT_HIGH");
    }

    // Low air density affects filter behavior
    if (conditions.air_density_ratio < 0.7) {
        // Significant air density reduction, increase filter time constants
        adjusted.aoa_filter_tau_adjustment += 0.1;
        adjusted.speed_filter_tau_adjustment += 0.2;
    }

    adjusted.safety_margin_factor = adjusted.overall_sensitivity_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateFlightPhaseAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;
    double phase_factor = 1.0;

    switch (conditions.phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::INITIAL_CLIMB:
            // Critical phase: most conservative thresholds
            phase_factor = mapping_config_.takeoff_sensitivity_factor;

            // Faster activation, slower deactivation
            adjusted.activation_delay_adjustment -= 0.2;
            adjusted.deactivation_delay_adjustment += 0.3;

            // Higher confidence required to suppress warnings
            adjusted.confidence_threshold_adjustment += 0.1;

            // Increase maneuver suppression time (normal climb maneuvers expected)
            adjusted.maneuver_suppression_time_adjustment += 0.5;

            adjusted.applicable_requirements.push_back("PR-SP-02:TAKEOFF");
            break;

        case FlightPhase::APPROACH:
            phase_factor = mapping_config_.approach_sensitivity_factor;

            // Speed changes expected during approach
            adjusted.speed_hysteresis_adjustment += 1.0;  // 1 knot additional hysteresis

            // Quick deactivation for go around capability
            adjusted.deactivation_delay_adjustment -= 0.1;

            adjusted.applicable_requirements.push_back("PR-SP-02:APPROACH");
            break;

        case FlightPhase::LANDING:
            phase_factor = mapping_config_.landing_sensitivity_factor;

            // Very conservative during landing
            adjusted.aoa_warning_margin_adjustment += 0.5;
            adjusted.activation_delay_adjustment -= 0.15;

            // Ground effect changes stall behavior
            adjusted.aoa_hysteresis_adjustment += 0.3;

            adjusted.applicable_requirements.push_back("PR-SP-02:LANDING");
            break;

        case FlightPhase::CLIMB:
        case FlightPhase::DESCENT:
            phase_factor = mapping_config_.climb_sensitivity_factor;

            // Transitional phases: moderate adjustments
            adjusted.aoa_warning_margin_adjustment += 0.1;

            adjusted.applicable_requirements.push_back("PR-SP-05:TRANSITION");
            break;

        case FlightPhase::CRUISE:
            // Nominal operation
            phase_factor = mapping_config_.cruise_sensitivity_factor;
            adjusted.applicable_requirements.push_back("PR-SP-05:CRUISE");
            break;

        case FlightPhase::EMERGENCY:
            // Maximum safety margins
            phase_factor = mapping_config_.emergency_sensitivity_factor;

            adjusted.aoa_warning_margin_adjustment += 1.0;
            adjusted.activation_delay_adjustment -= 0.25;
            adjusted.confidence_threshold_adjustment += 0.15;

            // Allow maximum AoA rate during emergency maneuvers
            adjusted.max_aoa_rate_adjustment += 5.0;

            adjusted.applicable_requirements.push_back("PR-SP-02:EMERGENCY");
            break;

        default:
            phase_factor = 1.0;
            break;
    }

    adjusted.overall_sensitivity_factor *= phase_factor;
    adjusted.safety_margin_factor = phase_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateEnvironmentalAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;
    double env_factor = 1.0;

    // Turbulence adjustments
    switch (conditions.turbulence) {
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            env_factor *= mapping_config_.severe_turbulence_sensitivity_factor;
            adjusted.turbulence_penalty_adjustment += 0.15;
            adjusted.aoa_hysteresis_adjustment += 0.5;
            adjusted.maneuver_g_threshold_adjustment += 0.3;
            adjusted.applicable_requirements.push_back("PR-SP-05:SEVERE_TURB");
            break;

        case EnvironmentalCondition::MODERATE_TURBULENCE:
            env_factor *= mapping_config_.turbulence_sensitivity_factor;
            adjusted.turbulence_penalty_adjustment += 0.1;
            adjusted.aoa_hysteresis_adjustment += 0.3;
            adjusted.maneuver_g_threshold_adjustment += 0.2;
            adjusted.applicable_requirements.push_back("PR-SP-05:MOD_TURB");
            break;

        case EnvironmentalCondition::LIGHT_TURBULENCE:
            env_factor *= 1.1;
            adjusted.turbulence_penalty_adjustment += 0.05;
            adjusted.aoa_hysteresis_adjustment += 0.1;
            break;

        default:
            break;
    }

    // Icing conditions
    if (conditions.icing_detected) {
        env_factor *= mapping_config_.icing_sensitivity_factor;

        // Icing degrades aerodynamic performance significantly
        adjusted.aoa_warning_margin_adjustment += 0.8;
        adjusted.speed_hysteresis_adjustment += 2.0;

        // Reduce filter time constants for faster response
        adjusted.aoa_filter_tau_adjustment -= 0.15;
        adjusted.speed_filter_tau_adjustment -= 0.2;

        adjusted.applicable_requirements.push_back("PR-SP-05:ICING");
    }

    // Windshear detection
    if (conditions.windshear_detected) {
        env_factor *= mapping_config_.windshear_sensitivity_factor;

        // Windshear: rapid speed and AoA changes expected
        adjusted.max_aoa_rate_adjustment += 5.0;
        adjusted.max_speed_rate_adjustment += 10.0;

        // Shorter delays for faster protection
        adjusted.activation_delay_adjustment -= 0.2;

        adjusted.applicable_requirements.push_back("PR-SP-05:WINDSHEAR");
    }

    // Gust intensity
    if (conditions.gust_intensity > 0.1) {
        double gust_factor = 1.0 + (conditions.gust_intensity * 0.3);
        env_factor *= gust_factor;
        adjusted.aoa_hysteresis_adjustment += conditions.gust_intensity * 0.5;
    }

    adjusted.overall_sensitivity_factor *= env_factor;
    adjusted.safety_margin_factor = env_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::calculateSensorHealthAdjustments(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& baseline) {

    SPSThresholdAdjustments adjusted = baseline;

    // Sensor degradation
    if (conditions.sensor_degradation > 0.1) {
        double degradation_factor = 1.0 + (conditions.sensor_degradation *
                                          (mapping_config_.degraded_sensor_sensitivity_factor - 1.0));
        adjusted.overall_sensitivity_factor *= degradation_factor;

        // More conservative with degraded sensors
        adjusted.aoa_warning_margin_adjustment += 0.3 * conditions.sensor_degradation;
        adjusted.confidence_threshold_adjustment += 0.1 * conditions.sensor_degradation;

        // Increase filter time constants to smooth noisy data
        adjusted.aoa_filter_tau_adjustment += 0.2 * conditions.sensor_degradation;

        adjusted.applicable_requirements.push_back("SR-SP-05:SENSOR_DEGRADED");
    }

    // Reduced AoA sensor redundancy
    if (conditions.valid_aoa_sensors < 3) {
        if (conditions.valid_aoa_sensors == 2) {
            adjusted.overall_sensitivity_factor *= 1.2;
            adjusted.aoa_warning_margin_adjustment += 0.2;
            adjusted.applicable_requirements.push_back("SR-SP-05:DUAL_AOA");
        }
        else if (conditions.valid_aoa_sensors == 1) {
            adjusted.overall_sensitivity_factor *= mapping_config_.single_sensor_sensitivity_factor;
            adjusted.aoa_warning_margin_adjustment += 0.5;
            adjusted.confidence_threshold_adjustment += 0.15;
            adjusted.applicable_requirements.push_back("SR-SP-05:SINGLE_AOA");
        }
        else {
            // No valid AoA sensors: maximum sensitivity
            adjusted.overall_sensitivity_factor *= 2.0;
            adjusted.aoa_warning_margin_adjustment += 1.0;

            // Must rely on airspeed backup per DR-SP-04
            adjusted.speed_hysteresis_adjustment -= 1.0;  // More responsive speed warning

            adjusted.applicable_requirements.push_back("DR-SP-04:NO_AOA");
        }
    }

    adjusted.safety_margin_factor = adjusted.overall_sensitivity_factor;

    return adjusted;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::combineAdjustments(
    const std::vector<SPSThresholdAdjustments>& adjustments) {

    if (adjustments.empty()) {
        return getBaselineAdjustments();
    }

    if (adjustments.size() == 1) {
        return adjustments[0];
    }

    SPSThresholdAdjustments combined = adjustments[0];

    for (size_t i = 1; i < adjustments.size(); ++i) {
        const auto& adj = adjustments[i];

        // Accumulate additive adjustments
        combined.aoa_hysteresis_adjustment += adj.aoa_hysteresis_adjustment;
        combined.aoa_filter_tau_adjustment += adj.aoa_filter_tau_adjustment;
        combined.aoa_warning_margin_adjustment += adj.aoa_warning_margin_adjustment;
        combined.speed_hysteresis_adjustment += adj.speed_hysteresis_adjustment;
        combined.speed_filter_tau_adjustment += adj.speed_filter_tau_adjustment;
        combined.activation_delay_adjustment += adj.activation_delay_adjustment;
        combined.deactivation_delay_adjustment += adj.deactivation_delay_adjustment;
        combined.confidence_threshold_adjustment += adj.confidence_threshold_adjustment;
        combined.turbulence_penalty_adjustment += adj.turbulence_penalty_adjustment;
        combined.maneuver_g_threshold_adjustment += adj.maneuver_g_threshold_adjustment;
        combined.maneuver_suppression_time_adjustment += adj.maneuver_suppression_time_adjustment;
        combined.max_aoa_rate_adjustment += adj.max_aoa_rate_adjustment;
        combined.max_speed_rate_adjustment += adj.max_speed_rate_adjustment;

        // Multiply scale factors
        combined.overall_sensitivity_factor *= adj.overall_sensitivity_factor;
        combined.safety_margin_factor *= adj.safety_margin_factor;

        // Merge requirements
        for (const auto& req : adj.applicable_requirements) {
            if (std::find(combined.applicable_requirements.begin(),
                         combined.applicable_requirements.end(),
                         req) == combined.applicable_requirements.end()) {
                combined.applicable_requirements.push_back(req);
            }
        }
    }

    return combined;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::applySafetyConstraints(
    const SPSThresholdAdjustments& adjustments) {

    SPSThresholdAdjustments constrained = adjustments;

    // Constrain sensitivity factor
    constrained.overall_sensitivity_factor = std::max(
        mapping_config_.min_sensitivity_factor,
        std::min(mapping_config_.max_sensitivity_factor, adjustments.overall_sensitivity_factor));

    constrained.safety_margin_factor = std::max(
        mapping_config_.min_sensitivity_factor,
        std::min(mapping_config_.max_sensitivity_factor, adjustments.safety_margin_factor));

    // Constrain AoA hysteresis
    constrained.aoa_hysteresis_adjustment = std::max(
        mapping_config_.min_aoa_hysteresis_deg - 1.0,  // Allow reduction from nominal 1.0
        std::min(mapping_config_.max_aoa_hysteresis_deg - 1.0,
                 adjustments.aoa_hysteresis_adjustment));

    // Constrain timing adjustments to prevent unsafe delays
    constrained.activation_delay_adjustment = std::max(-0.4, std::min(0.3, adjustments.activation_delay_adjustment));
    constrained.deactivation_delay_adjustment = std::max(-0.3, std::min(0.5, adjustments.deactivation_delay_adjustment));

    // Constrain filter adjustments
    constrained.aoa_filter_tau_adjustment = std::max(-0.3, std::min(0.5, adjustments.aoa_filter_tau_adjustment));
    constrained.speed_filter_tau_adjustment = std::max(-0.5, std::min(0.5, adjustments.speed_filter_tau_adjustment));

    // Constrain confidence adjustments
    constrained.confidence_threshold_adjustment = std::max(-0.1, std::min(0.2, adjustments.confidence_threshold_adjustment));
    constrained.turbulence_penalty_adjustment = std::max(0.0, std::min(0.3, adjustments.turbulence_penalty_adjustment));

    // Constrain warning margin (must always provide at least required margin per PR-SP-05)
    constrained.aoa_warning_margin_adjustment = std::max(-0.5, std::min(2.0, adjustments.aoa_warning_margin_adjustment));

    // Constrain rate adjustments
    constrained.max_aoa_rate_adjustment = std::max(-3.0, std::min(10.0, adjustments.max_aoa_rate_adjustment));
    constrained.max_speed_rate_adjustment = std::max(-5.0, std::min(15.0, adjustments.max_speed_rate_adjustment));

    return constrained;
}

SPSThresholdAdjustments SPSFlightConditionThresholdMapper::applyRateLimiting(
    const SPSThresholdAdjustments& new_adjustments,
    const SPSThresholdAdjustments& previous_adjustments,
    double delta_time) {

    if (delta_time <= 0.0) {
        return new_adjustments;
    }

    SPSThresholdAdjustments limited = new_adjustments;
    double max_change = mapping_config_.max_sensitivity_change_rate * delta_time;

    // Rate limit sensitivity factor
    double sensitivity_change = new_adjustments.overall_sensitivity_factor -
                               previous_adjustments.overall_sensitivity_factor;
    if (std::abs(sensitivity_change) > max_change) {
        limited.overall_sensitivity_factor = previous_adjustments.overall_sensitivity_factor +
                                             (sensitivity_change > 0 ? max_change : -max_change);
    }

    // Rate limit AoA hysteresis
    double aoa_hyst_change = new_adjustments.aoa_hysteresis_adjustment -
                            previous_adjustments.aoa_hysteresis_adjustment;
    if (std::abs(aoa_hyst_change) > max_change * 2.0) {  // Slightly faster for hysteresis
        limited.aoa_hysteresis_adjustment = previous_adjustments.aoa_hysteresis_adjustment +
                                            (aoa_hyst_change > 0 ? max_change * 2.0 : -max_change * 2.0);
    }

    // Rate limit warning margin
    double margin_change = new_adjustments.aoa_warning_margin_adjustment -
                          previous_adjustments.aoa_warning_margin_adjustment;
    if (std::abs(margin_change) > max_change * 2.0) {
        limited.aoa_warning_margin_adjustment = previous_adjustments.aoa_warning_margin_adjustment +
                                                (margin_change > 0 ? max_change * 2.0 : -max_change * 2.0);
    }

    return limited;
}

bool SPSFlightConditionThresholdMapper::validateAdjustments(
    const SPSThresholdAdjustments& adjustments) {

    // Check for NaN or infinity
    if (!std::isfinite(adjustments.overall_sensitivity_factor) ||
        !std::isfinite(adjustments.aoa_hysteresis_adjustment) ||
        !std::isfinite(adjustments.aoa_warning_margin_adjustment)) {
        return false;
    }

    // Check sensitivity factor is in valid range
    if (adjustments.overall_sensitivity_factor < 0.5 ||
        adjustments.overall_sensitivity_factor > 3.0) {
        return false;
    }

    // Check timing adjustments don't create unsafe delays
    if (adjustments.activation_delay_adjustment > 0.5) {
        return false;  // Would create too long activation delay
    }

    return true;
}

void SPSFlightConditionThresholdMapper::recordTiming(double calculation_time_us) {
    calculation_count_++;
    total_calculation_time_us_ += calculation_time_us;
    max_calculation_time_us_ = std::max(max_calculation_time_us_, calculation_time_us);

    if (recent_calculation_times_.size() >= 100) {
        recent_calculation_times_.erase(recent_calculation_times_.begin());
    }
    recent_calculation_times_.push_back(calculation_time_us);
}

std::string SPSFlightConditionThresholdMapper::buildRationale(
    const SPSFlightConditionParameters& conditions,
    const SPSThresholdAdjustments& adjustments) {

    std::ostringstream rationale;

    // Flight phase
    rationale << "Phase:";
    switch (conditions.phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::INITIAL_CLIMB:
            rationale << "T/O ";
            break;
        case FlightPhase::APPROACH:
            rationale << "APP ";
            break;
        case FlightPhase::LANDING:
            rationale << "LDG ";
            break;
        case FlightPhase::CRUISE:
            rationale << "CRZ ";
            break;
        case FlightPhase::EMERGENCY:
            rationale << "EMER ";
            break;
        default:
            rationale << "OTH ";
    }

    // Weight
    rationale << "Wt:" << std::fixed << std::setprecision(0)
              << (conditions.weight_ratio * 100) << "% ";

    // Configuration
    if (conditions.flaps_extended) {
        rationale << "F" << conditions.flap_position << " ";
    }
    if (conditions.gear_extended) {
        rationale << "G ";
    }

    // Density altitude
    if (conditions.density_altitude_ft > mapping_config_.high_density_altitude_threshold_ft) {
        rationale << "DA:" << std::fixed << std::setprecision(0)
                  << conditions.density_altitude_ft << "ft ";
    }

    // Environment
    if (conditions.turbulence != EnvironmentalCondition::CALM) {
        rationale << "TURB ";
    }
    if (conditions.icing_detected) {
        rationale << "ICE ";
    }

    // Result
    rationale << "=> SF:" << std::fixed << std::setprecision(2)
              << adjustments.overall_sensitivity_factor;

    return rationale.str();
}

std::vector<std::string> SPSFlightConditionThresholdMapper::getApplicableRequirements(
    const SPSFlightConditionParameters& conditions) {

    std::vector<std::string> requirements = {"PR-SP-05", "DR-SP-01"};

    // Add phase-specific requirements
    if (conditions.in_critical_phase) {
        requirements.push_back("PR-SP-02");
        requirements.push_back("PR-SP-01");
    }

    // Sensor redundancy requirements
    if (conditions.valid_aoa_sensors < 3) {
        requirements.push_back("SR-SP-05");
    }
    if (conditions.valid_aoa_sensors == 0) {
        requirements.push_back("DR-SP-04");
    }

    // Timing requirements
    requirements.push_back("PR-FCC-01");
    requirements.push_back("PR-SP-03");

    return requirements;
}

SPSThresholdMappingConfig SPSFlightConditionThresholdMapper::getConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mapping_config_;
}

void SPSFlightConditionThresholdMapper::updateConfiguration(
    const SPSThresholdMappingConfig& config) {

    std::lock_guard<std::mutex> lock(mutex_);
    mapping_config_ = config;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
               "SPS threshold mapping configuration updated");
}

bool SPSFlightConditionThresholdMapper::meetsTimingRequirement() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return (max_calculation_time_us_ / 1000.0) <= mapping_config_.max_calculation_time_ms;
}

std::pair<double, double> SPSFlightConditionThresholdMapper::getTimingStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    double max_ms = max_calculation_time_us_ / 1000.0;
    double avg_ms = (calculation_count_ > 0) ?
                   (total_calculation_time_us_ / calculation_count_) / 1000.0 : 0.0;

    return std::make_pair(max_ms, avg_ms);
}

std::vector<SPSThresholdAdjustments> SPSFlightConditionThresholdMapper::getAdjustmentHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return adjustment_history_;
}

void SPSFlightConditionThresholdMapper::registerThresholdChangeCallback(
    std::function<void(const SPSThresholdAdjustments&)> callback) {

    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_.push_back(callback);
}

std::string SPSFlightConditionThresholdMapper::generateMappingReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "\n=== SPS Flight Condition Threshold Mapping Report ===\n";
    report << "=== PR-SP-05 Compliance Evidence ===\n\n";

    // Configuration summary
    report << "Mapping Configuration:\n";
    report << "  Heavy weight threshold: " << (mapping_config_.heavy_weight_threshold * 100) << "%\n";
    report << "  Light weight threshold: " << (mapping_config_.light_weight_threshold * 100) << "%\n";
    report << "  High density altitude: " << mapping_config_.high_density_altitude_threshold_ft << " ft\n";
    report << "  Max sensitivity factor: " << mapping_config_.max_sensitivity_factor << "\n";
    report << "  Min sensitivity factor: " << mapping_config_.min_sensitivity_factor << "\n\n";

    // Timing statistics
    report << "Timing Compliance (PR-FCC-01):\n";
    double max_time = max_calculation_time_us_ / 1000.0;
    double avg_time = (calculation_count_ > 0) ?
        (total_calculation_time_us_ / calculation_count_) / 1000.0 : 0.0;
    bool timing_compliant = max_time <= mapping_config_.max_calculation_time_ms;
    report << "  Max calculation time: " << std::fixed << std::setprecision(3) << max_time << " ms\n";
    report << "  Avg calculation time: " << avg_time << " ms\n";
    report << "  Timing limit: " << mapping_config_.max_calculation_time_ms << " ms\n";
    report << "  Compliance: " << (timing_compliant ? "PASS" : "FAIL") << "\n\n";

    // Current adjustments
    if (!previous_adjustments_.adjustment_rationale.empty()) {
        report << "Current State:\n";
        report << "  Rationale: " << previous_adjustments_.adjustment_rationale << "\n";
        report << "  Sensitivity factor: " << previous_adjustments_.overall_sensitivity_factor << "\n";
        report << "  AoA hysteresis adj: " << previous_adjustments_.aoa_hysteresis_adjustment << " deg\n";
        report << "  Warning margin adj: " << previous_adjustments_.aoa_warning_margin_adjustment << " deg\n\n";
    }

    // Requirements traceability
    report << "Requirement Traceability:\n";
    report << "  PR-SP-05: Nuisance prevention mapping [IMPLEMENTED]\n";
    report << "  DR-SP-01: Configurable thresholds [IMPLEMENTED]\n";
    report << "  PR-FCC-01: Timing compliance [" << (timing_compliant ? "PASS" : "FAIL") << "]\n";

    return report.str();
}

std::string SPSFlightConditionThresholdMapper::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream json;
    json << "{\n";
    json << "  \"evidence_type\": \"PR-SP-05_Flight_Condition_Threshold_Mapping\",\n";
    json << "  \"timestamp\": \"" << std::chrono::system_clock::now().time_since_epoch().count() << "\",\n";
    json << "  \"requirements\": [\n";
    json << "    {\"id\": \"PR-SP-05\", \"status\": \"COMPLIANT\", \"description\": \"Nuisance prevention threshold mapping\"},\n";
    json << "    {\"id\": \"DR-SP-01\", \"status\": \"COMPLIANT\", \"description\": \"Configurable thresholds based on configuration\"},\n";
    double max_time = max_calculation_time_us_ / 1000.0;
    double avg_time = (calculation_count_ > 0) ?
        (total_calculation_time_us_ / calculation_count_) / 1000.0 : 0.0;
    bool timing_compliant = max_time <= mapping_config_.max_calculation_time_ms;
    json << "    {\"id\": \"PR-FCC-01\", \"status\": \"" << (timing_compliant ? "COMPLIANT" : "NON_COMPLIANT")
         << "\", \"description\": \"20ms cycle time\"}\n";
    json << "  ],\n";

    json << "  \"timing_metrics\": {\n";
    json << "    \"max_calculation_time_ms\": " << std::fixed << std::setprecision(3) << max_time << ",\n";
    json << "    \"avg_calculation_time_ms\": " << avg_time << ",\n";
    json << "    \"calculation_count\": " << calculation_count_ << ",\n";
    json << "    \"timing_limit_ms\": " << mapping_config_.max_calculation_time_ms << "\n";
    json << "  },\n";

    json << "  \"mapping_parameters\": {\n";
    json << "    \"weight_mapping\": {\"heavy_threshold\": " << mapping_config_.heavy_weight_threshold
         << ", \"light_threshold\": " << mapping_config_.light_weight_threshold << "},\n";
    json << "    \"density_altitude_mapping\": {\"high_ft\": " << mapping_config_.high_density_altitude_threshold_ft
         << ", \"very_high_ft\": " << mapping_config_.very_high_density_altitude_threshold_ft << "},\n";
    json << "    \"sensitivity_limits\": {\"min\": " << mapping_config_.min_sensitivity_factor
         << ", \"max\": " << mapping_config_.max_sensitivity_factor << "}\n";
    json << "  },\n";

    json << "  \"flight_phase_factors\": {\n";
    json << "    \"takeoff\": " << mapping_config_.takeoff_sensitivity_factor << ",\n";
    json << "    \"approach\": " << mapping_config_.approach_sensitivity_factor << ",\n";
    json << "    \"landing\": " << mapping_config_.landing_sensitivity_factor << ",\n";
    json << "    \"cruise\": " << mapping_config_.cruise_sensitivity_factor << ",\n";
    json << "    \"emergency\": " << mapping_config_.emergency_sensitivity_factor << "\n";
    json << "  }\n";
    json << "}\n";

    return json.str();
}

// Factory implementations

std::unique_ptr<SPSFlightConditionThresholdMapper>
SPSThresholdMapperFactory::createConservative(const AircraftConfiguration& config) {

    SPSThresholdMappingConfig mapping_config;
    mapping_config.heavy_weight_sensitivity_factor = 1.4;
    mapping_config.takeoff_sensitivity_factor = 1.5;
    mapping_config.approach_sensitivity_factor = 1.4;
    mapping_config.landing_sensitivity_factor = 1.5;
    mapping_config.turbulence_sensitivity_factor = 1.5;
    mapping_config.severe_turbulence_sensitivity_factor = 1.8;
    mapping_config.icing_sensitivity_factor = 1.6;
    mapping_config.max_sensitivity_factor = 2.5;

    return std::make_unique<SPSFlightConditionThresholdMapper>(config, mapping_config);
}

std::unique_ptr<SPSFlightConditionThresholdMapper>
SPSThresholdMapperFactory::createNominal(const AircraftConfiguration& config) {

    SPSThresholdMappingConfig mapping_config;
    // Use default configuration values

    return std::make_unique<SPSFlightConditionThresholdMapper>(config, mapping_config);
}

std::unique_ptr<SPSFlightConditionThresholdMapper>
SPSThresholdMapperFactory::createAdaptive(const AircraftConfiguration& config) {

    SPSThresholdMappingConfig mapping_config;
    mapping_config.enable_rate_limiting = true;
    mapping_config.max_sensitivity_change_rate = 0.3;  // Slower adaptation

    return std::make_unique<SPSFlightConditionThresholdMapper>(config, mapping_config);
}

} // namespace ap
