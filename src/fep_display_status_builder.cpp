#include "fep_display_status_builder.h"
#include <algorithm>
#include <cmath>

namespace ap {

FEPDisplayStatusBuilder::FEPDisplayStatusBuilder(FlightEnvelopeProtection* fep)
    : fep_(fep)
    , intervention_logic_(nullptr)
    , degraded_mode_controller_(fep ? fep->getDegradedModeController() : nullptr)
    , warning_coordinator_(nullptr)
    , sequence_number_(0) {
}

void FEPDisplayStatusBuilder::setInterventionLogic(FEPInterventionLogic* logic) {
    intervention_logic_ = logic;
}

void FEPDisplayStatusBuilder::setDegradedModeController(FEPDegradedModeController* controller) {
    degraded_mode_controller_ = controller;
}

void FEPDisplayStatusBuilder::setWarningCoordinator(FEPWarningCoordinator* coordinator) {
    warning_coordinator_ = coordinator;
}

FEPDetailedDisplayStatus FEPDisplayStatusBuilder::build(const AircraftState& state) {
    FEPDetailedDisplayStatus status;

    if (!fep_) {
        status.data_valid = false;
        return status;
    }

    if (!warning_coordinator_) {
        warning_coordinator_ = fep_->getWarningCoordinator();
    }

    // Get current envelope limits from FEP
    std::vector<EnvelopeLimit> limits = fep_->getLimits();

    // Build each component of the detailed status
    status.speed_margins = buildSpeedMargins(limits, state);
    status.aoa_margins = buildAoAMargins(limits, state);
    status.attitude_margins = buildAttitudeMargins(limits, state);
    status.load_factor_margins = buildLoadFactorMargins(limits, state);
    status.protection_authority = buildProtectionAuthority(limits);
    status.warning_intensity = buildWarningIntensity(limits, state);
    status.degradation_status = buildDegradationStatus();

    // Set summary flags
    status.any_limit_approaching = false;
    status.any_limit_exceeded = false;
    for (const auto& limit : limits) {
        if (limit.approaching) {
            status.any_limit_approaching = true;
        }
        if (limit.exceeding) {
            status.any_limit_exceeded = true;
        }
    }

    status.any_protection_active = fep_->isProtectionActive();
    status.system_healthy = !status.degradation_status.is_degraded ||
                           status.degradation_status.protection_available;

    // Set timestamp and validity
    status.timestamp = std::chrono::steady_clock::now();
    status.sequence_number = ++sequence_number_;
    status.data_valid = true;

    return status;
}

FEPSpeedMargins FEPDisplayStatusBuilder::buildSpeedMargins(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state) {

    FEPSpeedMargins margins;

    // Find overspeed (VMO) limit
    const EnvelopeLimit* max_speed = findLimit(limits, LimitType::MAX_SPEED);
    if (max_speed) {
        margins.overspeed_margin = limitToMarginData(*max_speed);
        margins.vmo_limit_kts = max_speed->hard_limit;
    }

    // Find minimum speed limit
    const EnvelopeLimit* min_speed = findLimit(limits, LimitType::MIN_SPEED);
    if (min_speed) {
        margins.min_speed_margin = limitToMarginData(*min_speed);
        margins.stall_speed_kts = min_speed->hard_limit;
        margins.min_maneuver_speed_kts = min_speed->soft_limit;
    }

    // Set speed tape display recommendations
    margins.speed_tape_min = margins.stall_speed_kts - 20.0;
    margins.speed_tape_max = margins.vmo_limit_kts + 20.0;
    margins.safe_speed_band_low = margins.min_maneuver_speed_kts;
    margins.safe_speed_band_high = margins.vmo_limit_kts - 5.0;  // 5 kt margin below VMO

    margins.data_valid = max_speed && min_speed && margins.overspeed_margin.data_valid &&
                         margins.min_speed_margin.data_valid;
    return margins;
}

FEPAoAMargins FEPDisplayStatusBuilder::buildAoAMargins(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state) {

    FEPAoAMargins margins;

    const EnvelopeLimit* max_aoa = findLimit(limits, LimitType::MAX_AOA);
    margins.aoa_margin.data_valid = false;
    if (max_aoa) {
        margins.aoa_margin = limitToMarginData(*max_aoa);
        if (!margins.aoa_margin.data_valid) {
            margins.data_valid = false;
            return margins;
        }
        margins.stall_aoa_deg = max_aoa->hard_limit;
        margins.stick_shaker_aoa_deg = max_aoa->soft_limit;
        margins.alpha_prot_deg = max_aoa->soft_limit - 1.0;  // 1 deg before stick shaker

        // Calculate stick shaker proximity (0 = far, 1 = at stick shaker)
        double current_aoa = max_aoa->current_value;
        double margin_to_shaker = margins.stick_shaker_aoa_deg - current_aoa;
        double warning_range = margins.stall_aoa_deg - margins.alpha_prot_deg;

        if (warning_range > 0.0) {
            double proximity = 1.0 - (margin_to_shaker / warning_range);
            margins.stick_shaker_proximity = std::clamp(proximity, 0.0, 1.0);
        } else {
            margins.stick_shaker_proximity = current_aoa >= margins.stick_shaker_aoa_deg ? 1.0 : 0.0;
        }
    }

    margins.data_valid = (max_aoa != nullptr);
    return margins;
}

FEPAttitudeMargins FEPDisplayStatusBuilder::buildAttitudeMargins(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState&) {

    FEPAttitudeMargins margins;

    // Bank angle margins
    const EnvelopeLimit* max_bank = findLimit(limits, LimitType::MAX_BANK_ANGLE);
    if (max_bank) {
        margins.bank_margin = limitToMarginData(*max_bank);
        margins.max_bank_limit_deg = max_bank->hard_limit;
        margins.current_bank_deg = margins.bank_margin.current_value;
    }

    // Pitch up margins
    const EnvelopeLimit* max_pitch_up = findLimit(limits, LimitType::MAX_PITCH_UP);
    if (max_pitch_up) {
        margins.pitch_up_margin = limitToMarginData(*max_pitch_up);
        margins.max_pitch_up_deg = max_pitch_up->hard_limit;
    }

    // Pitch down margins
    const EnvelopeLimit* max_pitch_down = findLimit(limits, LimitType::MAX_PITCH_DOWN);
    if (max_pitch_down) {
        margins.pitch_down_margin = limitToMarginData(*max_pitch_down);
        margins.max_pitch_down_deg = max_pitch_down->hard_limit;
    }

    margins.current_pitch_deg = margins.pitch_up_margin.current_value;
    margins.data_valid = max_bank && max_pitch_up && max_pitch_down &&
                         margins.bank_margin.data_valid && margins.pitch_up_margin.data_valid &&
                         margins.pitch_down_margin.data_valid;
    return margins;
}

FEPLoadFactorMargins FEPDisplayStatusBuilder::buildLoadFactorMargins(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state) {

    FEPLoadFactorMargins margins;

    const EnvelopeLimit* max_g = findLimit(limits, LimitType::MAX_LOAD_FACTOR);
    if (max_g) {
        margins.positive_g_margin = limitToMarginData(*max_g);
        margins.max_positive_g = max_g->hard_limit;
        margins.current_load_factor = margins.positive_g_margin.current_value;
    }

    const EnvelopeLimit* min_g = findLimit(limits, LimitType::MIN_LOAD_FACTOR);
    if (min_g) {
        margins.negative_g_margin = limitToMarginData(*min_g);
        margins.max_negative_g = min_g->hard_limit;
    }

    // Buffet onset typically around 90% of max G for transport category
    if (max_g) {
        margins.buffet_onset_g = max_g->soft_limit;
    }

    margins.data_valid = max_g && min_g && margins.positive_g_margin.data_valid &&
                         margins.negative_g_margin.data_valid;
    return margins;
}

FEPProtectionAuthority FEPDisplayStatusBuilder::buildProtectionAuthority(
    const std::vector<EnvelopeLimit>& limits) {

    FEPProtectionAuthority authority;

    if (intervention_logic_) {
        // Get intervention strategies from intervention logic
        double max_authority = 0.0;
        InterventionLevel max_level = InterventionLevel::NONE;

        // Check pitch interventions
        auto pitch_strategy = intervention_logic_->getStrategy(LimitType::MAX_AOA);
        authority.pitch_protection_authority = pitch_strategy.intervention_authority;
        authority.pitch_intervention_level = pitch_strategy.current_level;
        if (pitch_strategy.intervention_authority > max_authority) {
            max_authority = pitch_strategy.intervention_authority;
            max_level = pitch_strategy.current_level;
        }

        // Check roll interventions
        auto bank_strategy = intervention_logic_->getStrategy(LimitType::MAX_BANK_ANGLE);
        authority.roll_protection_authority = bank_strategy.intervention_authority;
        authority.roll_intervention_level = bank_strategy.current_level;
        if (bank_strategy.intervention_authority > max_authority) {
            max_authority = bank_strategy.intervention_authority;
            max_level = bank_strategy.current_level;
        }

        authority.fep_authority_percentage = max_authority * 100.0;
        authority.pilot_authority_percentage = (1.0 - max_authority) * 100.0;
        authority.overall_intervention_level = max_level;

        // Pilot can override soft and hard limits but not full override
        authority.pilot_override_available =
            (max_level != InterventionLevel::FULL_OVERRIDE);

        // Calculate override force required (higher authority = more force)
        authority.override_force_required = max_authority;

    } else {
        // No intervention logic, calculate from limits directly
        double max_proximity = 0.0;
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                max_proximity = 1.0;
                break;
            } else if (limit.approaching) {
                double intensity = calculateWarningIntensity(limit);
                max_proximity = std::max(max_proximity, intensity);
            }
        }

        authority.fep_authority_percentage = max_proximity * 100.0;
        authority.pilot_authority_percentage = (1.0 - max_proximity) * 100.0;

        if (max_proximity >= 0.9) {
            authority.overall_intervention_level = InterventionLevel::FULL_OVERRIDE;
        } else if (max_proximity >= 0.7) {
            authority.overall_intervention_level = InterventionLevel::HARD_LIMIT;
        } else if (max_proximity >= 0.5) {
            authority.overall_intervention_level = InterventionLevel::SOFT_LIMIT;
        } else if (max_proximity > 0.0) {
            authority.overall_intervention_level = InterventionLevel::ADVISORY;
        }
    }

    authority.data_valid = true;
    return authority;
}

FEPWarningIntensity FEPDisplayStatusBuilder::buildWarningIntensity(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state) {

    FEPWarningIntensity intensity;
    double underspeed_intensity = 0.0;

    // Calculate per-parameter intensities
    const EnvelopeLimit* max_speed = findLimit(limits, LimitType::MAX_SPEED);
    if (max_speed) {
        intensity.overspeed_intensity = calculateWarningIntensity(*max_speed);
    }

    const EnvelopeLimit* min_speed = findLimit(limits, LimitType::MIN_SPEED);
    const bool underspeed_approaching = min_speed && min_speed->approaching && !min_speed->exceeding;
    const bool underspeed_exceeded = min_speed && min_speed->exceeding;
    if (min_speed) {
        underspeed_intensity = calculateWarningIntensity(*min_speed);
    }

    const EnvelopeLimit* max_aoa = findLimit(limits, LimitType::MAX_AOA);
    if (max_aoa) {
        intensity.stall_intensity = calculateWarningIntensity(*max_aoa);
    }

    const EnvelopeLimit* max_bank = findLimit(limits, LimitType::MAX_BANK_ANGLE);
    if (max_bank) {
        intensity.bank_angle_intensity = calculateWarningIntensity(*max_bank);
    }

    const EnvelopeLimit* max_pitch = findLimit(limits, LimitType::MAX_PITCH_UP);
    if (max_pitch) {
        intensity.pitch_intensity = calculateWarningIntensity(*max_pitch);
    }

    const EnvelopeLimit* max_g = findLimit(limits, LimitType::MAX_LOAD_FACTOR);
    if (max_g) {
        intensity.load_factor_intensity = calculateWarningIntensity(*max_g);
    }

    const EnvelopeLimit* min_g = findLimit(limits, LimitType::MIN_LOAD_FACTOR);
    if (min_g) {
        intensity.load_factor_intensity = std::max(
            intensity.load_factor_intensity, calculateWarningIntensity(*min_g));
    }

    // Overall intensity is the maximum of all
    const double intensity_without_underspeed = std::max({
        intensity.overspeed_intensity,
        intensity.stall_intensity,
        intensity.bank_angle_intensity,
        intensity.pitch_intensity,
        intensity.load_factor_intensity
    });
    intensity.overall_intensity = std::max(intensity_without_underspeed, underspeed_intensity);

    // Get stick shaker intensity from warning coordinator if available
    std::vector<FEPWarningState> active_warnings;
    if (warning_coordinator_) {
        active_warnings = warning_coordinator_->getActiveWarnings();
        auto shaker_state = warning_coordinator_->getStickShakerState();
        intensity.stick_shaker_intensity = shaker_state.intensity;
        intensity.aural_warning_active = shaker_state.active || !active_warnings.empty();
    } else {
        intensity.stick_shaker_intensity = intensity.stall_intensity;
        intensity.aural_warning_active = intensity.stall_intensity > 0.8;
    }

    const bool critical_warning_active = std::any_of(
        active_warnings.begin(), active_warnings.end(),
        [](const FEPWarningState& warning) {
            return warning.type == FEPWarningType::OVERSPEED_CRITICAL ||
                   warning.type == FEPWarningType::UNDERSPEED_CRITICAL ||
                   warning.type == FEPWarningType::STALL_CRITICAL ||
                   warning.type == FEPWarningType::STICK_SHAKER_ACTIVE ||
                   warning.type == FEPWarningType::BANK_ANGLE_CRITICAL ||
                   warning.type == FEPWarningType::LOAD_FACTOR_CRITICAL ||
                   warning.type == FEPWarningType::ENVELOPE_MULTIPLE_LIMITS;
        });
    const bool caution_warning_active = !active_warnings.empty();

    // Determine recommended display color
    if (critical_warning_active || underspeed_exceeded || intensity_without_underspeed >= 0.8) {
        intensity.recommended_display_color = 2;  // Red warning
        intensity.visual_warning_active = true;
        intensity.visual_caution_active = false;
    } else if (caution_warning_active || underspeed_approaching || intensity_without_underspeed >= 0.5) {
        intensity.recommended_display_color = 1;  // Amber caution
        intensity.visual_warning_active = false;
        intensity.visual_caution_active = true;
    } else {
        intensity.recommended_display_color = 0;  // Normal
        intensity.visual_warning_active = false;
        intensity.visual_caution_active = false;
    }

    // Set aural warning priority based on intensity
    if (intensity.aural_warning_active) {
        if (intensity.stall_intensity > 0.9) {
            intensity.aural_warning_priority = 3;  // Highest priority for imminent stall
        } else if (intensity.overall_intensity > 0.8) {
            intensity.aural_warning_priority = 2;
        } else {
            intensity.aural_warning_priority = 1;
        }
    }

    intensity.data_valid = true;
    return intensity;
}

FEPDegradationStatus FEPDisplayStatusBuilder::buildDegradationStatus() {
    FEPDegradationStatus status;

    if (degraded_mode_controller_) {
        FEPDegradedModeState degraded_state = degraded_mode_controller_->getDegradedModeState();

        status.severity = degraded_state.severity;
        status.is_degraded = degraded_state.is_degraded;
        status.protection_available = degraded_state.protection_available;
        status.crew_alert_required = degraded_state.crew_alert_required;

        status.airspeed_protection_degraded = degraded_state.airspeed_degraded;
        status.aoa_protection_degraded = degraded_state.aoa_degraded;
        status.bank_protection_degraded = degraded_state.bank_angle_degraded;
        status.pitch_protection_degraded = degraded_state.pitch_angle_degraded;
        status.load_factor_protection_degraded = degraded_state.load_factor_degraded;

        // Check backup sensor usage
        const auto fused = degraded_mode_controller_->getFusedSensorValues();
        status.using_backup_airspeed = fused.airspeed_valid &&
            (degraded_state.active_airspeed_source != FEPSensorType::AIRSPEED_PRIMARY);
        status.using_backup_aoa = fused.aoa_valid &&
            (degraded_state.active_aoa_source != FEPSensorType::AOA_PRIMARY);
        status.using_computed_aoa = fused.aoa_valid &&
            (degraded_state.active_aoa_source == FEPSensorType::AOA_COMPUTED);
        status.using_backup_attitude = fused.bank_angle_valid &&
            (degraded_state.active_bank_source != FEPSensorType::BANK_ANGLE_PRIMARY);

        // Get confidence levels from fused sensor values
        status.airspeed_confidence = fused.airspeed_valid ? fused.airspeed_confidence : 0.0;
        status.aoa_confidence = fused.aoa_valid ? fused.aoa_confidence : 0.0;
        status.attitude_confidence = fused.bank_angle_valid ? fused.bank_angle_confidence : 0.0;
        status.load_factor_confidence = fused.load_factor_valid ? fused.load_factor_confidence : 0.0;

        // Count active sensors
        auto all_health = degraded_mode_controller_->getAllSensorHealth();
        uint8_t airspeed_count = 0;
        uint8_t aoa_count = 0;
        uint8_t attitude_count = 0;
        for (const auto& health : all_health) {
            if (health.is_valid) {
                if (health.sensor_type == FEPSensorType::AIRSPEED_PRIMARY ||
                    health.sensor_type == FEPSensorType::AIRSPEED_SECONDARY ||
                    health.sensor_type == FEPSensorType::AIRSPEED_STANDBY) {
                    airspeed_count++;
                } else if (health.sensor_type == FEPSensorType::AOA_PRIMARY ||
                           health.sensor_type == FEPSensorType::AOA_SECONDARY ||
                           health.sensor_type == FEPSensorType::AOA_TERTIARY) {
                    aoa_count++;
                } else if (health.sensor_type == FEPSensorType::BANK_ANGLE_PRIMARY ||
                           health.sensor_type == FEPSensorType::BANK_ANGLE_SECONDARY) {
                    attitude_count++;
                }
            }
        }
        status.active_airspeed_sensors = airspeed_count;
        status.active_aoa_sensors = aoa_count;
        status.active_attitude_sensors = attitude_count;

        status.degradation_message = degraded_state.summary;

    } else {
        // No degraded mode controller, assume normal operation
        status.severity = DegradedModeSeverity::NORMAL;
        status.is_degraded = false;
        status.protection_available = true;
    }

    status.data_valid = true;
    return status;
}

EnvelopeMarginData FEPDisplayStatusBuilder::limitToMarginData(const EnvelopeLimit& limit) {
    EnvelopeMarginData data;
    if (!std::isfinite(limit.current_value) || !std::isfinite(limit.soft_limit) ||
        !std::isfinite(limit.hard_limit)) {
        data.data_valid = false;
        return data;
    }

    data.current_value = limit.current_value;
    data.soft_limit = limit.soft_limit;
    data.hard_limit = limit.hard_limit;

    // Calculate margins (positive = within limit, negative = exceeded)
    // Handle both min and max type limits
    if (limit.type == LimitType::MIN_SPEED || limit.type == LimitType::MIN_LOAD_FACTOR ||
        limit.type == LimitType::MIN_AOA || limit.type == LimitType::MAX_PITCH_DOWN) {
        // For minimum limits, margin is current minus limit
        data.margin_to_soft = limit.current_value - limit.soft_limit;
        data.margin_to_hard = limit.current_value - limit.hard_limit;
    } else {
        // For maximum limits, margin is limit minus current
        data.margin_to_soft = limit.soft_limit - limit.current_value;
        data.margin_to_hard = limit.hard_limit - limit.current_value;
    }

    data.margin_percentage = calculateMarginPercentage(
        limit.current_value, limit.soft_limit, limit.hard_limit);

    data.approaching_limit = limit.approaching;
    data.at_limit = limit.exceeding;
    data.data_valid = true;

    return data;
}

double FEPDisplayStatusBuilder::calculateMarginPercentage(double current, double soft, double hard) {
    // Calculate what percentage of the safe operating range remains
    // 100% = at or beyond hard limit (inside safe zone)
    // 0% = at or beyond hard limit (protection zone)

    double range = std::abs(hard - soft);
    if (range < 0.001) {
        return current > hard ? 0.0 : 100.0;
    }

    double margin_from_hard;
    if (hard > soft) {
        // Maximum limit (e.g., VMO, max AoA)
        margin_from_hard = hard - current;
    } else {
        // Minimum limit (e.g., stall speed)
        margin_from_hard = current - hard;
    }

    double percentage = (margin_from_hard / range) * 100.0;
    return std::clamp(percentage, 0.0, 100.0);
}

double FEPDisplayStatusBuilder::calculateWarningIntensity(const EnvelopeLimit& limit) {
    // Calculate warning intensity based on proximity to limit
    // 0.0 = far from limit, 1.0 = at or beyond hard limit

    if (limit.exceeding) {
        return 1.0;
    }

    if (!limit.approaching) {
        return 0.0;
    }

    double range = std::abs(limit.hard_limit - limit.soft_limit);
    if (range < 0.001) {
        return limit.approaching ? 0.5 : 0.0;
    }

    double proximity;
    if (limit.hard_limit > limit.soft_limit) {
        // Maximum limit
        proximity = (limit.current_value - limit.soft_limit) / range;
    } else {
        // Minimum limit
        proximity = (limit.soft_limit - limit.current_value) / range;
    }

    // Map proximity to intensity (0-1 in warning range)
    double intensity = std::clamp(proximity, 0.0, 1.0);

    // Scale to start at 0.3 when approaching begins
    return 0.3 + (intensity * 0.7);
}

const EnvelopeLimit* FEPDisplayStatusBuilder::findLimit(
    const std::vector<EnvelopeLimit>& limits, LimitType type) {

    for (const auto& limit : limits) {
        if (limit.type == type) {
            return &limit;
        }
    }
    return nullptr;
}

std::unique_ptr<FEPDisplayStatusBuilder> createFEPDisplayStatusBuilder(
    FlightEnvelopeProtection* fep) {
    return std::make_unique<FEPDisplayStatusBuilder>(fep);
}

} // namespace ap
