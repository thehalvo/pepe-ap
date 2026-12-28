#include "fep_warning_coordinator.h"
#include "flight_envelope_calculator.h"
#include "logger.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <limits>
#include <utility>

namespace ap {

namespace {

bool hasValidAoA(const AircraftState& state) {
    return state.sensor_status.any_aoa_valid &&
           !state.sensor_status.all_aoa_invalid &&
           std::isfinite(state.angle_of_attack);
}

bool isUsableAoALimit(const EnvelopeLimit& limit) {
    return limit.type == LimitType::MAX_AOA &&
           std::isfinite(limit.soft_limit) &&
           std::isfinite(limit.hard_limit) &&
           std::isfinite(limit.current_value) &&
           limit.hard_limit > 0.0;
}

double getConfiguredAoAThreshold(const std::vector<EnvelopeLimit>& limits,
                                 double fraction) {
    const auto aoa_limit = std::find_if(
        limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
            return limit.type == LimitType::MAX_AOA;
        });
    if (aoa_limit == limits.end() || !isUsableAoALimit(*aoa_limit) ||
        !std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return aoa_limit->hard_limit * fraction;
}

bool hasElevatedAoA(const AircraftState& state,
                    const std::vector<EnvelopeLimit>& limits,
                    double fraction) {
    if (!hasValidAoA(state)) {
        return false;
    }
    const double threshold = getConfiguredAoAThreshold(limits, fraction);
    return std::isfinite(threshold) && state.angle_of_attack > threshold;
}

double getEstimatedStallSpeed(const AircraftState& state,
                              const std::vector<EnvelopeLimit>& limits) {
    if (std::isfinite(state.vstall_current) && state.vstall_current > 0.0) {
        return state.vstall_current;
    }

    const auto minimum_speed_limit = std::find_if(
        limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
            return limit.type == LimitType::MIN_SPEED;
        });
    if (minimum_speed_limit != limits.end() &&
        std::isfinite(minimum_speed_limit->hard_limit) &&
        minimum_speed_limit->hard_limit > 0.0) {
        return minimum_speed_limit->hard_limit / FlightEnvelopeCalculator::STALL_MARGIN_FACTOR;
    }

    return std::numeric_limits<double>::quiet_NaN();
}

void applyDeviceState(StickShakerCoordinationState& state, const StickShaker::DeviceState& device) {
    state.active = device.active;
    state.intensity = device.intensity;
    state.hardware_health = device.hardware_health;
    state.fault_code = device.fault_code;
    if (!device.active) {
        state.primary_reason = StickShakerReason::NONE;
        state.contributing_reasons.clear();
    } else if (!device.requested[static_cast<size_t>(StickShaker::RequestSource::FEP)]) {
        state.primary_reason = device.requested[static_cast<size_t>(StickShaker::RequestSource::SPS)]
            ? StickShakerReason::STALL_PROTECTION : StickShakerReason::NONE;
        state.contributing_reasons.clear();
    }
}

} // namespace

FEPWarningCoordinator::FEPWarningCoordinator(WarningSystem* warning_system,
                                            ExternalWarningInterface* external_warning,
                                            StickShaker* stick_shaker)
    : warning_system_(warning_system),
      external_warning_(external_warning),
      stick_shaker_(stick_shaker),
      timing_violations_(0),
      total_warning_activations_(0),
      stick_shaker_activations_(0),
      caution_light_activations_(0),
      initialized_(false) {

    // Initialize stick shaker state
    stick_shaker_state_.active = false;
    stick_shaker_state_.primary_reason = StickShakerReason::NONE;
    stick_shaker_state_.intensity = 0.0;
    stick_shaker_state_.timing_compliant = true;

    // Initialize caution light state
    caution_light_state_.master_warning_active = false;
    caution_light_state_.master_caution_active = false;
    caution_light_state_.overspeed_light_active = false;
    caution_light_state_.underspeed_light_active = false;
    caution_light_state_.stall_warning_light_active = false;
    caution_light_state_.envelope_protection_light_active = false;
    caution_light_state_.bank_angle_light_active = false;
    caution_light_state_.load_factor_light_active = false;
    caution_light_state_.timing_compliant = true;
}

StatusCode FEPWarningCoordinator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::OK;
    }

    // Register FEP-specific warning configurations
    StatusCode status = registerWarningConfigurations();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to register FEP warning configurations");
        return status;
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Warning Coordinator initialized");

    return StatusCode::OK;
}

StatusCode FEPWarningCoordinator::updateWarnings(const std::vector<EnvelopeLimit>& limits,
                                                 const AircraftState& state, bool shaker_enabled,
                                                 const DynamicEnvelopeLimits* dynamic_limits) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    StatusCode output_status = StatusCode::OK;
    const auto record_output_status = [&output_status](StatusCode status) {
        if (status != StatusCode::OK && output_status == StatusCode::OK) {
            output_status = status;
        }
    };

    std::array<bool, warning_count> desired_warnings{};
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_AOA &&
            (!hasValidAoA(state) || !isUsableAoALimit(limit))) {
            continue;
        }

        FEPWarningType warning_type = determineWarningType(limit);

        if (warning_type == FEPWarningType::NONE) {
            continue;
        }

        const auto index = static_cast<size_t>(warning_type);
        desired_warnings[index] = true;
        if (!warning_states_[index].active) {
            StatusCode status = activateAuralWarningUnlocked(warning_type, limit);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                             "Failed to activate FEP warning: " + getWarningId(warning_type) +
                                 " status=" + std::to_string(static_cast<int>(status)));
                record_output_status(status);
            }
        }
    }

    for (size_t index = 0; index < warning_states_.size(); ++index) {
        const auto warning_type = static_cast<FEPWarningType>(index);
        if (!warning_states_[index].active || desired_warnings[index] ||
            warning_type == FEPWarningType::STICK_SHAKER_ACTIVE) {
            continue;
        }
        StatusCode status = deactivateAuralWarningUnlocked(warning_type);
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to deactivate FEP warning: " + getWarningId(warning_type) +
                             " status=" + std::to_string(static_cast<int>(status)));
            record_output_status(status);
        }
    }

    // Coordinate stick shaker activation
    const StatusCode shaker_status = shaker_enabled
        ? coordinateStickShakerUnlocked(limits, state, dynamic_limits)
        : coordinateStickShakerUnlocked({}, state, dynamic_limits);
    if (shaker_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Stick shaker coordination issue: status=" +
                         std::to_string(static_cast<int>(shaker_status)));
        record_output_status(shaker_status);
    }

    // Update caution lights
    StatusCode lights_status = updateCautionLightsUnlocked(limits, &state);
    if (lights_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Caution light update issue: status=" +
                         std::to_string(static_cast<int>(lights_status)));
        record_output_status(lights_status);
    }

    return output_status;
}

StatusCode FEPWarningCoordinator::coordinateStickShaker(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state,
    const DynamicEnvelopeLimits* dynamic_limits) {

    std::lock_guard<std::mutex> lock(mutex_);

    return coordinateStickShakerUnlocked(limits, state, dynamic_limits);
}

StatusCode FEPWarningCoordinator::coordinateStickShakerUnlocked(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state,
    const DynamicEnvelopeLimits* dynamic_limits) {

    if (!stick_shaker_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Record start time for DO-178C Section 4.2 timing validation
    auto start_time = std::chrono::steady_clock::now();

    // Determine if stick shaker should be active
    bool should_activate = false;
    StickShakerReason primary_reason = StickShakerReason::NONE;
    std::vector<StickShakerReason> contributing_reasons;
    const EnvelopeLimit* shaker_trigger_limit = nullptr;

    // Check each limit for stick shaker activation conditions
    for (const auto& limit : limits) {
        if (shouldActivateStickShaker(limit, state, limits, dynamic_limits)) {
            should_activate = true;
            if (shaker_trigger_limit == nullptr || limit.exceeding) {
                shaker_trigger_limit = &limit;
            }

            StickShakerReason reason = StickShakerReason::NONE;

            // Determine reason based on limit type
            switch (limit.type) {
                case LimitType::MAX_AOA:
                    reason = StickShakerReason::STALL_WARNING;
                    if (primary_reason == StickShakerReason::NONE) {
                        primary_reason = reason;
                    }
                    contributing_reasons.push_back(reason);
                    break;

                case LimitType::MAX_SPEED:
                    // Overspeed with potential stall risk during recovery
                    if (hasElevatedAoA(state, limits, 0.7)) {
                        reason = StickShakerReason::OVERSPEED_STALL_RISK;
                        contributing_reasons.push_back(reason);
                        if (primary_reason == StickShakerReason::NONE) {
                            primary_reason = reason;
                        }
                    }
                    break;

                case LimitType::MAX_BANK_ANGLE:
                    // High bank angle with elevated AoA
                    if (hasElevatedAoA(state, limits, 0.6)) {
                        reason = StickShakerReason::HIGH_AOA_BANK_ANGLE;
                        contributing_reasons.push_back(reason);
                        if (primary_reason == StickShakerReason::NONE) {
                            primary_reason = reason;
                        }
                    }
                    break;

                case LimitType::MAX_LOAD_FACTOR:
                    // High load factor with stall risk
                    if (hasElevatedAoA(state, limits, 0.7)) {
                        reason = StickShakerReason::LOAD_FACTOR_STALL_RISK;
                        contributing_reasons.push_back(reason);
                        if (primary_reason == StickShakerReason::NONE) {
                            primary_reason = reason;
                        }
                    }
                    break;

                default:
                    break;
            }
        }
    }

    // Check for multiple envelope limits
    size_t critical_limits = std::count_if(limits.begin(), limits.end(),
                                          [](const EnvelopeLimit& l) { return l.exceeding; });

    if (critical_limits >= 2 && hasElevatedAoA(state, limits, 0.6)) {
        should_activate = true;
        if (primary_reason == StickShakerReason::NONE) {
            primary_reason = StickShakerReason::MULTIPLE_ENVELOPE_LIMITS;
        }
        contributing_reasons.push_back(StickShakerReason::MULTIPLE_ENVELOPE_LIMITS);
    }

    // Multiple limits can trigger the shaker without an individual limit requesting it.
    const double intensity = should_activate
        ? std::max(0.5, calculateStickShakerIntensity(limits, state, dynamic_limits)) : 0.0;

    const bool was_active = stick_shaker_state_.active;
    const double estimated_stall_speed = getEstimatedStallSpeed(state, limits);
    const StatusCode request_status = stick_shaker_->setRequest(
        StickShaker::RequestSource::FEP, should_activate, intensity,
        state.airspeed, estimated_stall_speed);
    if (request_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Stick shaker request did not reach the device");
    }

    const auto device = stick_shaker_->getDeviceState();
    const bool show_stall_warning = should_activate ||
        device.requested[static_cast<size_t>(StickShaker::RequestSource::SPS)];
    // Keep the stall warning available even if the motor rejects the request.
    StatusCode output_status = StatusCode::OK;
    if (external_warning_ && show_stall_warning != caution_light_state_.stall_warning_light_active) {
        try {
            output_status = show_stall_warning
                ? external_warning_->activateWarning("FEP_STALL_WARNING")
                : external_warning_->deactivateWarning("FEP_STALL_WARNING");
        } catch (...) {
            output_status = StatusCode::ERROR_GENERAL;
        }
        if (output_status == StatusCode::OK) {
            caution_light_state_.stall_warning_light_active = show_stall_warning;
        } else {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to update stall warning light: status=" +
                             std::to_string(static_cast<int>(output_status)));
        }
    }

    stick_shaker_state_.primary_reason = primary_reason;
    stick_shaker_state_.contributing_reasons = std::move(contributing_reasons);
    applyDeviceState(stick_shaker_state_, device);
    if (stick_shaker_state_.active && !was_active) {
        stick_shaker_state_.activation_time = start_time;
        stick_shaker_activations_++;

        // Calculate response time for timing validation
        auto end_time = std::chrono::steady_clock::now();
        stick_shaker_state_.response_time =
            std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

        // Validate 200ms timing requirement (DO-178C Section 4.2)
        stick_shaker_state_.timing_compliant =
            (stick_shaker_state_.response_time.count() <= MAX_INTERVENTION_TIME_MS);

        if (!stick_shaker_state_.timing_compliant) {
            timing_violations_++;
            recordTimingViolation(FEPWarningType::STALL_CRITICAL,
                                stick_shaker_state_.response_time.count(),
                                MAX_INTERVENTION_TIME_MS);

            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "CRITICAL: Stick shaker activation exceeded 200ms timing requirement: " +
                        std::to_string(stick_shaker_state_.response_time.count()) + "ms");
        }

        // Log activation per certification requirements
        std::stringstream ss;
        ss << "Stick shaker activated for ";
        switch (stick_shaker_state_.primary_reason) {
            case StickShakerReason::STALL_PROTECTION:
                ss << "STALL PROTECTION";
                break;
            case StickShakerReason::STALL_WARNING:
                ss << "STALL WARNING";
                break;
            case StickShakerReason::OVERSPEED_STALL_RISK:
                ss << "OVERSPEED with STALL RISK";
                break;
            case StickShakerReason::HIGH_AOA_BANK_ANGLE:
                ss << "HIGH AOA during BANK ANGLE";
                break;
            case StickShakerReason::LOAD_FACTOR_STALL_RISK:
                ss << "LOAD FACTOR with STALL RISK";
                break;
            case StickShakerReason::MULTIPLE_ENVELOPE_LIMITS:
                ss << "MULTIPLE ENVELOPE LIMITS";
                break;
            default:
                ss << "UNKNOWN";
                break;
        }
        ss << ", Intensity: " << stick_shaker_state_.intensity
           << ", AoA: " << state.angle_of_attack << "°"
           << ", Speed: " << state.airspeed << " kts"
           << ", Response time: " << stick_shaker_state_.response_time.count() << "ms";

        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, ss.str());

    } else if (!stick_shaker_state_.active && was_active) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Stick shaker no longer active");
    }

    const bool shaker_warning_active =
        warning_states_[static_cast<size_t>(FEPWarningType::STICK_SHAKER_ACTIVE)].active;
    if (stick_shaker_state_.active && !shaker_warning_active) {
        EnvelopeLimit fallback_limit{
            LimitType::MAX_AOA,
            state.angle_of_attack,
            state.angle_of_attack,
            state.angle_of_attack,
            false,
            false,
            stick_shaker_state_.primary_reason == StickShakerReason::STALL_PROTECTION
                ? "Stall protection" : "Multiple envelope limits"};
        const EnvelopeLimit& warning_limit = shaker_trigger_limit != nullptr
            ? *shaker_trigger_limit
            : fallback_limit;
        StatusCode warning_status = activateAuralWarningUnlocked(
            FEPWarningType::STICK_SHAKER_ACTIVE, warning_limit);
        if (warning_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to publish stick shaker warning to warning system");
            return warning_status;
        }
    } else if (!stick_shaker_state_.active && shaker_warning_active) {
        StatusCode warning_status = deactivateAuralWarningUnlocked(
            FEPWarningType::STICK_SHAKER_ACTIVE);
        if (warning_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to clear stick shaker warning from warning system");
            return warning_status;
        }
    }

    return request_status != StatusCode::OK ? request_status : output_status;
}

StatusCode FEPWarningCoordinator::updateCautionLights(const std::vector<EnvelopeLimit>& limits) {
    std::lock_guard<std::mutex> lock(mutex_);

    return updateCautionLightsUnlocked(limits);
}

StatusCode FEPWarningCoordinator::updateCautionLightsUnlocked(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState* state) {

    if (!external_warning_) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Track which lights should be active
    bool should_activate_overspeed = false;
    bool should_activate_underspeed = false;
    bool should_activate_bank_angle = false;
    bool should_activate_load_factor = false;
    bool should_activate_envelope = false;
    bool should_activate_master_warning = false;
    bool should_activate_master_caution = false;

    // Check each limit for caution light activation
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_AOA && state != nullptr &&
            (!hasValidAoA(*state) || !isUsableAoALimit(limit))) {
            continue;
        }

        if (limit.exceeding) {
            // Red warning conditions
            should_activate_master_warning = true;
            should_activate_envelope = true;

            switch (limit.type) {
                case LimitType::MAX_SPEED:
                    should_activate_overspeed = true;
                    break;
                case LimitType::MIN_SPEED:
                    should_activate_underspeed = true;
                    break;
                case LimitType::MAX_BANK_ANGLE:
                    should_activate_bank_angle = true;
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                case LimitType::MIN_LOAD_FACTOR:
                    should_activate_load_factor = true;
                    break;
                default:
                    break;
            }

        } else if (limit.approaching) {
            // Amber caution conditions
            should_activate_master_caution = true;
            should_activate_envelope = true;

            switch (limit.type) {
                case LimitType::MAX_SPEED:
                    should_activate_overspeed = true;
                    break;
                case LimitType::MIN_SPEED:
                    should_activate_underspeed = true;
                    break;
                case LimitType::MAX_BANK_ANGLE:
                    should_activate_bank_angle = true;
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                case LimitType::MIN_LOAD_FACTOR:
                    should_activate_load_factor = true;
                    break;
                default:
                    break;
            }
        }
    }

    StatusCode output_status = StatusCode::OK;
    const auto update_light = [&](const char* warning_id, bool desired, bool& active,
                                  bool count_activation) {
        if (desired == active) {
            return;
        }

        StatusCode status = StatusCode::ERROR_GENERAL;
        try {
            status = desired
                ? external_warning_->activateWarning(warning_id)
                : external_warning_->deactivateWarning(warning_id);
        } catch (...) {
            status = StatusCode::ERROR_GENERAL;
        }

        if (status == StatusCode::OK) {
            active = desired;
            if (count_activation && desired) {
                caution_light_activations_++;
            }
        } else {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to update caution light: " + std::string(warning_id) +
                             " status=" + std::to_string(static_cast<int>(status)));
            if (output_status == StatusCode::OK) {
                output_status = status;
            }
        }
    };

    update_light("FEP_MASTER_WARNING", should_activate_master_warning,
                 caution_light_state_.master_warning_active, true);
    update_light("FEP_MASTER_CAUTION", should_activate_master_caution,
                 caution_light_state_.master_caution_active, true);
    update_light("FEP_OVERSPEED", should_activate_overspeed,
                 caution_light_state_.overspeed_light_active, false);
    update_light("FEP_UNDERSPEED", should_activate_underspeed,
                 caution_light_state_.underspeed_light_active, false);
    update_light("FEP_BANK_ANGLE", should_activate_bank_angle,
                 caution_light_state_.bank_angle_light_active, false);
    update_light("FEP_LOAD_FACTOR", should_activate_load_factor,
                 caution_light_state_.load_factor_light_active, false);
    update_light("FEP_ENVELOPE_PROTECTION_ACTIVE", should_activate_envelope,
                 caution_light_state_.envelope_protection_light_active, false);

    // Calculate and validate update timing
    auto end_time = std::chrono::steady_clock::now();
    caution_light_state_.last_update = end_time;
    caution_light_state_.update_latency =
        std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Validate 500ms visual display timing requirement
    caution_light_state_.timing_compliant =
        (caution_light_state_.update_latency.count() <= MAX_VISUAL_DISPLAY_TIME_MS);

    if (!caution_light_state_.timing_compliant) {
        timing_violations_++;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Caution light update exceeded 500ms timing requirement: " +
                    std::to_string(caution_light_state_.update_latency.count()) + "ms");
    }

    return output_status;
}

StatusCode FEPWarningCoordinator::activateAuralWarning(
    FEPWarningType type, const EnvelopeLimit& limit) {
    std::lock_guard<std::mutex> lock(mutex_);
    return activateAuralWarningUnlocked(type, limit);
}

StatusCode FEPWarningCoordinator::activateAuralWarningUnlocked(
    FEPWarningType type, const EnvelopeLimit& limit) {
    const auto index = static_cast<size_t>(type);
    if (type == FEPWarningType::NONE || index >= warning_count) return StatusCode::INVALID_PARAMETER;
    if (!warning_system_) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto activation_time = std::chrono::steady_clock::now();

    // Create warning state
    FEPWarningState warning_state;
    warning_state.type = type;
    warning_state.active = true;
    warning_state.activation_time = activation_time;
    warning_state.timing_compliant = true;
    warning_state.stick_shaker_active = (type == FEPWarningType::STICK_SHAKER_ACTIVE);
    warning_state.caution_light_active = false;
    warning_state.limit_name = limit.name;
    warning_state.current_value = limit.current_value;
    warning_state.limit_value = limit.exceeding ? limit.hard_limit : limit.soft_limit;

    // Activate warning in warning system
    std::string warning_id = getWarningId(type);
    StatusCode status = StatusCode::ERROR_GENERAL;
    try {
        status = warning_system_->activateWarning(warning_id);
    } catch (...) {
        status = StatusCode::ERROR_GENERAL;
    }

    if (status != StatusCode::OK) {
        return status;
    }

    total_warning_activations_++;

    // Record timing
    auto end_time = std::chrono::steady_clock::now();
    warning_state.aural_played_time = end_time;
    warning_state.aural_latency =
        std::chrono::duration_cast<std::chrono::milliseconds>(end_time - activation_time);

    // Validate timing
    validateWarningTiming(warning_state);

    // Store warning state
    warning_states_[index] = std::move(warning_state);

    // Update master lights
    updateMasterLights(type, true);

    return StatusCode::OK;
}

StatusCode FEPWarningCoordinator::deactivateAuralWarning(FEPWarningType type) {
    std::lock_guard<std::mutex> lock(mutex_);
    return deactivateAuralWarningUnlocked(type);
}

StatusCode FEPWarningCoordinator::deactivateAuralWarningUnlocked(FEPWarningType type) {
    const auto index = static_cast<size_t>(type);
    if (type == FEPWarningType::NONE || index >= warning_count) return StatusCode::INVALID_PARAMETER;
    if (!warning_system_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Deactivate warning in warning system
    std::string warning_id = getWarningId(type);
    StatusCode status = StatusCode::ERROR_GENERAL;
    try {
        status = warning_system_->deactivateWarning(warning_id);
    } catch (...) {
        status = StatusCode::ERROR_GENERAL;
    }

    if (status != StatusCode::OK && status != StatusCode::NOT_FOUND) {
        return status;
    }

    warning_states_[index].active = false;

    // Update master lights
    updateMasterLights(type, false);

    return StatusCode::OK;
}

std::vector<FEPWarningState> FEPWarningCoordinator::getActiveWarnings() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<FEPWarningState> active_warnings;
    for (const auto& state : warning_states_) {
        if (state.active) {
            active_warnings.push_back(state);
        }
    }

    return active_warnings;
}

StickShakerCoordinationState FEPWarningCoordinator::getStickShakerState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    StickShakerCoordinationState state = stick_shaker_state_;
    if (stick_shaker_) {
        applyDeviceState(state, stick_shaker_->getDeviceState());
    }
    return state;
}

FEPCautionLightState FEPWarningCoordinator::getCautionLightState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return caution_light_state_;
}

bool FEPWarningCoordinator::isTimingCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check all active warnings for timing compliance
    for (const auto& state : warning_states_) {
        if (state.active && !state.timing_compliant) {
            return false;
        }
    }

    // Check stick shaker timing
    if (stick_shaker_state_.active && !stick_shaker_state_.timing_compliant) {
        return false;
    }

    // Check caution light timing
    if (!caution_light_state_.timing_compliant) {
        return false;
    }

    return true;
}

std::pair<size_t, size_t> FEPWarningCoordinator::getTimingComplianceStats() const {
    return std::make_pair(timing_violations_.load(), total_warning_activations_.load());
}

std::string FEPWarningCoordinator::generateTimingCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "=== FEP Warning Timing Certification Report (DO-178C Section 4.2) ===\n\n";

    report << "Requirement: FEP interventions shall occur within 200ms of detection\n";
    report << "Visual display requirement: 500ms maximum latency\n";
    report << "Aural alert requirement: 200ms maximum latency\n\n";

    report << "Statistics:\n";
    report << "  Total warning activations: " << total_warning_activations_.load() << "\n";
    report << "  Stick shaker activations: " << stick_shaker_activations_.load() << "\n";
    report << "  Caution light activations: " << caution_light_activations_.load() << "\n";
    report << "  Timing violations: " << timing_violations_.load() << "\n";

    double compliance_rate = 0.0;
    if (total_warning_activations_.load() > 0) {
        compliance_rate = 100.0 * (1.0 - (static_cast<double>(timing_violations_.load()) /
                                         static_cast<double>(total_warning_activations_.load())));
    }
    report << "  Compliance rate: " << std::fixed << std::setprecision(2) << compliance_rate << "%\n\n";

    report << "Current State:\n";
    const bool shaker_active = stick_shaker_ && stick_shaker_->getDeviceState().active;
    report << "  Stick shaker active: " << (shaker_active ? "YES" : "NO") << "\n";
    if (shaker_active) {
        report << "  Stick shaker response time: " << stick_shaker_state_.response_time.count() << "ms\n";
        report << "  Stick shaker timing compliant: "
               << (stick_shaker_state_.timing_compliant ? "YES" : "NO") << "\n";
    }

    report << "\nCaution Lights:\n";
    report << "  Master warning: " << (caution_light_state_.master_warning_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Master caution: " << (caution_light_state_.master_caution_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Overspeed: " << (caution_light_state_.overspeed_light_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Underspeed: " << (caution_light_state_.underspeed_light_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Stall warning: " << (caution_light_state_.stall_warning_light_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Bank angle: " << (caution_light_state_.bank_angle_light_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Load factor: " << (caution_light_state_.load_factor_light_active ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Update latency: " << caution_light_state_.update_latency.count() << "ms\n";

    if (!timing_violation_history_.empty()) {
        report << "\nTiming Violations History:\n";
        for (const auto& violation : timing_violation_history_) {
            report << "  " << getWarningId(violation.warning_type) << ": "
                   << violation.actual_latency_ms << "ms (required: "
                   << violation.required_latency_ms << "ms) - "
                   << violation.details << "\n";
        }
    }

    report << "\n=== End of Report ===\n";

    return report.str();
}

std::string FEPWarningCoordinator::generateWarningActivationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "=== FEP Warning Activation Report ===\n\n";

    const auto count = std::count_if(warning_states_.begin(), warning_states_.end(),
                                     [](const auto& state) { return state.active; });
    report << "Active Warnings: " << count << "\n\n";

    for (const auto& state : warning_states_) {
        if (state.active) {
            report << "Warning: " << getWarningId(state.type) << "\n";
            report << "  Limit: " << state.limit_name << "\n";
            report << "  Current value: " << state.current_value << "\n";
            report << "  Limit value: " << state.limit_value << "\n";
            report << "  Aural latency: " << state.aural_latency.count() << "ms\n";
            report << "  Visual latency: " << state.visual_latency.count() << "ms\n";
            report << "  Timing compliant: " << (state.timing_compliant ? "YES" : "NO") << "\n";
            report << "  Stick shaker active: " << (state.stick_shaker_active ? "YES" : "NO") << "\n";
            report << "\n";
        }
    }

    report << "=== End of Report ===\n";

    return report.str();
}

// Private methods

FEPWarningType FEPWarningCoordinator::determineWarningType(const EnvelopeLimit& limit) const {
    if (limit.exceeding) {
        // Red warning conditions
        switch (limit.type) {
            case LimitType::MIN_SPEED:
                return FEPWarningType::UNDERSPEED_CRITICAL;
            case LimitType::MAX_SPEED:
                return FEPWarningType::OVERSPEED_CRITICAL;
            case LimitType::MAX_AOA:
                return FEPWarningType::STALL_CRITICAL;
            case LimitType::MAX_BANK_ANGLE:
                return FEPWarningType::BANK_ANGLE_CRITICAL;
            case LimitType::MAX_LOAD_FACTOR:
            case LimitType::MIN_LOAD_FACTOR:
                return FEPWarningType::LOAD_FACTOR_CRITICAL;
            default:
                return FEPWarningType::NONE;
        }
    } else if (limit.approaching) {
        // Amber caution conditions
        switch (limit.type) {
            case LimitType::MIN_SPEED:
                return FEPWarningType::UNDERSPEED_APPROACHING;
            case LimitType::MAX_SPEED:
                return FEPWarningType::OVERSPEED_APPROACHING;
            case LimitType::MAX_AOA:
                return FEPWarningType::STALL_APPROACHING;
            case LimitType::MAX_BANK_ANGLE:
                return FEPWarningType::BANK_ANGLE_EXCESSIVE;
            case LimitType::MAX_PITCH_UP:
                return FEPWarningType::PITCH_UP_EXCESSIVE;
            case LimitType::MAX_PITCH_DOWN:
                return FEPWarningType::PITCH_DOWN_EXCESSIVE;
            case LimitType::MAX_LOAD_FACTOR:
            case LimitType::MIN_LOAD_FACTOR:
                return FEPWarningType::LOAD_FACTOR_HIGH;
            default:
                return FEPWarningType::NONE;
        }
    }

    return FEPWarningType::NONE;
}

bool FEPWarningCoordinator::shouldActivateStickShaker(const EnvelopeLimit& limit,
                                                     const AircraftState& state,
                                                     const std::vector<EnvelopeLimit>& limits,
                                                     const DynamicEnvelopeLimits* dynamic_limits) const {
    // Primary stick shaker activation: Approaching or exceeding stall AoA
    if (limit.type == LimitType::MAX_AOA && hasValidAoA(state) &&
        isUsableAoALimit(limit)) {
        if (dynamic_limits && std::isfinite(dynamic_limits->stick_shaker_aoa)) {
            return state.angle_of_attack >= dynamic_limits->stick_shaker_aoa;
        }
        return limit.approaching || limit.exceeding;
    }

    // Secondary activation: High AoA during other envelope exceedances
    if (limit.type == LimitType::MAX_SPEED && limit.exceeding &&
        hasElevatedAoA(state, limits, 0.7)) {
        return true;
    }

    if (limit.type == LimitType::MAX_BANK_ANGLE && limit.exceeding &&
        hasElevatedAoA(state, limits, 0.6)) {
        return true;
    }

    if (limit.type == LimitType::MAX_LOAD_FACTOR && limit.exceeding &&
        hasElevatedAoA(state, limits, 0.7)) {
        return true;
    }

    return false;
}

StickShakerReason FEPWarningCoordinator::determineStickShakerReason(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state) const {

    // Find the most critical reason
    for (const auto& limit : limits) {
        if (limit.exceeding && limit.type == LimitType::MAX_AOA &&
            hasValidAoA(state) && isUsableAoALimit(limit)) {
            return StickShakerReason::STALL_WARNING;
        }
    }

    // Check for secondary reasons
    size_t critical_limits = std::count_if(limits.begin(), limits.end(),
                                          [](const EnvelopeLimit& l) { return l.exceeding; });

    if (critical_limits >= 2 && hasElevatedAoA(state, limits, 0.6)) {
        return StickShakerReason::MULTIPLE_ENVELOPE_LIMITS;
    }

    for (const auto& limit : limits) {
        if (!limit.exceeding) {
            continue;
        }
        switch (limit.type) {
            case LimitType::MAX_SPEED:
                if (hasElevatedAoA(state, limits, 0.7)) {
                    return StickShakerReason::OVERSPEED_STALL_RISK;
                }
                break;
            case LimitType::MAX_BANK_ANGLE:
                if (hasElevatedAoA(state, limits, 0.6)) {
                    return StickShakerReason::HIGH_AOA_BANK_ANGLE;
                }
                break;
            case LimitType::MAX_LOAD_FACTOR:
                if (hasElevatedAoA(state, limits, 0.7)) {
                    return StickShakerReason::LOAD_FACTOR_STALL_RISK;
                }
                break;
            default:
                break;
        }
    }

    return StickShakerReason::NONE;
}

double FEPWarningCoordinator::calculateStickShakerIntensity(
    const std::vector<EnvelopeLimit>& limits,
    const AircraftState& state,
    const DynamicEnvelopeLimits* dynamic_limits) const {

    double max_intensity = 0.0;

    // Calculate intensity based on how far into the warning/protection zone we are
    for (const auto& limit : limits) {
        if (!shouldActivateStickShaker(limit, state, limits, dynamic_limits)) {
            continue;
        }

        double intensity = 0.5; // Base intensity

        if (limit.type == LimitType::MAX_AOA && dynamic_limits &&
            std::isfinite(dynamic_limits->critical_stall_aoa) &&
            std::isfinite(dynamic_limits->stick_shaker_aoa)) {
            const double range = dynamic_limits->critical_stall_aoa -
                dynamic_limits->stick_shaker_aoa;
            intensity = range > 0.0
                ? std::clamp(
                    (state.angle_of_attack - dynamic_limits->stick_shaker_aoa) / range,
                    0.5,
                    1.0)
                : 0.8;
        } else if (limit.exceeding) {
            // Hard limit exceeded - full intensity
            double range = limit.hard_limit - limit.soft_limit;
            if (range > 0.0) {
                double excess = std::abs(limit.current_value - limit.hard_limit);
                intensity = std::min(1.0, 0.8 + (excess / range) * 0.2);
            } else {
                intensity = 1.0;
            }
        } else if (limit.approaching) {
            // Soft limit exceeded - moderate intensity
            double range = limit.hard_limit - limit.soft_limit;
            if (range > 0.0) {
                double progress = (limit.current_value - limit.soft_limit) / range;
                intensity = 0.5 + (progress * 0.3);
            }
        }

        max_intensity = std::max(max_intensity, intensity);
    }

    return std::min(1.0, max_intensity);
}

StatusCode FEPWarningCoordinator::updateMasterLights(FEPWarningType warning_type, bool active) {
    // Determine if master warning or caution should be activated
    bool is_critical = (warning_type == FEPWarningType::OVERSPEED_CRITICAL ||
                       warning_type == FEPWarningType::UNDERSPEED_CRITICAL ||
                       warning_type == FEPWarningType::STALL_CRITICAL ||
                       warning_type == FEPWarningType::BANK_ANGLE_CRITICAL ||
                       warning_type == FEPWarningType::LOAD_FACTOR_CRITICAL ||
                       warning_type == FEPWarningType::ENVELOPE_MULTIPLE_LIMITS);

    // This is handled by updateCautionLights, so just return OK
    return StatusCode::OK;
}

bool FEPWarningCoordinator::validateWarningTiming(FEPWarningState& warning_state) {
    // Check aural timing (200ms for critical warnings)
    bool is_critical = (warning_state.type == FEPWarningType::OVERSPEED_CRITICAL ||
                       warning_state.type == FEPWarningType::UNDERSPEED_CRITICAL ||
                       warning_state.type == FEPWarningType::STALL_CRITICAL ||
                       warning_state.type == FEPWarningType::STICK_SHAKER_ACTIVE ||
                       warning_state.type == FEPWarningType::BANK_ANGLE_CRITICAL ||
                       warning_state.type == FEPWarningType::LOAD_FACTOR_CRITICAL);

    int64_t max_aural_time = is_critical ? MAX_AURAL_ALERT_TIME_MS : MAX_VISUAL_DISPLAY_TIME_MS;

    bool aural_compliant = (warning_state.aural_latency.count() <= max_aural_time);
    bool visual_compliant = (warning_state.visual_latency.count() <= MAX_VISUAL_DISPLAY_TIME_MS);

    warning_state.timing_compliant = aural_compliant && visual_compliant;

    if (!warning_state.timing_compliant) {
        if (!aural_compliant) {
            recordTimingViolation(warning_state.type,
                                warning_state.aural_latency.count(),
                                max_aural_time);
        }
        if (!visual_compliant) {
            recordTimingViolation(warning_state.type,
                                warning_state.visual_latency.count(),
                                MAX_VISUAL_DISPLAY_TIME_MS);
        }
    }

    return warning_state.timing_compliant;
}

void FEPWarningCoordinator::recordTimingViolation(FEPWarningType warning_type,
                                                  int64_t actual_latency_ms,
                                                  int64_t required_latency_ms) {
    TimingViolationRecord record;
    record.warning_type = warning_type;
    record.timestamp = std::chrono::steady_clock::now();
    record.actual_latency_ms = actual_latency_ms;
    record.required_latency_ms = required_latency_ms;
    record.details = "FEP warning timing violation (DO-178C Section 4.2)";

    timing_violation_history_.push_back(record);

    // Keep history limited to last 100 violations
    if (timing_violation_history_.size() > 100) {
        timing_violation_history_.erase(timing_violation_history_.begin());
    }
}

StatusCode FEPWarningCoordinator::registerWarningConfigurations() {
    if (!warning_system_ || !external_warning_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Register FEP-specific warnings with the warning system
    std::vector<std::pair<FEPWarningType, WarningPriority>> warnings = {
        {FEPWarningType::OVERSPEED_APPROACHING, WarningPriority::MEDIUM},
        {FEPWarningType::OVERSPEED_CRITICAL, WarningPriority::HIGH},
        {FEPWarningType::UNDERSPEED_APPROACHING, WarningPriority::MEDIUM},
        {FEPWarningType::UNDERSPEED_CRITICAL, WarningPriority::HIGH},
        {FEPWarningType::STALL_APPROACHING, WarningPriority::MEDIUM},
        {FEPWarningType::STALL_CRITICAL, WarningPriority::HIGH},
        {FEPWarningType::BANK_ANGLE_EXCESSIVE, WarningPriority::MEDIUM},
        {FEPWarningType::BANK_ANGLE_CRITICAL, WarningPriority::HIGH},
        {FEPWarningType::PITCH_UP_EXCESSIVE, WarningPriority::MEDIUM},
        {FEPWarningType::PITCH_DOWN_EXCESSIVE, WarningPriority::MEDIUM},
        {FEPWarningType::LOAD_FACTOR_HIGH, WarningPriority::MEDIUM},
        {FEPWarningType::LOAD_FACTOR_CRITICAL, WarningPriority::HIGH},
        {FEPWarningType::ENVELOPE_MULTIPLE_LIMITS, WarningPriority::HIGH},
        {FEPWarningType::STICK_SHAKER_ACTIVE, WarningPriority::HIGH}
    };

    for (const auto& [type, priority] : warnings) {
        WarningConfig config;
        config.id = getWarningId(type);
        config.message = getWarningMessage(type, EnvelopeLimit{});
        config.priority = priority;
        config.type = WarningType::COMBINED;
        config.repeatable = (type != FEPWarningType::STICK_SHAKER_ACTIVE);
        config.auto_reset = (type != FEPWarningType::STICK_SHAKER_ACTIVE);
        config.duration = std::chrono::milliseconds(0);  // Persistent until cleared
        config.display_delay = std::chrono::milliseconds(MAX_VISUAL_DISPLAY_TIME_MS);
        config.aural_delay = std::chrono::milliseconds(MAX_AURAL_ALERT_TIME_MS);
        config.visual_intensity = (priority == WarningPriority::HIGH) ? 1.0 : 0.7;
        config.visual_color = (priority == WarningPriority::HIGH) ? "red" : "amber";
        config.aural_intensity = (priority == WarningPriority::HIGH) ? 1.0 : 0.7;
        config.aural_frequency_hz = (priority == WarningPriority::HIGH) ? 1000 : 600;
        config.source = Subsystem::ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::COORDINATED;
        config.dal_b_required = false;  // FEP is DAL A, not B

        StatusCode status = warning_system_->registerWarning(config);
        if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to register FEP warning: " + config.id);
            return status;
        }
    }

    // Register with external warning interface
    std::vector<std::tuple<std::string, MasterCautionPriority, std::string>> external_warnings = {
        {"FEP_OVERSPEED", MasterCautionPriority::WARNING, "OVERSPEED - FEP ACTIVE"},
        {"FEP_UNDERSPEED", MasterCautionPriority::CAUTION, "MINIMUM SPEED FEP ACTIVE"},
        {"FEP_STALL_WARNING", MasterCautionPriority::WARNING, "STALL WARNING - FEP ACTIVE"},
        {"FEP_BANK_ANGLE", MasterCautionPriority::CAUTION, "BANK ANGLE - FEP ACTIVE"},
        {"FEP_LOAD_FACTOR", MasterCautionPriority::CAUTION, "LOAD FACTOR - FEP ACTIVE"},
        {"FEP_ENVELOPE_PROTECTION_ACTIVE", MasterCautionPriority::CAUTION, "ENVELOPE PROTECTION ACTIVE"},
        {"FEP_MASTER_WARNING", MasterCautionPriority::WARNING, "MASTER WARNING"},
        {"FEP_MASTER_CAUTION", MasterCautionPriority::CAUTION, "MASTER CAUTION"}
    };

    for (const auto& [id, priority, message] : external_warnings) {
        StatusCode status = external_warning_->registerWarning(id, priority, message);
        if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to register external warning: " + id);
            return status;
        }
    }

    return StatusCode::OK;
}

std::string FEPWarningCoordinator::getWarningId(FEPWarningType type) const {
    switch (type) {
        case FEPWarningType::OVERSPEED_APPROACHING:
            return "FEP_OVERSPEED_APPROACHING";
        case FEPWarningType::OVERSPEED_CRITICAL:
            return "FEP_OVERSPEED_CRITICAL";
        case FEPWarningType::UNDERSPEED_APPROACHING:
            return "FEP_UNDERSPEED_APPROACHING";
        case FEPWarningType::UNDERSPEED_CRITICAL:
            return "FEP_UNDERSPEED_CRITICAL";
        case FEPWarningType::STALL_APPROACHING:
            return "FEP_STALL_APPROACHING";
        case FEPWarningType::STALL_CRITICAL:
            return "FEP_STALL_CRITICAL";
        case FEPWarningType::BANK_ANGLE_EXCESSIVE:
            return "FEP_BANK_ANGLE_EXCESSIVE";
        case FEPWarningType::BANK_ANGLE_CRITICAL:
            return "FEP_BANK_ANGLE_CRITICAL";
        case FEPWarningType::PITCH_UP_EXCESSIVE:
            return "FEP_PITCH_UP_EXCESSIVE";
        case FEPWarningType::PITCH_DOWN_EXCESSIVE:
            return "FEP_PITCH_DOWN_EXCESSIVE";
        case FEPWarningType::LOAD_FACTOR_HIGH:
            return "FEP_LOAD_FACTOR_HIGH";
        case FEPWarningType::LOAD_FACTOR_CRITICAL:
            return "FEP_LOAD_FACTOR_CRITICAL";
        case FEPWarningType::ENVELOPE_MULTIPLE_LIMITS:
            return "FEP_ENVELOPE_MULTIPLE_LIMITS";
        case FEPWarningType::STICK_SHAKER_ACTIVE:
            return "FEP_STICK_SHAKER_ACTIVE";
        default:
            return "FEP_UNKNOWN";
    }
}

std::string FEPWarningCoordinator::getWarningMessage(FEPWarningType type,
                                                     const EnvelopeLimit& limit) const {
    switch (type) {
        case FEPWarningType::OVERSPEED_APPROACHING:
            return "APPROACHING MAXIMUM SPEED";
        case FEPWarningType::OVERSPEED_CRITICAL:
            return "OVERSPEED - REDUCE SPEED";
        case FEPWarningType::UNDERSPEED_APPROACHING:
            return "APPROACHING MINIMUM SPEED";
        case FEPWarningType::UNDERSPEED_CRITICAL:
            return "BELOW MINIMUM SPEED";
        case FEPWarningType::STALL_APPROACHING:
            return "APPROACHING STALL - INCREASE SPEED";
        case FEPWarningType::STALL_CRITICAL:
            return "STALL WARNING - RECOVER IMMEDIATELY";
        case FEPWarningType::BANK_ANGLE_EXCESSIVE:
            return "EXCESSIVE BANK ANGLE";
        case FEPWarningType::BANK_ANGLE_CRITICAL:
            return "CRITICAL BANK ANGLE - REDUCE BANK";
        case FEPWarningType::PITCH_UP_EXCESSIVE:
            return "EXCESSIVE PITCH UP";
        case FEPWarningType::PITCH_DOWN_EXCESSIVE:
            return "EXCESSIVE PITCH DOWN";
        case FEPWarningType::LOAD_FACTOR_HIGH:
            return "HIGH LOAD FACTOR";
        case FEPWarningType::LOAD_FACTOR_CRITICAL:
            return "CRITICAL LOAD FACTOR - REDUCE LOAD";
        case FEPWarningType::ENVELOPE_MULTIPLE_LIMITS:
            return "MULTIPLE ENVELOPE LIMITS EXCEEDED";
        case FEPWarningType::STICK_SHAKER_ACTIVE:
            return "STICK SHAKER ACTIVE";
        default:
            return "ENVELOPE PROTECTION WARNING";
    }
}

WarningPriority FEPWarningCoordinator::getWarningPriority(FEPWarningType type) const {
    switch (type) {
        case FEPWarningType::OVERSPEED_CRITICAL:
        case FEPWarningType::UNDERSPEED_CRITICAL:
        case FEPWarningType::STALL_CRITICAL:
        case FEPWarningType::BANK_ANGLE_CRITICAL:
        case FEPWarningType::LOAD_FACTOR_CRITICAL:
        case FEPWarningType::ENVELOPE_MULTIPLE_LIMITS:
        case FEPWarningType::STICK_SHAKER_ACTIVE:
            return WarningPriority::HIGH;

        case FEPWarningType::OVERSPEED_APPROACHING:
        case FEPWarningType::UNDERSPEED_APPROACHING:
        case FEPWarningType::STALL_APPROACHING:
        case FEPWarningType::BANK_ANGLE_EXCESSIVE:
        case FEPWarningType::PITCH_UP_EXCESSIVE:
        case FEPWarningType::PITCH_DOWN_EXCESSIVE:
        case FEPWarningType::LOAD_FACTOR_HIGH:
            return WarningPriority::MEDIUM;

        default:
            return WarningPriority::LOW;
    }
}

} // namespace ap
