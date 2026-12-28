#ifndef STALL_CONFIGURATION_SCHEDULE_H
#define STALL_CONFIGURATION_SCHEDULE_H

#include "aircraft_configuration.h"
#include "aircraft_state_publisher.h"
#include <algorithm>
#include <cmath>

namespace ap {

inline StallConfigurationData getStallConfigurationData(
    double flap_position,
    bool gear_extended,
    const StallProtectionParameters& stall_parameters) {
    const StallConfigurationData clean_configuration{
        0.0,
        false,
        stall_parameters.base_stall_aoa_deg,
        1.0,
        stall_parameters.warning_margin_deg,
        stall_parameters.protection_margin_deg,
        1.0};
    if (!std::isfinite(flap_position)) {
        return clean_configuration;
    }

    const StallConfigurationData* best_match = &clean_configuration;
    double min_difference = std::abs(clean_configuration.flap_position - flap_position) +
        (clean_configuration.gear_extended == gear_extended ? 0.0 : 10.0);
    const StallConfigurationData* lower_configuration =
        gear_extended ? nullptr : &clean_configuration;
    const StallConfigurationData* upper_configuration = nullptr;

    for (const StallConfigurationData& configuration :
         stall_parameters.configuration_schedule) {
        const double flap_difference = std::abs(configuration.flap_position - flap_position);
        const double gear_difference = configuration.gear_extended == gear_extended ? 0.0 : 10.0;
        const double total_difference = flap_difference + gear_difference;

        if (total_difference < min_difference) {
            min_difference = total_difference;
            best_match = &configuration;
        }

        if (configuration.gear_extended == gear_extended) {
            if (configuration.flap_position <= flap_position &&
                (lower_configuration == nullptr ||
                 configuration.flap_position > lower_configuration->flap_position)) {
                lower_configuration = &configuration;
            }
            if (configuration.flap_position >= flap_position &&
                (upper_configuration == nullptr ||
                 configuration.flap_position < upper_configuration->flap_position)) {
                upper_configuration = &configuration;
            }
        }
    }

    if (min_difference > 0.5 && flap_position > 0.0 &&
        lower_configuration != nullptr && upper_configuration != nullptr &&
        lower_configuration->flap_position != upper_configuration->flap_position) {
        const double ratio = (flap_position - lower_configuration->flap_position) /
            (upper_configuration->flap_position - lower_configuration->flap_position);
        const auto interpolate = [ratio](double lower, double upper) {
            return lower + ratio * (upper - lower);
        };
        StallConfigurationData interpolated;
        interpolated.flap_position = flap_position;
        interpolated.gear_extended = gear_extended;
        const auto resolved_lower = stall_parameters.resolveConfiguration(*lower_configuration);
        const auto resolved_upper = stall_parameters.resolveConfiguration(*upper_configuration);
        interpolated.stall_aoa_deg = interpolate(
            resolved_lower.stall_aoa_deg, resolved_upper.stall_aoa_deg);
        interpolated.stall_speed_factor = interpolate(
            resolved_lower.stall_speed_factor, resolved_upper.stall_speed_factor);
        interpolated.warning_margin_deg = interpolate(
            resolved_lower.warning_margin_deg, resolved_upper.warning_margin_deg);
        interpolated.protection_margin_deg = interpolate(
            resolved_lower.protection_margin_deg, resolved_upper.protection_margin_deg);
        interpolated.force_gradient_mult = interpolate(
            resolved_lower.force_gradient_mult, resolved_upper.force_gradient_mult);
        return interpolated;
    }

    return stall_parameters.resolveConfiguration(*best_match);
}

inline StallConfigurationData getConservativeStallWarningData(
    const StallProtectionParameters& stall_parameters) {
    StallConfigurationData conservative{
        0.0,
        false,
        stall_parameters.base_stall_aoa_deg,
        1.0,
        stall_parameters.warning_margin_deg,
        stall_parameters.protection_margin_deg,
        1.0};

    double conservative_warning_aoa =
        conservative.stall_aoa_deg - conservative.warning_margin_deg;
    for (const StallConfigurationData& configuration :
         stall_parameters.configuration_schedule) {
        const auto resolved = stall_parameters.resolveConfiguration(configuration);
        if (!std::isfinite(resolved.stall_aoa_deg) ||
            !std::isfinite(resolved.warning_margin_deg)) {
            continue;
        }

        const double configuration_warning_aoa =
            resolved.stall_aoa_deg - resolved.warning_margin_deg;
        if (configuration_warning_aoa < conservative_warning_aoa) {
            conservative_warning_aoa = configuration_warning_aoa;
            conservative.stall_aoa_deg = resolved.stall_aoa_deg;
            conservative.warning_margin_deg = resolved.warning_margin_deg;
        }
    }
    return conservative;
}

inline bool hasValidMeasuredAircraftConfiguration(
    const AircraftState& state,
    const StallProtectionParameters& stall_parameters) {
    if (!std::isfinite(state.flap_position_deg) || state.flap_position_deg < 0.0) {
        return false;
    }

    if (state.aircraft_configuration_required) {
        const auto timestamp_difference =
            state.timestamp - state.aircraft_configuration_timestamp;
        const auto configuration_age = timestamp_difference < TimePoint::duration::zero()
            ? -timestamp_difference
            : timestamp_difference;
        if (!state.aircraft_configuration_valid ||
            state.aircraft_configuration_timestamp == TimePoint{} ||
            state.timestamp == TimePoint{} ||
            configuration_age >= AircraftStatePublisher::maximum_control_state_age) {
            return false;
        }
    }

    double max_scheduled_flap_position = 0.0;
    for (const StallConfigurationData& configuration :
         stall_parameters.configuration_schedule) {
        if (std::isfinite(configuration.flap_position)) {
            max_scheduled_flap_position = std::max(
                max_scheduled_flap_position, configuration.flap_position);
        }
    }
    return state.flap_position_deg <= max_scheduled_flap_position;
}

inline StallConfigurationData getStallConfigurationDataForState(
    const AircraftState& state,
    const StallProtectionParameters& stall_parameters) {
    if (!hasValidMeasuredAircraftConfiguration(state, stall_parameters)) {
        StallConfigurationData fallback =
            getConservativeStallWarningData(stall_parameters);
        fallback.flap_position = state.flap_position_deg;
        fallback.gear_extended = state.gear_extended || state.gear_down;
        return fallback;
    }

    return getStallConfigurationData(
        state.flap_position_deg,
        state.gear_extended || state.gear_down,
        stall_parameters);
}

}

#endif
