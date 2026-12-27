#ifndef STALL_CONFIGURATION_SCHEDULE_H
#define STALL_CONFIGURATION_SCHEDULE_H

#include "aircraft_configuration.h"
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
        interpolated.stall_aoa_deg = interpolate(
            lower_configuration->stall_aoa_deg, upper_configuration->stall_aoa_deg);
        interpolated.stall_speed_factor = interpolate(
            lower_configuration->stall_speed_factor, upper_configuration->stall_speed_factor);
        interpolated.warning_margin_deg = interpolate(
            lower_configuration->warning_margin_deg, upper_configuration->warning_margin_deg);
        interpolated.protection_margin_deg = interpolate(
            lower_configuration->protection_margin_deg, upper_configuration->protection_margin_deg);
        interpolated.force_gradient_mult = interpolate(
            lower_configuration->force_gradient_mult, upper_configuration->force_gradient_mult);
        return interpolated;
    }

    return *best_match;
}

}

#endif
