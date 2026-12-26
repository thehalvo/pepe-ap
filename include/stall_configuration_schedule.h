#ifndef STALL_CONFIGURATION_SCHEDULE_H
#define STALL_CONFIGURATION_SCHEDULE_H

#include "aircraft_configuration.h"
#include <array>
#include <cmath>
#include <limits>

namespace ap {

struct StallConfigurationData {
    double flap_position = 0.0;
    bool gear_extended = false;
    double stall_aoa_deg = 0.0;
    double stall_speed_factor = 1.0;
    double warning_margin_deg = 0.0;
    double protection_margin_deg = 0.0;
    double force_gradient_mult = 1.0;
};

inline StallConfigurationData getStallConfigurationData(
    double flap_position,
    bool gear_extended,
    const StallProtectionParameters& stall_parameters) {
    const std::array<StallConfigurationData, 9> schedule{{
        {0.0, false, stall_parameters.base_stall_aoa_deg, 1.0,
         stall_parameters.warning_margin_deg, stall_parameters.protection_margin_deg, 1.0},
        {1.0, false, 13.5, 0.95, 3.0, 2.0, 1.05},
        {5.0, false, 13.0, 0.90, 3.0, 2.0, 1.1},
        {15.0, false, 12.5, 0.85, 3.0, 2.5, 1.2},
        {15.0, true, 12.2, 0.87, 3.0, 2.5, 1.25},
        {20.0, true, 11.5, 0.82, 3.5, 2.5, 1.3},
        {25.0, true, 11.0, 0.80, 4.0, 3.0, 1.4},
        {30.0, true, 10.6, 0.78, 3.5, 3.0, 1.5},
        {40.0, true, 9.55, 0.75, 3.5, 3.0, 1.6}
    }};

    if (!std::isfinite(flap_position)) {
        return schedule.front();
    }

    StallConfigurationData best_match = schedule.front();
    double min_difference = std::numeric_limits<double>::max();
    const StallConfigurationData* lower_configuration = nullptr;
    const StallConfigurationData* upper_configuration = nullptr;

    for (const StallConfigurationData& configuration : schedule) {
        const double flap_difference = std::abs(configuration.flap_position - flap_position);
        const double gear_difference = configuration.gear_extended == gear_extended ? 0.0 : 10.0;
        const double total_difference = flap_difference + gear_difference;

        if (total_difference < min_difference) {
            min_difference = total_difference;
            best_match = configuration;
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

    return best_match;
}

}

#endif
