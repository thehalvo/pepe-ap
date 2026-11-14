#ifndef STALL_PROTECTION_CONTROL_DEMAND_UNITS_H
#define STALL_PROTECTION_CONTROL_DEMAND_UNITS_H

#include <algorithm>
#include <cmath>

namespace ap {

struct NormalizedElevatorCommand final {
    double value = 0.0;

    static NormalizedElevatorCommand fromRaw(double value) noexcept {
        return {std::isfinite(value) ? std::clamp(value, -1.0, 1.0) : 0.0};
    }
};

struct NormalizedPusherForceCommand final {
    double value = 0.0;

    static NormalizedPusherForceCommand fromRaw(
        double value,
        double maximum = 1.0) noexcept {
        if (!std::isfinite(value) || !std::isfinite(maximum)) {
            return {};
        }

        const double normalized_maximum = std::clamp(maximum, 0.0, 1.0);
        return {std::clamp(value, 0.0, normalized_maximum)};
    }
};

struct PusherForceNewtons final {
    double value = 0.0;

    static PusherForceNewtons fromRaw(double value, double maximum) noexcept {
        if (!std::isfinite(value) || !std::isfinite(maximum) || maximum <= 0.0) {
            return {};
        }

        return {std::clamp(value, 0.0, maximum)};
    }
};

} // namespace ap

#endif
