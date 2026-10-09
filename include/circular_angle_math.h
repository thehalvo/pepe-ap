#pragma once

#include <cmath>

namespace ap {

inline constexpr double CIRCULAR_ANGLE_PI = 3.141592653589793238462643383279502884;
inline constexpr double CIRCULAR_ANGLE_FULL_TURN_DEGREES = 360.0;
inline constexpr double CIRCULAR_ANGLE_HALF_TURN_DEGREES = 180.0;

inline double normalizeCircularDegrees(double angle_degrees) noexcept {
    if (!std::isfinite(angle_degrees)) {
        return 0.0;
    }

    double normalized = std::fmod(angle_degrees, CIRCULAR_ANGLE_FULL_TURN_DEGREES);
    if (normalized < 0.0) {
        normalized += CIRCULAR_ANGLE_FULL_TURN_DEGREES;
    }
    return normalized == 0.0 ? 0.0 : normalized;
}

inline double circularDifferenceDegrees(double first_degrees,
                                        double second_degrees) noexcept {
    if (!std::isfinite(first_degrees) || !std::isfinite(second_degrees)) {
        return 0.0;
    }

    double difference = normalizeCircularDegrees(first_degrees) -
                        normalizeCircularDegrees(second_degrees);
    if (difference > CIRCULAR_ANGLE_HALF_TURN_DEGREES) {
        difference -= CIRCULAR_ANGLE_FULL_TURN_DEGREES;
    } else if (difference < -CIRCULAR_ANGLE_HALF_TURN_DEGREES) {
        difference += CIRCULAR_ANGLE_FULL_TURN_DEGREES;
    }
    return difference;
}

class CircularAngleMean {
public:
    void add(double angle_degrees, double weight = 1.0) noexcept {
        if (!std::isfinite(angle_degrees) || !std::isfinite(weight) || weight <= 0.0) {
            return;
        }

        const double normalized = normalizeCircularDegrees(angle_degrees);
        const double radians = normalized * CIRCULAR_ANGLE_PI / CIRCULAR_ANGLE_HALF_TURN_DEGREES;

        sine_sum_ += weight * std::sin(radians);
        cosine_sum_ += weight * std::cos(radians);
        weight_sum_ += weight;

        if (!has_samples_) {
            first_angle_degrees_ = normalized;
            has_samples_ = true;
        }
    }

    bool hasSamples() const noexcept {
        return has_samples_;
    }

    double value(double fallback_degrees = 0.0) const noexcept {
        if (!has_samples_ || !std::isfinite(weight_sum_) || weight_sum_ <= 0.0) {
            return normalizeCircularDegrees(fallback_degrees);
        }

        const double resultant_length = std::hypot(sine_sum_, cosine_sum_);
        if (!std::isfinite(resultant_length) ||
            resultant_length <= 1.0e-12 * weight_sum_) {
            return first_angle_degrees_;
        }

        const double angle_degrees = std::atan2(sine_sum_, cosine_sum_) *
                                     CIRCULAR_ANGLE_HALF_TURN_DEGREES /
                                     CIRCULAR_ANGLE_PI;
        return normalizeCircularDegrees(angle_degrees);
    }

private:
    double sine_sum_{0.0};
    double cosine_sum_{0.0};
    double weight_sum_{0.0};
    double first_angle_degrees_{0.0};
    bool has_samples_{false};
};

}
