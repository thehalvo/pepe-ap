#include "fep_aoa_response_model.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ap {
namespace {

constexpr double KNOTS_TO_METERS_PER_SECOND = 0.5144444444444445;
constexpr double FEET_TO_METERS = 0.3048;
constexpr double SEA_LEVEL_DENSITY = 1.225;
constexpr double DEGREES_TO_RADIANS = 0.017453292519943295;
constexpr double RADIANS_TO_DEGREES = 57.29577951308232;
constexpr double MAX_STEP_SECONDS = 0.02;

struct LongitudinalState {
    double aoa_deg;
    double pitch_rate_deg_sec;
};

double standardDensityRatio(double altitude_m) {
    const double troposphere_altitude = std::min(altitude_m, 11000.0);
    const double temperature_ratio = 1.0 - 0.0065 * troposphere_altitude / 288.15;
    const double density_ratio = std::pow(temperature_ratio, 4.2558798127);
    if (altitude_m <= 11000.0) {
        return density_ratio;
    }
    return density_ratio * std::exp(-(altitude_m - 11000.0) / 6341.62);
}

} // namespace

FEPAoAResponseModel::FEPAoAResponseModel(const AircraftConfiguration& config)
    : config_(config) {}

bool FEPAoAResponseModel::isConfigurationValid() const {
    const auto& parameters = config_.aoa_response;
    const double accuracy = config_.envelope_limits.aoa_control_accuracy_deg;
    return std::isfinite(config_.mass_kg) && config_.mass_kg > 0.0 &&
        std::isfinite(config_.wing_area_m2) && config_.wing_area_m2 > 0.0 &&
        std::isfinite(config_.mean_aerodynamic_chord_m) &&
        config_.mean_aerodynamic_chord_m > 0.0 &&
        std::isfinite(parameters.pitch_inertia_kg_m2) &&
        parameters.pitch_inertia_kg_m2 >= 0.0 &&
        std::isfinite(parameters.trim_aoa_deg) &&
        std::isfinite(parameters.pitch_moment_aoa_per_rad) &&
        parameters.pitch_moment_aoa_per_rad <= 0.0 &&
        std::isfinite(parameters.pitch_moment_elevator) &&
        parameters.pitch_moment_elevator < 0.0 &&
        std::isfinite(parameters.pitch_damping_per_sec) &&
        parameters.pitch_damping_per_sec >= 0.0 &&
        std::isfinite(parameters.lift_curve_slope_per_rad) &&
        parameters.lift_curve_slope_per_rad >= 0.0 &&
        std::isfinite(parameters.prediction_horizon_sec) &&
        parameters.prediction_horizon_sec >= 0.1 &&
        parameters.prediction_horizon_sec <= 2.0 &&
        std::isfinite(parameters.response_delay_sec) &&
        parameters.response_delay_sec >= 0.0 &&
        parameters.response_delay_sec < parameters.prediction_horizon_sec &&
        std::isfinite(accuracy) && accuracy > 0.0 && accuracy <= 0.5;
}

AoAResponsePrediction FEPAoAResponseModel::predict(
    const AircraftState& state, double target_aoa_deg, double elevator) const {
    AoAResponsePrediction result;
    if (!isConfigurationValid() || !state.sensor_status.any_aoa_valid ||
        state.sensor_status.all_aoa_invalid || !state.sensor_status.any_airspeed_valid ||
        !std::isfinite(state.angle_of_attack) ||
        !std::isfinite(state.aoa_rate_deg_per_sec) ||
        !std::isfinite(state.pitch_rate) || !std::isfinite(state.airspeed) ||
        !std::isfinite(state.altitude) || state.altitude < -3280.0 ||
        state.altitude > 65616.0 || !std::isfinite(state.weight_kg) ||
        state.weight_kg < 0.0 || !std::isfinite(state.weight) || state.weight < 0.0 ||
        state.airspeed < 30.0 || !std::isfinite(target_aoa_deg) ||
        !std::isfinite(elevator)) {
        return result;
    }

    const auto& parameters = config_.aoa_response;
    const double equivalent_speed = state.airspeed * KNOTS_TO_METERS_PER_SECOND;
    const double density_ratio = standardDensityRatio(state.altitude * FEET_TO_METERS);
    const double true_speed = equivalent_speed / std::sqrt(density_ratio);
    const double mass = state.weight_kg > 0.0 ? state.weight_kg :
        (state.weight > 0.0 ? state.weight : config_.mass_kg);
    // Indicated airspeed is treated as equivalent airspeed for dynamic pressure.
    const double pressure = 0.5 * SEA_LEVEL_DENSITY * equivalent_speed * equivalent_speed;
    const double inertia = parameters.pitch_inertia_kg_m2 > 0.0
        ? parameters.pitch_inertia_kg_m2
        : mass * std::pow(config_.mean_aerodynamic_chord_m * 5.0, 2.0) / 3.0;
    const double moment_factor = pressure * config_.wing_area_m2 *
        config_.mean_aerodynamic_chord_m / inertia * RADIANS_TO_DEGREES;
    const double aoa_damping = pressure * config_.wing_area_m2 *
        parameters.lift_curve_slope_per_rad / (mass * true_speed);
    if (!std::isfinite(moment_factor) || !std::isfinite(aoa_damping)) {
        return result;
    }

    const int steps = static_cast<int>(std::ceil(parameters.prediction_horizon_sec / MAX_STEP_SECONDS));
    const double dt = parameters.prediction_horizon_sec / steps;
    const double threshold = std::max(target_aoa_deg, state.angle_of_attack);
    LongitudinalState nose_up{state.angle_of_attack, state.pitch_rate};
    LongitudinalState nose_down = nose_up;
    LongitudinalState requested = nose_up;
    double floor = -1.0;
    double peak = state.angle_of_attack;

    const auto advance = [&](LongitudinalState& prediction, double command) {
        const double alpha_rate = state.aoa_rate_deg_per_sec +
            prediction.pitch_rate_deg_sec - state.pitch_rate -
            aoa_damping * (prediction.aoa_deg - state.angle_of_attack);
        const double moment = parameters.pitch_moment_aoa_per_rad *
            (prediction.aoa_deg - parameters.trim_aoa_deg) * DEGREES_TO_RADIANS +
            parameters.pitch_moment_elevator * command;
        const double pitch_acceleration = moment_factor * moment -
            parameters.pitch_damping_per_sec * prediction.pitch_rate_deg_sec;
        prediction.aoa_deg += alpha_rate * dt;
        prediction.pitch_rate_deg_sec += pitch_acceleration * dt;
    };

    for (int step = 0; step < steps; ++step) {
        const bool responding = step * dt >= parameters.response_delay_sec;
        // Until the actuator can respond, retain the most adverse nose up input.
        advance(nose_up, -1.0);
        advance(nose_down, responding ? 1.0 : -1.0);
        advance(requested, responding ? std::clamp(elevator, -1.0, 1.0) : -1.0);
        if (!std::isfinite(nose_up.aoa_deg) || !std::isfinite(nose_down.aoa_deg) ||
            !std::isfinite(requested.aoa_deg) ||
            !std::isfinite(nose_up.pitch_rate_deg_sec) ||
            !std::isfinite(nose_down.pitch_rate_deg_sec) ||
            !std::isfinite(requested.pitch_rate_deg_sec)) {
            return result;
        }

        peak = std::max(peak, requested.aoa_deg);
        if (nose_up.aoa_deg > threshold) {
            const double response = nose_up.aoa_deg - nose_down.aoa_deg;
            if (response > 1.0e-9) {
                floor = std::max(floor, -1.0 + 2.0 *
                    (nose_up.aoa_deg - threshold) / response);
            } else if (responding) {
                floor = 1.0;
            }
        }
    }

    result.valid = true;
    result.minimum_elevator = std::clamp(floor, -1.0, 1.0);
    result.predicted_aoa_deg = peak;
    return result;
}

} // namespace ap
