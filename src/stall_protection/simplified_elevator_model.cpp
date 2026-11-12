#include "stall_protection/simplified_elevator_model.h"

#include <algorithm>
#include <cmath>

namespace ap {
namespace {

constexpr double kReferenceAirspeedKts = 150.0;
constexpr double kMaximumAirspeedFactor = 2.0;
constexpr double kReferenceElevatorTravelDeg = 25.0;
constexpr double kBaseAoAEffectiveness = 0.8;
constexpr double kAoAEffectivenessReferenceDeg = 30.0;
constexpr double kMinimumAoAEffectiveness = 0.3;
constexpr double kCommandReserveFactor = 1.2;

bool hasFiniteModelInputs(double airspeed_kts, double angle_of_attack_deg) noexcept {
    return std::isfinite(airspeed_kts) && std::isfinite(angle_of_attack_deg);
}

double airspeedEffectiveness(double airspeed_kts) noexcept {
    return std::clamp(airspeed_kts / kReferenceAirspeedKts,
                      0.0,
                      kMaximumAirspeedFactor);
}

double angleOfAttackEffectiveness(double angle_of_attack_deg) noexcept {
    return std::clamp(
        1.0 - angle_of_attack_deg / kAoAEffectivenessReferenceDeg,
        kMinimumAoAEffectiveness,
        1.0);
}

} // namespace

double SimplifiedElevatorModel::predictAoAReductionRate(
    double elevator_command,
    double airspeed_kts,
    double angle_of_attack_deg) noexcept {
    return std::max(0.0, -predictAoARate(
        elevator_command,
        airspeed_kts,
        angle_of_attack_deg));
}

double SimplifiedElevatorModel::predictAoARate(
    double elevator_command,
    double airspeed_kts,
    double angle_of_attack_deg) noexcept {
    if (!std::isfinite(elevator_command) ||
        !hasFiniteModelInputs(airspeed_kts, angle_of_attack_deg) ||
        airspeed_kts <= 0.0) {
        return 0.0;
    }

    const double normalized_command = std::clamp(elevator_command, -1.0, 1.0);
    const double response_per_command =
        kReferenceElevatorTravelDeg * kBaseAoAEffectiveness *
        airspeedEffectiveness(airspeed_kts) *
        angleOfAttackEffectiveness(angle_of_attack_deg);
    return -normalized_command * response_per_command;
}

double SimplifiedElevatorModel::calculateRequiredElevator(
    double target_reduction_rate_deg_per_sec,
    double airspeed_kts,
    double angle_of_attack_deg) noexcept {
    if (!std::isfinite(target_reduction_rate_deg_per_sec) ||
        !hasFiniteModelInputs(airspeed_kts, angle_of_attack_deg) ||
        target_reduction_rate_deg_per_sec <= 0.0) {
        return 0.0;
    }

    const double maximum_reduction_rate =
        predictAoAReductionRate(1.0, airspeed_kts, angle_of_attack_deg);
    if (maximum_reduction_rate <= 1.0e-9) {
        return 1.0;
    }

    return std::clamp(
        target_reduction_rate_deg_per_sec / maximum_reduction_rate *
            kCommandReserveFactor,
        0.0,
        1.0);
}

} // namespace ap
