#ifndef SIMPLIFIED_ELEVATOR_MODEL_H
#define SIMPLIFIED_ELEVATOR_MODEL_H

namespace ap {

class SimplifiedElevatorModel final {
public:
    // Returns signed angle of attack rate in degrees per second. Positive elevator is nose down.
    static double predictAoARate(
        double elevator_command,
        double airspeed_kts,
        double angle_of_attack_deg) noexcept;

    // Returns the nonnegative angle of attack reduction rate in degrees per second.
    static double predictAoAReductionRate(
        double elevator_command,
        double airspeed_kts,
        double angle_of_attack_deg) noexcept;

    // Returns the normalized nose down command needed for the requested rate.
    static double calculateRequiredElevator(
        double target_reduction_rate_deg_per_sec,
        double airspeed_kts,
        double angle_of_attack_deg) noexcept;
};

} // namespace ap

#endif
