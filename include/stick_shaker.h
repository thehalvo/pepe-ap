#ifndef STICK_SHAKER_H
#define STICK_SHAKER_H

#include "ap_types.h"
#include <chrono>
#include <memory>
#include <array>
#include <random>
#include <string>

namespace ap {

/**
 * @brief Stick Shaker control class
 *
 * Controls the stick shaker hardware with safety monitoring
 * and certification compliance for DO-178C DAL A
 *
 * DAL: A (catastrophic failure condition)
 */
class StickShaker {
public:
    enum class SelfTestStatus {
        NOT_TESTED,
        RUNNING,
        PASSED,
        FAILED_ACTUATOR,
        FAILED_SENSOR,
        FAILED_CONTROLLER,
        FAILED_POWER
    };

    enum class HealthStatus {
        HEALTHY,
        DEGRADED,
        FAILED
    };

    StickShaker();
    virtual ~StickShaker() = default;

    StatusCode activate(double intensity, double airspeed = 0.0, double stall_speed = 0.0);
    StatusCode deactivate();
    bool isActive() const;
    double getIntensity() const;
    int getActivationCount() const;
    std::chrono::steady_clock::time_point getLastActivationTime() const;
    double getCumulativeActivationTime() const;

    StatusCode runSelfTest();
    SelfTestStatus getSelfTestStatus() const;
    HealthStatus getHealthStatus() const;
    void update();
    double update(double delta_time_seconds);
    std::string getActivationStatistics() const;

    void setThresholdMargin(double margin_knots);
    double getThresholdMargin() const;
    void setVibrationFrequency(double freq_hz);
    double getVibrationFrequency() const;
    double getHardwareFeedback() const;

protected:
    bool active_;
    double intensity_;
    int activation_count_;
    std::chrono::steady_clock::time_point last_activation_time_;
    SelfTestStatus self_test_status_;
    HealthStatus health_status_;
    double cumulative_activation_time_;
    double threshold_margin_knots_;
    std::mt19937 random_engine_;
    std::uniform_real_distribution<double> vibration_dist_;
    double vibration_freq_hz_;
    double vibration_phase_;
    bool monitoring_enabled_;
    std::chrono::steady_clock::time_point last_update_time_;
    double hardware_feedback_;
    std::array<int, 4> fault_counts_;
    int threshold_margin_violations_;
};

std::unique_ptr<StickShaker> createStickShaker();

} // namespace ap

#endif // STICK_SHAKER_H
