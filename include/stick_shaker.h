#ifndef STICK_SHAKER_H
#define STICK_SHAKER_H

#include "ap_types.h"
#include "actuator_interface.h"
#include <chrono>
#include <memory>
#include <array>
#include <mutex>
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
    enum class RequestSource : std::size_t {
        STANDALONE = 0,
        FEP = 1,
        SPS = 2,
        COUNT = 3
    };

    struct DeviceState {
        bool active = false;
        double intensity = 0.0;
        bool hardware_present = false;
        bool hardware_faulted = false;
        ActuatorHealth hardware_health = ActuatorHealth::UNKNOWN;
        uint32_t fault_code = 0;
        std::array<bool, static_cast<std::size_t>(RequestSource::COUNT)> requested{};
        std::array<double, static_cast<std::size_t>(RequestSource::COUNT)> requested_intensity{};
    };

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
    virtual ~StickShaker();

    StatusCode activate(double intensity, double airspeed = 0.0, double stall_speed = 0.0);
    StatusCode deactivate();
    StatusCode setRequest(RequestSource source, bool active, double intensity = 0.0,
                          double airspeed = 0.0, double stall_speed = 0.0);
    DeviceState getDeviceState() const;
    bool hasRequest(RequestSource source) const;
    double getRequestedIntensity(RequestSource source) const;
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
    StatusCode installHardware(std::unique_ptr<StickShakerInterface> hardware);
    bool hasHardware() const;
    void setHardwareRequired(bool required);
    void setHardwareHealth(ActuatorHealth health, uint32_t fault_code);
    ActuatorHealth getHardwareHealth() const;
    uint32_t getHardwareFaultCode() const;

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

private:
    struct Request {
        bool active = false;
        double intensity = 0.0;
    };

    StatusCode applyRequestsUnlocked();
    void refreshHardwareHealthUnlocked();
    void updateHardwareHealthFromPoll(const ActuatorStatus& status);
    void setActualStateUnlocked(bool active, double intensity);
    double updateSoftwareUnlocked(double delta_time_seconds);
    static bool isValidRequestSource(RequestSource source);

    mutable std::mutex mutex_;
    mutable std::mutex hardware_health_mutex_;
    std::array<Request, static_cast<std::size_t>(RequestSource::COUNT)> requests_{};
    ActuatorHealth hardware_health_ = ActuatorHealth::UNKNOWN;
    uint32_t hardware_fault_code_ = 0;
    bool hardware_fault_latched_ = false;
    bool hardware_required_ = false;
    bool hardware_command_active_ = false;
    bool hardware_command_pending_ = true;
    bool hardware_command_fault_latched_ = false;
    double hardware_command_intensity_ = 0.0;
    uint32_t hardware_command_fault_code_ = 0;
    std::unique_ptr<StickShakerInterface> hardware_;
};

std::unique_ptr<StickShaker> createStickShaker();

} // namespace ap

#endif // STICK_SHAKER_H
