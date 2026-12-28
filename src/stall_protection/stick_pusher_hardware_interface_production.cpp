#include "../../include/actuator_interface.h"
#include "../../include/hal/stick_pusher_motor_hal.h"
#include "../../include/logger.h"
#include "../../include/subsystem_errors.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace ap {
namespace {

StatusCode mapHALResult(autopilot::hal::HALResult result) {
    switch (result) {
        case autopilot::hal::HALResult::SUCCESS:
            return StatusCode::SUCCESS;
        case autopilot::hal::HALResult::ERROR_NOT_INITIALIZED:
            return StatusCode::NOT_INITIALIZED;
        case autopilot::hal::HALResult::ERROR_INVALID_PARAMETER:
            return StatusCode::INVALID_ARGUMENT;
        case autopilot::hal::HALResult::ERROR_TIMEOUT:
            return StatusCode::ERROR_TIMEOUT;
        case autopilot::hal::HALResult::ERROR_NOT_SUPPORTED:
            return StatusCode::ERROR_NOT_SUPPORTED;
        case autopilot::hal::HALResult::ERROR_INVALID_MODE:
            return StatusCode::NOT_ACTIVE;
        case autopilot::hal::HALResult::ERROR_SELF_TEST_FAILED:
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        default:
            return StatusCode::ERROR_HARDWARE_FAILURE;
    }
}

double clampForce(double force, double maximum) {
    if (!std::isfinite(force)) {
        return 0.0;
    }
    return std::max(0.0, std::min(maximum, force));
}

} // namespace

class StickPusherHardwareInterfaceProduction : public StickPusherInterface {
public:
    StickPusherHardwareInterfaceProduction()
        : StickPusherHardwareInterfaceProduction(
              autopilot::hal::StickPusherMotorHALFactory::createMotorHAL(
                  autopilot::hal::HardwarePlatform::CORTEX_M7, false)) {}

    explicit StickPusherHardwareInterfaceProduction(
        std::unique_ptr<autopilot::hal::StickPusherMotorHAL> motor_hal)
        : motor_hal_(std::move(motor_hal)),
          enabled_(false),
          pusher_active_(false),
          release_in_progress_(false),
          pilot_override_active_(false),
          self_test_passed_(false),
          current_force_(0.0),
          commanded_force_(0.0),
          target_force_(0.0),
          pilot_force_(0.0),
          current_position_(0.0),
          target_position_(0.0),
          position_rate_(0.0),
          position_valid_(false),
          force_valid_(false),
          force_rate_limit_(0.5),
          max_force_limit_(0.8),
          max_position_limit_(35.0),
          max_temperature_limit_(90.0),
          max_current_limit_(12.0),
          temperature_celsius_(25.0),
          current_draw_amps_(0.0),
          fault_code_(0),
          health_status_(ActuatorHealth::UNKNOWN),
          modulation_active_(false),
          modulation_amplitude_(0.0),
          modulation_frequency_(0.0),
          modulation_phase_(0.0),
          last_update_time_(std::chrono::steady_clock::now()),
          last_cbit_time_(std::chrono::steady_clock::now()) {
        force_gradient_.damping_coefficient = 0.15;
        force_gradient_.centering_force = 0.2;
        force_gradient_.breakout_force = 0.1;
        force_gradient_.stall_warning_force_increase = 1.5;
        force_gradient_.stall_buffet_amplitude = 0.15;
        force_gradient_.stall_buffet_frequency_hz = 8.0;

        metrics_.command_latency_ms = 0.0;
        metrics_.force_response_time_ms = 0.0;
        metrics_.position_tracking_error = 0.0;
        metrics_.force_tracking_error = 0.0;
        metrics_.update_rate_hz = 0.0;
    }

    ~StickPusherHardwareInterfaceProduction() override {
        stopHardwareMonitoring();

        if (motor_hal_) {
            if (motor_hal_->isActuatorEnabled()) {
                motor_hal_->disableActuator();
            }
            if (motor_hal_->isInitialized()) {
                motor_hal_->shutdown();
            }
        }
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        if (!motor_hal_) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "Stick pusher motor HAL is unavailable");
            return reportHardwareUnavailable();
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);

            if (config.type != ActuatorType::STICK_PUSHER) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                             "Invalid actuator type for production stick pusher");
                return StatusCode::INVALID_ARGUMENT;
            }

            config_ = config;
            force_rate_limit_ = std::max(0.1, std::min(2.0, config.max_rate));
            max_force_limit_ = clampForce(config.max_force, 1.0);
            max_temperature_limit_ = config.max_temperature_celsius > 0.0 ?
                config.max_temperature_celsius : 90.0;
            max_current_limit_ = config.max_current_amps > 0.0 ?
                config.max_current_amps : 12.0;
            max_position_limit_ = std::max(35.0,
                std::max(std::abs(config.min_position), std::abs(config.max_position)));
            health_status_ = ActuatorHealth::UNKNOWN;
            fault_code_ = 0U;
            last_update_time_ = std::chrono::steady_clock::now();
            last_cbit_time_ = last_update_time_;
        }

        autopilot::hal::StickPusherMotorConfig motor_config =
            autopilot::hal::StickPusherMotorHALFactory::getDefaultConfig(
                autopilot::hal::StickPusherActuatorType::ELECTROMECHANICAL_LINEAR);
        motor_config.maximum_force = static_cast<float>(max_force_limit_);
        motor_config.maximum_current_amps = static_cast<float>(max_current_limit_);
        motor_config.maximum_temperature_celsius =
            static_cast<float>(max_temperature_limit_);
        motor_config.minimum_position_deg = static_cast<float>(-max_position_limit_);
        motor_config.maximum_position_deg = static_cast<float>(max_position_limit_);

        const autopilot::hal::HALResult hal_status = motor_hal_->initialize(motor_config);
        if (hal_status != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "Failed to initialize stick pusher HAL");
            std::lock_guard<std::mutex> lock(mutex_);
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ = 0x1000U;
            return mapHALResult(hal_status);
        }

        motor_hal_->setFaultCallback(
            [this](uint32_t fault_code, const std::string& description) {
                handleHardwareFault(fault_code, description);
            });
        motor_hal_->setOverrideCallback(
            [this](bool override_active) {
                handleOverrideChange(override_active);
            });

        const StatusCode self_test_status = performSelfTest();
        if (self_test_status != StatusCode::SUCCESS) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "Stick pusher production self test failed");
            return self_test_status;
        }

        const StatusCode gradient_status = setForceGradient(force_gradient_);
        if (gradient_status != StatusCode::SUCCESS) {
            return gradient_status;
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            health_status_ = ActuatorHealth::HEALTHY;
        }
        startHardwareMonitoring();

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                    "Stick pusher production hardware initialized successfully");
        return StatusCode::SUCCESS;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        const auto command_start = std::chrono::steady_clock::now();
        bool engage = command.engage;
        double force = engage ? clampForce(command.force, max_force_limit_) : 0.0;
        double output_force = force;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!enabled_) {
                return StatusCode::NOT_ACTIVE;
            }

            last_command_ = command;
            last_command_time_ = command_start;
            if (engage) {
                pusher_active_ = true;
                release_in_progress_ = false;
                target_force_ = force;
                commanded_force_ = std::min(commanded_force_, target_force_);
                output_force = pilot_override_active_ ? 0.0 : force;
            } else {
                target_force_ = 0.0;
                release_in_progress_ = true;
            }
        }

        if (engage && !motor_hal_->isActuatorEnabled()) {
            const autopilot::hal::HALResult enable_status =
                motor_hal_->enableActuator();
            if (enable_status != autopilot::hal::HALResult::SUCCESS) {
                handleHardwareFault(0x1001U, "Actuator enable failed.");
                return mapHALResult(enable_status);
            }
        }

        autopilot::hal::HALResult command_status =
            autopilot::hal::HALResult::SUCCESS;
        if (engage || motor_hal_->isActuatorEnabled()) {
            command_status = motor_hal_->setForceCommand(
                static_cast<float>(output_force));
        }
        const auto command_end = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            metrics_.command_latency_ms = std::chrono::duration<double, std::milli>(
                command_end - command_start).count();
        }

        if (command_status != autopilot::hal::HALResult::SUCCESS) {
            return mapHALResult(command_status);
        }

        if (!engage) {
            const autopilot::hal::HALResult disable_status =
                motor_hal_->disableActuator();
            if (disable_status != autopilot::hal::HALResult::SUCCESS) {
                return mapHALResult(disable_status);
            }
            std::lock_guard<std::mutex> lock(mutex_);
            pusher_active_ = false;
            release_in_progress_ = false;
            commanded_force_ = 0.0;
        }

        return StatusCode::SUCCESS;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable(&status);
        }

        autopilot::hal::StickPusherFeedback feedback;
        const autopilot::hal::HALResult read_status = motor_hal_->readFeedback(feedback);
        if (read_status != autopilot::hal::HALResult::SUCCESS) {
            std::lock_guard<std::mutex> lock(mutex_);
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x1002U;
            return mapHALResult(read_status);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        updateStateFromFeedbackLocked(feedback);
        populateStatusLocked(feedback, status);
        return StatusCode::SUCCESS;
    }

    StatusCode performSelfTest() override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        autopilot::hal::StickPusherBITResult bit_result;
        const autopilot::hal::HALResult result =
            motor_hal_->executePowerOnSelfTest(bit_result);

        if (result != autopilot::hal::HALResult::SUCCESS || !bit_result.passed) {
            std::lock_guard<std::mutex> lock(mutex_);
            self_test_passed_ = false;
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ = 0x1003U;
            return result == autopilot::hal::HALResult::SUCCESS ?
                StatusCode::ERROR_SELF_TEST_FAILURE : mapHALResult(result);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        self_test_passed_ = true;
        health_status_ = ActuatorHealth::HEALTHY;
        fault_code_ = 0U;
        return StatusCode::SUCCESS;
    }

    StatusCode setEnabled(bool enable) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        if (enable) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!self_test_passed_) {
                    return StatusCode::NOT_INITIALIZED;
                }
                if (health_status_ == ActuatorHealth::FAILED) {
                    return StatusCode::ERROR_HARDWARE_FAILURE;
                }
            }

            const autopilot::hal::HALResult result = motor_hal_->enableActuator();
            if (result != autopilot::hal::HALResult::SUCCESS) {
                return mapHALResult(result);
            }

            std::lock_guard<std::mutex> lock(mutex_);
            enabled_ = true;
            return StatusCode::SUCCESS;
        }

        const autopilot::hal::HALResult result = motor_hal_->disableActuator();
        if (result != autopilot::hal::HALResult::SUCCESS &&
            result != autopilot::hal::HALResult::ERROR_NOT_INITIALIZED) {
            return mapHALResult(result);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        enabled_ = false;
        pusher_active_ = false;
        release_in_progress_ = false;
        target_force_ = 0.0;
        commanded_force_ = 0.0;
        return StatusCode::SUCCESS;
    }

    bool isEnabled() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return enabled_;
    }

    const ActuatorConfig& getConfig() const override {
        return config_;
    }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)> callback) override {
        if (!callback) {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        status_callbacks_.push_back(std::move(callback));
    }

    std::map<std::string, double> getTimingMetrics() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return {
            {"command_latency_ms", metrics_.command_latency_ms},
            {"force_response_time_ms", metrics_.force_response_time_ms},
            {"update_rate_hz", metrics_.update_rate_hz},
            {"position_tracking_error", metrics_.position_tracking_error},
            {"force_tracking_error", metrics_.force_tracking_error}
        };
    }

    StatusCode setForceGradient(const ForceGradient& gradient) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        const autopilot::hal::HALResult result = motor_hal_->configureForceFeedback(
            static_cast<float>(gradient.damping_coefficient),
            static_cast<float>(gradient.centering_force),
            static_cast<float>(gradient.breakout_force),
            static_cast<float>(gradient.stall_warning_force_increase),
            static_cast<float>(gradient.stall_buffet_amplitude),
            static_cast<float>(gradient.stall_buffet_frequency_hz));
        if (result != autopilot::hal::HALResult::SUCCESS) {
            return mapHALResult(result);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        force_gradient_ = gradient;
        return StatusCode::SUCCESS;
    }

    const ForceGradient& getForceGradient() const override {
        return force_gradient_;
    }

    StatusCode activatePusher(double initial_force,
                              double ramp_rate,
                              double max_force) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        initial_force = clampForce(initial_force, max_force_limit_);
        max_force = clampForce(max_force, max_force_limit_);
        max_force = std::max(initial_force, max_force);
        ramp_rate = std::max(0.1, std::min(2.0, ramp_rate));

        double initial_output_force = initial_force;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!enabled_) {
                return StatusCode::NOT_ACTIVE;
            }
            if (!self_test_passed_ || health_status_ == ActuatorHealth::FAILED) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            activation_profile_.initial_force = initial_force;
            activation_profile_.max_force = max_force;
            activation_profile_.ramp_rate = ramp_rate;
            activation_profile_.activation_time = std::chrono::steady_clock::now();
            initial_output_force = pilot_override_active_ ? 0.0 : initial_force;
            commanded_force_ = initial_output_force;
            target_force_ = max_force;
            pusher_active_ = true;
            release_in_progress_ = false;
        }

        if (!motor_hal_->isActuatorEnabled()) {
            const autopilot::hal::HALResult enable_status =
                motor_hal_->enableActuator();
            if (enable_status != autopilot::hal::HALResult::SUCCESS) {
                handleHardwareFault(0x1004U, "Actuator enable failed during activation.");
                return mapHALResult(enable_status);
            }
        }

        const autopilot::hal::HALResult command_status =
            motor_hal_->setForceCommand(static_cast<float>(initial_output_force));
        if (command_status != autopilot::hal::HALResult::SUCCESS) {
            handleHardwareFault(0x1005U, "Initial force command failed.");
            return mapHALResult(command_status);
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                    "Production stick pusher activated");
        return StatusCode::SUCCESS;
    }

    StatusCode deactivatePusher(double release_rate) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        release_rate = std::max(0.1, std::min(2.0, release_rate));
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pusher_active_ && !release_in_progress_) {
            return StatusCode::SUCCESS;
        }

        deactivation_profile_.release_rate = release_rate;
        deactivation_profile_.deactivation_time = std::chrono::steady_clock::now();
        target_force_ = 0.0;
        release_in_progress_ = true;
        return StatusCode::SUCCESS;
    }

    StatusCode applyForceModulation(double amplitude,
                                    double frequency_hz) override {
        if (!motor_hal_) {
            return reportHardwareUnavailable();
        }

        amplitude = std::max(0.0, std::min(0.5, amplitude));
        frequency_hz = std::max(0.0, std::min(20.0, frequency_hz));
        std::lock_guard<std::mutex> lock(mutex_);
        if (!enabled_) {
            return StatusCode::NOT_ACTIVE;
        }
        modulation_amplitude_ = amplitude;
        modulation_frequency_ = frequency_hz;
        modulation_phase_ = 0.0;
        modulation_active_ = amplitude > 0.0 && frequency_hz > 0.0;
        return StatusCode::SUCCESS;
    }

    double getPilotForce() const override {
        if (!motor_hal_) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return static_cast<double>(motor_hal_->readPilotForce());
    }

    bool isPilotOverriding(double threshold) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const double bounded_threshold = std::max(0.0, threshold);
        return pilot_override_active_ ||
            (pusher_active_ && std::isfinite(pilot_force_) &&
             pilot_force_ < -bounded_threshold);
    }

private:
    StatusCode reportHardwareUnavailable(ActuatorStatus* status = nullptr) {
        std::lock_guard<std::mutex> lock(mutex_);
        enabled_ = false;
        self_test_passed_ = false;
        pusher_active_ = false;
        release_in_progress_ = false;
        target_force_ = 0.0;
        commanded_force_ = 0.0;
        modulation_active_ = false;
        health_status_ = ActuatorHealth::FAILED;
        fault_code_ |= 0x1000U;

        if (status) {
            status->health = health_status_;
            status->position_valid = false;
            status->rate_valid = false;
            status->force_valid = false;
            status->fault_code = fault_code_;
            status->timestamp = std::chrono::steady_clock::now();
        }

        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    struct ActivationProfile {
        double initial_force{0.0};
        double max_force{0.0};
        double ramp_rate{0.5};
        std::chrono::steady_clock::time_point activation_time{};
    };

    struct DeactivationProfile {
        double release_rate{0.5};
        std::chrono::steady_clock::time_point deactivation_time{};
    };

    struct PerformanceMetrics {
        double command_latency_ms{0.0};
        double force_response_time_ms{0.0};
        double position_tracking_error{0.0};
        double force_tracking_error{0.0};
        double update_rate_hz{0.0};
    };

    void startHardwareMonitoring() {
        bool expected = false;
        if (!monitoring_thread_running_.compare_exchange_strong(expected, true)) {
            return;
        }
        monitoring_thread_ = std::thread(
            &StickPusherHardwareInterfaceProduction::hardwareMonitoringLoop, this);
    }

    void stopHardwareMonitoring() {
        monitoring_thread_running_ = false;
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
    }

    float updateActuatorCommand() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;
        dt = std::max(0.001, std::min(0.1, dt));

        bool disable_after_command = false;
        double target = 0.0;
        double rate = deactivation_profile_.release_rate;
        if (pilot_override_active_) {
            commanded_force_ = 0.0;
        } else if (pusher_active_ && !release_in_progress_) {
            target = target_force_;
            rate = activation_profile_.ramp_rate;
        }

        const double maximum_change = rate * dt;
        const double error = target - commanded_force_;
        if (std::abs(error) <= maximum_change) {
            commanded_force_ = target;
        } else {
            commanded_force_ += error > 0.0 ? maximum_change : -maximum_change;
        }

        if (release_in_progress_ && commanded_force_ <= 1.0e-4) {
            commanded_force_ = 0.0;
            pusher_active_ = false;
            release_in_progress_ = false;
            disable_after_command = true;
        }

        double output_force = commanded_force_;
        if (modulation_active_ && output_force > 0.0) {
            output_force *= 1.0 + modulation_amplitude_ * std::sin(
                2.0 * M_PI * modulation_frequency_ * modulation_phase_);
            modulation_phase_ += dt;
            if (modulation_phase_ > 1.0) {
                modulation_phase_ = std::fmod(modulation_phase_, 1.0);
            }
        }

        pending_disable_ = disable_after_command;
        return static_cast<float>(clampForce(output_force, max_force_limit_));
    }

    void updateStateFromFeedbackLocked(
        const autopilot::hal::StickPusherFeedback& feedback) {
        current_force_ = feedback.force_normalized;
        pilot_force_ = feedback.pilot_force_normalized;
        current_position_ = feedback.position_deg;
        position_rate_ = feedback.position_rate_deg_per_second;
        temperature_celsius_ = feedback.temperature_celsius;
        current_draw_amps_ = feedback.current_amps;
        position_valid_ = feedback.position_valid;
        force_valid_ = feedback.force_valid;
        if (feedback.fault_code != 0U) {
            fault_code_ = feedback.fault_code;
            health_status_ = ActuatorHealth::FAILED;
        }

        metrics_.position_tracking_error = std::abs(
            target_position_ - current_position_);
        metrics_.force_tracking_error = std::abs(target_force_ - current_force_);
        if (pusher_active_ && target_force_ > 0.0 &&
            metrics_.force_tracking_error <= 0.1 * target_force_) {
            metrics_.force_response_time_ms = std::chrono::duration<double, std::milli>(
                feedback.timestamp - activation_profile_.activation_time).count();
        }
    }

    void populateStatusLocked(
        const autopilot::hal::StickPusherFeedback& feedback,
        ActuatorStatus& status) const {
        status.actual_position = feedback.position_deg;
        status.actual_rate = feedback.position_rate_deg_per_second;
        status.actual_force = feedback.force_normalized;
        status.temperature_celsius = feedback.temperature_celsius;
        status.current_amps = feedback.current_amps;
        status.health = health_status_;
        status.position_valid = feedback.position_valid;
        status.rate_valid = feedback.position_valid;
        status.force_valid = feedback.force_valid;
        status.fault_code = fault_code_;
        status.timestamp = feedback.timestamp;
    }

    void monitorHardwareHealthLocked(
        const autopilot::hal::StickPusherFeedback& feedback) {
        if (!feedback.position_valid || !feedback.force_valid ||
            !feedback.pilot_force_valid) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x2000U;
        }
        if (!feedback.interlock_closed) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2001U;
            pusher_active_ = false;
            release_in_progress_ = false;
            commanded_force_ = 0.0;
            target_force_ = 0.0;
        }
        if (feedback.temperature_celsius > max_temperature_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2002U;
            pusher_active_ = false;
            release_in_progress_ = false;
            commanded_force_ = 0.0;
            target_force_ = 0.0;
        }
        if (feedback.current_amps > max_current_limit_) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x2003U;
        }
        if (std::abs(feedback.position_deg) > max_position_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2004U;
            pusher_active_ = false;
            release_in_progress_ = false;
            commanded_force_ = 0.0;
            target_force_ = 0.0;
        }
    }

    ActuatorStatus makeStatusAndCallbacks(
        std::vector<std::function<void(const ActuatorStatus&)>>& callbacks) {
        if (!motor_hal_) {
            ActuatorStatus status;
            reportHardwareUnavailable(&status);
            std::lock_guard<std::mutex> lock(mutex_);
            callbacks = status_callbacks_;
            return status;
        }

        autopilot::hal::StickPusherFeedback feedback;
        const autopilot::hal::HALResult read_status = motor_hal_->readFeedback(feedback);

        ActuatorStatus status;
        std::lock_guard<std::mutex> lock(mutex_);
        if (read_status != autopilot::hal::HALResult::SUCCESS) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2005U;
            status.health = health_status_;
            status.fault_code = fault_code_;
        } else {
            updateStateFromFeedbackLocked(feedback);
            monitorHardwareHealthLocked(feedback);
            populateStatusLocked(feedback, status);
        }
        callbacks = status_callbacks_;
        return status;
    }

    void runContinuousBITIfDue() {
        if (!motor_hal_) {
            return;
        }

        bool due = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = std::chrono::steady_clock::now();
            due = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now - last_cbit_time_)
                      .count() >= 1000;
            if (due) {
                last_cbit_time_ = now;
            }
        }
        if (!due) {
            return;
        }

        autopilot::hal::StickPusherBITResult result;
        const autopilot::hal::HALResult status =
            motor_hal_->executeContinuousBIT(result);
        if (status != autopilot::hal::HALResult::SUCCESS || !result.passed) {
            std::lock_guard<std::mutex> lock(mutex_);
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x2006U;
        }
    }

    void hardwareMonitoringLoop() {
        auto last_metric_time = std::chrono::steady_clock::now();
        uint32_t update_count = 0U;

        while (monitoring_thread_running_.load()) {
            if (!motor_hal_) {
                reportHardwareUnavailable();
                break;
            }

            const float output_force = updateActuatorCommand();
            const autopilot::hal::HALResult command_status =
                motor_hal_->setForceCommand(output_force);
            if (command_status != autopilot::hal::HALResult::SUCCESS &&
                motor_hal_->isActuatorEnabled()) {
                handleHardwareFault(0x2007U, "Force command transmission failed.");
            }

            bool disable = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                disable = pending_disable_;
                pending_disable_ = false;
            }
            if (disable) {
                motor_hal_->setForceCommand(0.0F);
                motor_hal_->disableActuator();
            }

            runContinuousBITIfDue();

            std::vector<std::function<void(const ActuatorStatus&)>> callbacks;
            const ActuatorStatus status = makeStatusAndCallbacks(callbacks);
            for (const auto& callback : callbacks) {
                callback(status);
            }

            ++update_count;
            const auto now = std::chrono::steady_clock::now();
            const double elapsed = std::chrono::duration<double>(
                now - last_metric_time).count();
            if (elapsed >= 1.0) {
                std::lock_guard<std::mutex> lock(mutex_);
                metrics_.update_rate_hz = static_cast<double>(update_count) / elapsed;
                update_count = 0U;
                last_metric_time = now;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    void handleHardwareFault(uint32_t fault_code, const std::string& description) {
        bool switch_channel = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            fault_code_ = fault_code;
            health_status_ = ActuatorHealth::FAILED;
            pusher_active_ = false;
            release_in_progress_ = false;
            target_force_ = 0.0;
            commanded_force_ = 0.0;
            switch_channel = motor_hal_ && !motor_hal_->isRedundantChannelActive();
        }

        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "Stick pusher hardware fault: " + description);
        if (motor_hal_ && switch_channel) {
            const autopilot::hal::HALResult switch_status =
                motor_hal_->switchToRedundantChannel();
            if (switch_status == autopilot::hal::HALResult::SUCCESS) {
                std::lock_guard<std::mutex> lock(mutex_);
                health_status_ = ActuatorHealth::DEGRADED;
            }
        }
    }

    void handleOverrideChange(bool override_active) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pilot_override_active_ = override_active;
        }
        if (override_active) {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                           "Pilot override detected on stick pusher");
        }
    }

    std::unique_ptr<autopilot::hal::StickPusherMotorHAL> motor_hal_;

    ActuatorConfig config_;
    mutable std::mutex mutex_;
    bool enabled_;
    bool pusher_active_;
    bool release_in_progress_;
    bool pilot_override_active_;
    bool self_test_passed_;

    double current_force_;
    double commanded_force_;
    double target_force_;
    double pilot_force_;
    double current_position_{0.0};
    double target_position_{0.0};
    double position_rate_{0.0};
    bool position_valid_{false};
    bool force_valid_{false};

    double force_rate_limit_;
    double max_force_limit_;
    double max_position_limit_;
    double max_temperature_limit_;
    double max_current_limit_;
    double temperature_celsius_{25.0};
    double current_draw_amps_{0.0};
    uint32_t fault_code_;
    ActuatorHealth health_status_;

    ForceGradient force_gradient_;
    bool modulation_active_;
    double modulation_amplitude_;
    double modulation_frequency_;
    double modulation_phase_;

    ActivationProfile activation_profile_;
    DeactivationProfile deactivation_profile_;
    ActuatorCommand last_command_;
    std::chrono::steady_clock::time_point last_command_time_{};
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_cbit_time_;

    PerformanceMetrics metrics_;
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;

    bool pending_disable_{false};
    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_thread_running_{false};
};

std::unique_ptr<StickPusherInterface> ActuatorInterfaceFactory::createStickPusherProduction(
    const ActuatorConfig& config) {
    (void)config;
    return std::make_unique<StickPusherHardwareInterfaceProduction>();
}

std::unique_ptr<StickPusherInterface> ActuatorInterfaceFactory::createStickPusherProduction(
    const ActuatorConfig& config,
    std::unique_ptr<autopilot::hal::StickPusherMotorHAL> motor_hal) {
    (void)config;
    return std::make_unique<StickPusherHardwareInterfaceProduction>(
        std::move(motor_hal));
}

} // namespace ap
