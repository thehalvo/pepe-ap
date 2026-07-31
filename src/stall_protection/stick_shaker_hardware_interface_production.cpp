#include "../../include/actuator_interface.h"
#include "../../include/hal/stick_shaker_motor_hal.h"
#include "../../include/hal/hal_types.h"
#include "../../include/logger.h"
#include "../../include/subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>
#include <thread>
#include <atomic>
#include <mutex>

namespace ap {

/**
 * @brief Production implementation of stick shaker hardware interface
 *
 * This class provides the hardware integration layer for the stick shaker
 * vibration system using real hardware drivers through the Motor HAL.
 * Unlike the simulation variant, this implementation interfaces with actual
 * motor controller registers, ADC sensors, and safety interlocks.
 *
 * Hardware interfaces:
 * - PWM motor controller via memory mapped registers
 * - MEMS accelerometer for vibration feedback via ADC
 * - Current sense amplifier for motor current monitoring
 * - Temperature sensor for thermal protection
 * - Safety interlock GPIO input
 * - Redundant motor driver for fault tolerance
 *
 * @requirement [IR-SP-03] Interface with the stick shaker mechanism
 * @requirement [FR-SP-04] Provide stick shaker alerts when approach to stall conditions are detected
 * @requirement [SR-SIF-04] Built in self tests at power up
 * @requirement [SR-SIF-05] Periodic built in tests during operation
 *
 * DAL: A (catastrophic failure condition)
 */
class StickShakerHardwareInterfaceProduction : public StickShakerInterface {
public:
    StickShakerHardwareInterfaceProduction()
        : enabled_(false),
          shaker_active_(false),
          current_intensity_(0.0),
          target_intensity_(0.0),
          vibration_frequency_(8.0),
          vibration_amplitude_(0.5),
          pattern_type_(0),
          ramp_time_ms_(100),
          last_update_time_(std::chrono::steady_clock::now()),
          fault_code_(0),
          health_status_(ActuatorHealth::HEALTHY),
          self_test_passed_(false) {

        metrics_.activation_latency_ms = 0.0;
        metrics_.deactivation_latency_ms = 0.0;
        metrics_.frequency_accuracy_hz = 0.0;
        metrics_.amplitude_accuracy = 0.0;
        metrics_.update_rate_hz = 0.0;

        motor_hal_ = autopilot::hal::StickShakerMotorHALFactory::createMotorHAL(
            autopilot::hal::HardwarePlatform::CORTEX_M7, false);
    }

    ~StickShakerHardwareInterfaceProduction() override {
        if (motor_hal_ && motor_hal_->isInitialized()) {
            motor_hal_->disableMotorDriver();
            motor_hal_->shutdown();
        }

        if (monitoring_thread_running_) {
            monitoring_thread_running_ = false;
            if (monitoring_thread_.joinable()) {
                monitoring_thread_.join();
            }
        }
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        try {
            config_ = config;

            if (config_.type != ActuatorType::STICK_SHAKER) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Invalid actuator type for stick shaker");
                return StatusCode::INVALID_ARGUMENT;
            }

            autopilot::hal::StickShakerMotorConfig motor_config =
                autopilot::hal::StickShakerMotorHALFactory::getDefaultConfig(
                    autopilot::hal::StickShakerMotorType::ERM_DC_MOTOR);

            motor_config.max_current_amps = static_cast<float>(config_.max_current_amps);
            motor_config.max_temperature_celsius = static_cast<float>(config_.max_temperature_celsius);

            autopilot::hal::HALResult hal_result = motor_hal_->initialize(motor_config);
            if (hal_result != autopilot::hal::HALResult::SUCCESS) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize motor HAL: " +
                           std::string(autopilot::hal::hal_result_to_string(hal_result)));
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            motor_hal_->setFaultCallback(
                [this](uint32_t fault_code, const std::string& description) {
                    handleMotorFault(fault_code, description);
                });

            motor_hal_->setInterlockCallback(
                [this](bool engaged) {
                    handleInterlockChange(engaged);
                });

            StatusCode test_result = performSelfTest();
            if (test_result != StatusCode::SUCCESS) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Stick shaker self test failed");
                return test_result;
            }

            startHardwareMonitoring();

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick shaker production hardware initialized successfully");

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception during stick shaker initialization: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ACTIVE;
        }

        auto command_time = std::chrono::steady_clock::now();

        try {
            last_command_ = command;
            last_command_time_ = command_time;

            if (command.engage) {
                target_intensity_ = std::min(command.force, 1.0);
                if (!shaker_active_) {
                    activation_start_time_ = command_time;

                    autopilot::hal::HALResult result = motor_hal_->enableMotorDriver();
                    if (result != autopilot::hal::HALResult::SUCCESS) {
                        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                                   "Failed to enable motor driver");
                        return StatusCode::ERROR_HARDWARE_FAILURE;
                    }

                    shaker_active_ = true;
                }

                uint32_t duty_permille = static_cast<uint32_t>(target_intensity_ * 1000.0);
                motor_hal_->setMotorDuty(duty_permille);

            } else {
                target_intensity_ = 0.0;
                if (shaker_active_) {
                    deactivation_start_time_ = command_time;

                    motor_hal_->setMotorDuty(0);
                    motor_hal_->disableMotorDriver();

                    shaker_active_ = false;
                }
            }

            auto response_time = std::chrono::steady_clock::now();
            double latency_ms = std::chrono::duration<double, std::milli>(
                response_time - command_time).count();

            if (command.engage && !shaker_active_) {
                metrics_.activation_latency_ms = latency_ms;
            } else if (!command.engage && shaker_active_) {
                metrics_.deactivation_latency_ms = latency_ms;
            }

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception sending stick shaker command: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        std::lock_guard<std::mutex> lock(mutex_);

        try {
            autopilot::hal::MotorDriverStatus motor_status;
            autopilot::hal::HALResult result = motor_hal_->getMotorStatus(motor_status);

            if (result == autopilot::hal::HALResult::SUCCESS) {
                status.actual_position = 0.0;
                status.actual_rate = motor_status.actual_frequency_hz;
                status.actual_force = motor_status.pwm_duty_percent / 100.0;
                status.temperature_celsius = motor_status.temperature_celsius;
                status.current_amps = motor_status.current_amps;
                status.health = motor_status.fault_active ? ActuatorHealth::FAILED :
                               (motor_status.enabled ? ActuatorHealth::HEALTHY : ActuatorHealth::UNKNOWN);
                status.position_valid = false;
                status.rate_valid = true;
                status.force_valid = true;
                status.fault_code = motor_status.fault_code;
                status.timestamp = motor_status.timestamp;

                motor_temperature_ = motor_status.temperature_celsius;
                motor_current_ = motor_status.current_amps;
                fault_code_ = motor_status.fault_code;
            }

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception getting stick shaker status: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode performSelfTest() override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Starting stick shaker production self test");

        try {
            self_test_passed_ = false;

            autopilot::hal::StickShakerBITResult bit_result;
            autopilot::hal::HALResult result = motor_hal_->executePowerOnSelfTest(bit_result);

            if (result != autopilot::hal::HALResult::SUCCESS || !bit_result.passed) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Motor HAL POST failed: " + bit_result.failure_description);
                fault_code_ = 0x1000;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            if (!bit_result.motor_control_ok) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Motor control test failed");
                fault_code_ = 0x1001;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            if (!bit_result.vibration_sensor_ok) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Vibration sensor test failed");
                fault_code_ = 0x1002;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            if (!bit_result.current_sense_ok) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Current sensor test failed");
                fault_code_ = 0x1003;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            if (!bit_result.temperature_sense_ok) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Temperature sensor test failed");
                fault_code_ = 0x1004;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            if (!bit_result.interlock_circuit_ok) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Safety interlock test failed");
                fault_code_ = 0x1008;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            autopilot::hal::StickShakerBITResult motor_test_result;
            result = motor_hal_->testMotorResponse(motor_test_result);
            if (result == autopilot::hal::HALResult::SUCCESS && motor_test_result.passed) {
                metrics_.frequency_accuracy_hz = motor_test_result.measured_frequency_error_percent;
                metrics_.amplitude_accuracy = motor_test_result.measured_amplitude_error_percent;
            }

            self_test_passed_ = true;
            fault_code_ = 0;
            health_status_ = ActuatorHealth::HEALTHY;

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick shaker production self test passed");

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception during self test: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode setEnabled(bool enable) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (enable && !self_test_passed_) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick shaker without passing self test");
            return StatusCode::NOT_INITIALIZED;
        }

        if (enable && health_status_ == ActuatorHealth::FAILED) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick shaker in failed state");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        if (enable && !motor_hal_->isInterlockClosed()) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick shaker with interlock open");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        enabled_ = enable;

        if (!enable) {
            target_intensity_ = 0.0;
            if (shaker_active_) {
                motor_hal_->setMotorDuty(0);
                motor_hal_->disableMotorDriver();
                shaker_active_ = false;
            }
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick shaker " + std::string(enable ? "enabled" : "disabled"));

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
        std::lock_guard<std::mutex> lock(mutex_);
        status_callbacks_.push_back(callback);
    }

    std::map<std::string, double> getTimingMetrics() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        std::map<std::string, double> timing_metrics;
        timing_metrics["activation_latency_ms"] = metrics_.activation_latency_ms;
        timing_metrics["deactivation_latency_ms"] = metrics_.deactivation_latency_ms;
        timing_metrics["frequency_accuracy_hz"] = metrics_.frequency_accuracy_hz;
        timing_metrics["amplitude_accuracy"] = metrics_.amplitude_accuracy;
        timing_metrics["update_rate_hz"] = metrics_.update_rate_hz;

        return timing_metrics;
    }

    StatusCode setVibrationPattern(double frequency_hz,
                                 double amplitude,
                                 int pattern_type) override {
        std::lock_guard<std::mutex> lock(mutex_);

        vibration_frequency_ = std::max(1.0, std::min(20.0, frequency_hz));
        vibration_amplitude_ = std::max(0.0, std::min(1.0, amplitude));
        pattern_type_ = std::max(0, std::min(2, pattern_type));

        motor_hal_->setVibrationFrequency(static_cast<float>(vibration_frequency_));

        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                    "Vibration pattern set (Freq=" + std::to_string(vibration_frequency_) +
                    "Hz, Amp=" + std::to_string(vibration_amplitude_) +
                    ", Pattern=" + std::to_string(pattern_type_) + ")");

        return StatusCode::SUCCESS;
    }

    StatusCode activateShaker(double intensity,
                            uint32_t ramp_time_ms) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ACTIVE;
        }

        target_intensity_ = std::max(0.0, std::min(1.0, intensity));
        ramp_time_ms_ = std::max(uint32_t(10), std::min(uint32_t(1000), ramp_time_ms));

        autopilot::hal::HALResult result = motor_hal_->enableMotorDriver();
        if (result != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                       "Failed to enable motor driver for activation");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        shaker_active_ = true;
        activation_start_time_ = std::chrono::steady_clock::now();

        uint32_t duty_permille = static_cast<uint32_t>(target_intensity_ * vibration_amplitude_ * 1000.0);
        motor_hal_->setMotorDuty(duty_permille);

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick shaker activated (Intensity=" + std::to_string(target_intensity_) +
                   ", Ramp=" + std::to_string(ramp_time_ms_) + "ms)");

        return StatusCode::SUCCESS;
    }

    StatusCode deactivateShaker(uint32_t ramp_time_ms) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!shaker_active_) {
            return StatusCode::SUCCESS;
        }

        target_intensity_ = 0.0;
        ramp_time_ms_ = std::max(uint32_t(10), std::min(uint32_t(1000), ramp_time_ms));
        deactivation_start_time_ = std::chrono::steady_clock::now();

        motor_hal_->setMotorDuty(0);
        motor_hal_->disableMotorDriver();

        shaker_active_ = false;

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick shaker deactivated (Ramp=" + std::to_string(ramp_time_ms_) + "ms)");

        return StatusCode::SUCCESS;
    }

    double getVibrationFeedback() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        autopilot::hal::VibrationMeasurement measurement;
        if (motor_hal_->readVibrationSensor(measurement) == autopilot::hal::HALResult::SUCCESS) {
            return static_cast<double>(measurement.amplitude);
        }

        return measured_amplitude_;
    }

private:
    void startHardwareMonitoring() {
        monitoring_thread_running_ = true;

        monitoring_thread_ = std::thread([this]() {
            while (monitoring_thread_running_) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    updateFromHardware();
                    runContinuousBIT();
                    notifyStatusCallbacks();
                    updatePerformanceMetrics();
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        });
    }

    void updateFromHardware() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;

        if (shaker_active_) {
            if (current_intensity_ < target_intensity_) {
                double ramp_rate = 1.0 / (ramp_time_ms_ / 1000.0);
                current_intensity_ = std::min(target_intensity_,
                                            current_intensity_ + ramp_rate * dt);
            } else if (current_intensity_ > target_intensity_) {
                double ramp_rate = 1.0 / (ramp_time_ms_ / 1000.0);
                current_intensity_ = std::max(target_intensity_,
                                            current_intensity_ - ramp_rate * dt);

                if (current_intensity_ <= 0.0) {
                    shaker_active_ = false;
                    current_intensity_ = 0.0;
                }
            }

            uint32_t duty_permille = static_cast<uint32_t>(current_intensity_ * vibration_amplitude_ * 1000.0);
            motor_hal_->setMotorDuty(duty_permille);
        }

        autopilot::hal::VibrationMeasurement vibration;
        if (motor_hal_->readVibrationSensor(vibration) == autopilot::hal::HALResult::SUCCESS) {
            measured_amplitude_ = static_cast<double>(vibration.amplitude);
            measured_frequency_ = static_cast<double>(vibration.frequency_hz);
        }

        motor_temperature_ = static_cast<double>(motor_hal_->readDriverTemperature());
        motor_current_ = static_cast<double>(motor_hal_->readMotorCurrent());
    }

    void runContinuousBIT() {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_cbit_time_).count();

        if (elapsed >= 1000) {
            autopilot::hal::StickShakerBITResult cbit_result;
            motor_hal_->executeContinuousBIT(cbit_result);

            if (!cbit_result.passed) {
                health_status_ = ActuatorHealth::DEGRADED;
                AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                              "CBIT detected issue: " + cbit_result.failure_description);
            }

            last_cbit_time_ = now;
        }

        if (motor_temperature_ > max_temperature_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2000;
            if (shaker_active_) {
                motor_hal_->setMotorDuty(0);
                motor_hal_->disableMotorDriver();
                shaker_active_ = false;
            }
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Stick shaker over temperature fault");
        }

        if (motor_current_ > max_current_limit_) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x2001;
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                          "Stick shaker over current warning");
        }

        if (shaker_active_) {
            auto duration = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - activation_start_time_).count();

            if (duration > max_continuous_duration_sec_) {
                health_status_ = ActuatorHealth::DEGRADED;
                fault_code_ |= 0x2002;
                AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                              "Stick shaker continuous operation limit exceeded");
            }
        }

        if (motor_temperature_ < max_temperature_limit_ - 5.0 &&
            motor_current_ < max_current_limit_ - 0.5) {
            if (health_status_ == ActuatorHealth::DEGRADED) {
                health_status_ = ActuatorHealth::HEALTHY;
                fault_code_ = 0;
                AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                           "Stick shaker health restored");
            }
        }
    }

    void handleMotorFault(uint32_t fault_code, const std::string& description) {
        std::lock_guard<std::mutex> lock(mutex_);

        fault_code_ = fault_code;
        health_status_ = ActuatorHealth::FAILED;

        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                    "Motor fault detected: " + description);

        if (motor_hal_->isRedundantDriverActive() == false) {
            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Attempting switch to redundant motor driver");
            motor_hal_->switchToRedundantDriver();
        }
    }

    void handleInterlockChange(bool engaged) {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!engaged && shaker_active_) {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                          "Interlock opened while shaker active, stopping motor");
            motor_hal_->setMotorDuty(0);
            motor_hal_->disableMotorDriver();
            shaker_active_ = false;
            target_intensity_ = 0.0;
        }
    }

    void notifyStatusCallbacks() {
        if (status_callbacks_.empty()) return;

        ActuatorStatus status;
        status.actual_position = 0.0;
        status.actual_rate = measured_frequency_;
        status.actual_force = current_intensity_;
        status.temperature_celsius = motor_temperature_;
        status.current_amps = motor_current_;
        status.health = health_status_;
        status.position_valid = false;
        status.rate_valid = true;
        status.force_valid = true;
        status.fault_code = fault_code_;
        status.timestamp = std::chrono::steady_clock::now();

        for (const auto& callback : status_callbacks_) {
            callback(status);
        }
    }

    void updatePerformanceMetrics() {
        static auto last_metric_update = std::chrono::steady_clock::now();
        static int update_count = 0;

        update_count++;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_metric_update).count();

        if (elapsed >= 1.0) {
            metrics_.update_rate_hz = update_count / elapsed;
            update_count = 0;
            last_metric_update = now;
        }

        if (shaker_active_ && current_intensity_ > 0.1) {
            metrics_.frequency_accuracy_hz = std::abs(measured_frequency_ - vibration_frequency_);
        }

        if (shaker_active_ && target_intensity_ > 0.1) {
            double expected_amplitude = target_intensity_ * vibration_amplitude_;
            metrics_.amplitude_accuracy = std::abs(measured_amplitude_ - expected_amplitude);
        }
    }

    std::unique_ptr<autopilot::hal::StickShakerMotorHAL> motor_hal_;

    ActuatorConfig config_;
    mutable std::mutex mutex_;
    bool enabled_;
    bool shaker_active_;
    bool self_test_passed_;

    double current_intensity_;
    double target_intensity_;
    double vibration_frequency_;
    double vibration_amplitude_;
    int pattern_type_;
    uint32_t ramp_time_ms_;

    double measured_amplitude_{0.0};
    double measured_frequency_{0.0};

    double motor_temperature_{20.0};
    double motor_current_{0.0};
    uint32_t fault_code_;
    ActuatorHealth health_status_;

    double max_temperature_limit_{75.0};
    double max_current_limit_{3.5};
    double max_continuous_duration_sec_{300.0};

    std::chrono::steady_clock::time_point activation_start_time_;
    std::chrono::steady_clock::time_point deactivation_start_time_;
    std::chrono::steady_clock::time_point last_command_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_cbit_time_;

    ActuatorCommand last_command_;

    struct PerformanceMetrics {
        double activation_latency_ms;
        double deactivation_latency_ms;
        double frequency_accuracy_hz;
        double amplitude_accuracy;
        double update_rate_hz;
    } metrics_;

    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;

    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_thread_running_{false};
};

std::unique_ptr<StickShakerInterface> ActuatorInterfaceFactory::createStickShakerProduction(
    const ActuatorConfig& config) {
    return std::make_unique<StickShakerHardwareInterfaceProduction>();
}

} // namespace ap
