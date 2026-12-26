#include "../../include/actuator_interface.h"
#include "../../include/hal/stick_shaker_motor_hal.h"
#include "../../include/hal/platform/platform_hal.h"
#include "../../include/hal/hal_types.h"
#include "../../include/logger.h"
#include "../../include/subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>
#include <thread>
#include <atomic>
#include <mutex>
#include <utility>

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
    explicit StickShakerHardwareInterfaceProduction(
        std::unique_ptr<autopilot::hal::StickShakerMotorHAL> motor_hal,
        const autopilot::hal::StickShakerMotorConfig& motor_config)
        : motor_hal_(std::move(motor_hal)),
          motor_config_(motor_config),
          enabled_(false),
          shaker_active_(false),
          self_test_passed_(false),
          current_intensity_(0.0),
          target_intensity_(0.0),
          vibration_frequency_(8.0),
          vibration_amplitude_(0.5),
          pattern_type_(0),
          ramp_time_ms_(100),
          fault_code_(0),
          health_status_(ActuatorHealth::UNKNOWN),
          last_update_time_(std::chrono::steady_clock::now()) {

        metrics_.activation_latency_ms = 0.0;
        metrics_.deactivation_latency_ms = 0.0;
        metrics_.frequency_accuracy_hz = 0.0;
        metrics_.amplitude_accuracy = 0.0;
        metrics_.update_rate_hz = 0.0;
    }

    ~StickShakerHardwareInterfaceProduction() override {
        monitoring_thread_running_ = false;
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
        if (motor_hal_ && motor_hal_->isInitialized()) {
            motor_hal_->disableMotorDriver();
            motor_hal_->shutdown();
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

            motor_config_.max_current_amps = std::min(
                motor_config_.max_current_amps, static_cast<float>(config_.max_current_amps));
            motor_config_.max_temperature_celsius = std::min(
                motor_config_.max_temperature_celsius, static_cast<float>(config_.max_temperature_celsius));
            max_current_limit_ = motor_config_.max_current_amps;
            max_temperature_limit_ = motor_config_.max_temperature_celsius;

            autopilot::hal::HALResult hal_result = motor_hal_->initialize(motor_config_);
            if (hal_result != autopilot::hal::HALResult::SUCCESS) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize motor HAL: " +
                           std::string(autopilot::hal::hal_result_to_string(hal_result)));
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            StatusCode test_result = performSelfTestLocked();
            if (test_result != StatusCode::SUCCESS) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Stick shaker self test failed");
                return test_result;
            }

            // The motor can report a fault synchronously during its continuous test.
            motor_hal_->setFaultCallback([this](uint32_t code, const std::string&) {
                pending_motor_fault_.store(code);
            });
            motor_hal_->setInterlockCallback([this](bool closed) {
                if (!closed) pending_motor_fault_.store(0x1008U);
            });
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

        const auto start = std::chrono::steady_clock::now();
        const auto status = command.engage
            ? activateLocked(command.force, ramp_time_ms_)
            : stopMotorLocked();
        const double latency = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        if (command.engage) {
            metrics_.activation_latency_ms = latency;
        } else {
            metrics_.deactivation_latency_ms = latency;
        }
        return status;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        std::lock_guard<std::mutex> lock(mutex_);

        return readStatusLocked(status);
    }

    StatusCode performSelfTest() override {
        std::lock_guard<std::mutex> lock(mutex_);
        return performSelfTestLocked();
    }

private:
    StatusCode performSelfTestLocked() {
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
            if (result != autopilot::hal::HALResult::SUCCESS || !motor_test_result.passed) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Stick shaker motor response test failed");
                fault_code_ = 0x1001;
                health_status_ = ActuatorHealth::FAILED;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
            metrics_.frequency_accuracy_hz = motor_test_result.measured_frequency_error_percent;
            metrics_.amplitude_accuracy = motor_test_result.measured_amplitude_error_percent;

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

public:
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

        if (!enable && stopMotorLocked() != StatusCode::OK) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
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

        if (motor_hal_->setVibrationFrequency(static_cast<float>(vibration_frequency_)) !=
            autopilot::hal::HALResult::SUCCESS) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                    "Vibration pattern set (Freq=" + std::to_string(vibration_frequency_) +
                    "Hz, Amp=" + std::to_string(vibration_amplitude_) +
                    ", Pattern=" + std::to_string(pattern_type_) + ")");

        return StatusCode::SUCCESS;
    }

    StatusCode activateShaker(double intensity,
                            uint32_t ramp_time_ms) override {
        std::lock_guard<std::mutex> lock(mutex_);

        return activateLocked(intensity, ramp_time_ms);
    }

    StatusCode deactivateShaker(uint32_t) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return stopMotorLocked();
    }

    double getVibrationFeedback() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        return measured_amplitude_;
    }

private:
    StatusCode activateLocked(double intensity, uint32_t ramp_time_ms) {
        if (!enabled_) return StatusCode::NOT_ACTIVE;
        if (!std::isfinite(intensity)) return StatusCode::INVALID_ARGUMENT;
        if (intensity <= 0.0) return stopMotorLocked();
        if (!self_test_passed_ || health_status_ != ActuatorHealth::HEALTHY ||
            pending_motor_fault_.load() != 0 || !motor_hal_->isInterlockClosed()) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        if (!shaker_active_) {
            if (motor_hal_->enableMotorDriver() != autopilot::hal::HALResult::SUCCESS) {
                motor_hal_->disableMotorDriver();
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
            shaker_active_ = true;
            activation_start_time_ = std::chrono::steady_clock::now();
        }
        target_intensity_ = std::clamp(intensity, 0.0, 1.0);
        ramp_time_ms_ = std::clamp(ramp_time_ms, 10U, 1000U);
        // Apply the first monitoring interval without jumping straight to full duty.
        last_update_time_ = std::chrono::steady_clock::now();
        if (!advanceMotorLocked(0.010)) {
            stopMotorLocked();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        return StatusCode::OK;
    }

    bool advanceMotorLocked(double elapsed_seconds) {
        const double step = 1000.0 * elapsed_seconds / ramp_time_ms_;
        const double next = std::clamp(target_intensity_,
                                       current_intensity_ - step, current_intensity_ + step);
        const auto duty = static_cast<uint32_t>(next * vibration_amplitude_ * 1000.0);
        if (motor_hal_->setMotorDuty(duty) != autopilot::hal::HALResult::SUCCESS) {
            return false;
        }
        current_intensity_ = next;
        return true;
    }

    StatusCode stopMotorLocked() {
        target_intensity_ = 0.0;
        if (!shaker_active_ && !motor_hal_->isMotorDriverEnabled()) return StatusCode::OK;

        // Always attempt to disable the driver even if the duty write failed.
        const auto duty = motor_hal_->setMotorDuty(0);
        const auto disabled = motor_hal_->disableMotorDriver();
        if (disabled != autopilot::hal::HALResult::SUCCESS) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        shaker_active_ = false;
        current_intensity_ = 0.0;
        return duty == autopilot::hal::HALResult::SUCCESS
            ? StatusCode::OK : StatusCode::ERROR_HARDWARE_FAILURE;
    }

    StatusCode readStatusLocked(ActuatorStatus& status) {
        autopilot::hal::MotorDriverStatus motor{};
        status = ActuatorStatus{};
        status.position_valid = false;
        if (motor_hal_->getMotorStatus(motor) != autopilot::hal::HALResult::SUCCESS) {
            status.health = ActuatorHealth::FAILED;
            status.fault_code = autopilot::hal::MotorFaultBits::COMM_ERROR;
            status.rate_valid = false;
            status.force_valid = false;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        status.actual_rate = motor.actual_frequency_hz;
        status.actual_force = motor.pwm_duty_percent / 100.0;
        status.temperature_celsius = motor.temperature_celsius;
        status.current_amps = motor.current_amps;
        status.timestamp = motor.timestamp;
        status.health = health_status_;
        status.fault_code = fault_code_;
        if (motor.fault_active || motor.fault_code != 0 || !motor.interlock_engaged ||
            !self_test_passed_ || (shaker_active_ && !motor.enabled)) {
            status.health = ActuatorHealth::FAILED;
            if (motor.fault_code != 0) status.fault_code = motor.fault_code;
            if (!motor.interlock_engaged) status.fault_code = 0x1008U;
        }
        return StatusCode::OK;
    }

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

        if (shaker_active_ && target_intensity_ > 0.0 && !advanceMotorLocked(dt)) {
            pending_motor_fault_.store(autopilot::hal::MotorFaultBits::COMM_ERROR);
        }

        autopilot::hal::VibrationMeasurement vibration{};
        if (motor_hal_->readVibrationSensor(vibration) == autopilot::hal::HALResult::SUCCESS &&
            vibration.valid && std::isfinite(vibration.amplitude)) {
            measured_amplitude_ = static_cast<double>(vibration.amplitude);
            measured_frequency_ = static_cast<double>(vibration.frequency_hz);
        } else {
            pending_motor_fault_.store(autopilot::hal::MotorFaultBits::COMM_ERROR);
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
            const auto result = motor_hal_->executeContinuousBIT(cbit_result);
            continuous_test_failed_ = result != autopilot::hal::HALResult::SUCCESS ||
                                      !cbit_result.passed || !cbit_result.interlock_circuit_ok;
            if (continuous_test_failed_ && health_status_ != ActuatorHealth::FAILED) {
                health_status_ = ActuatorHealth::DEGRADED;
                AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                              "CBIT detected issue: " + cbit_result.failure_description);
            }

            last_cbit_time_ = now;
        }

        const uint32_t motor_fault = pending_motor_fault_.exchange(0);
        if (motor_fault != 0 || motor_temperature_ > max_temperature_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ = motor_fault != 0 ? motor_fault : 0x2000U;
        }
        if (health_status_ == ActuatorHealth::FAILED) {
            stopMotorLocked();
            return;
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

        if (!continuous_test_failed_ && fault_code_ != 0x2002U &&
            motor_temperature_ < max_temperature_limit_ - 5.0 &&
            motor_current_ < max_current_limit_ - 0.5) {
            if (health_status_ == ActuatorHealth::DEGRADED) {
                health_status_ = ActuatorHealth::HEALTHY;
                fault_code_ = 0;
                AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                           "Stick shaker health restored");
            }
        }
    }

    void notifyStatusCallbacks() {
        if (status_callbacks_.empty()) return;
        ActuatorStatus status;
        readStatusLocked(status);
        for (const auto& callback : status_callbacks_) {
            callback(status);
        }
    }

    void updatePerformanceMetrics() {
        ++update_count_;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_metric_update_).count();

        if (elapsed >= 1.0) {
            metrics_.update_rate_hz = update_count_ / elapsed;
            update_count_ = 0;
            last_metric_update_ = now;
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
    autopilot::hal::StickShakerMotorConfig motor_config_;

    ActuatorConfig config_;
    mutable std::mutex mutex_;
    bool enabled_;
    bool shaker_active_;
    bool self_test_passed_;
    bool continuous_test_failed_ = false;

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
    std::atomic<uint32_t> pending_motor_fault_{0};
    ActuatorHealth health_status_;

    double max_temperature_limit_{75.0};
    double max_current_limit_{3.5};
    double max_continuous_duration_sec_{300.0};

    std::chrono::steady_clock::time_point activation_start_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_cbit_time_;

    struct PerformanceMetrics {
        double activation_latency_ms;
        double deactivation_latency_ms;
        double frequency_accuracy_hz;
        double amplitude_accuracy;
        double update_rate_hz;
    } metrics_;
    std::chrono::steady_clock::time_point last_metric_update_ = std::chrono::steady_clock::now();
    unsigned update_count_ = 0;

    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;

    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_thread_running_{false};
};

std::unique_ptr<StickShakerInterface> ActuatorInterfaceFactory::createStickShakerProduction(
    const ActuatorConfig&) {
    using namespace autopilot::hal;
    auto board = platform::PlatformHALProviderRegistry::get();
    if (!board || !board->is_initialized() || board->is_error() ||
        board->get_platform() == HardwarePlatform::SIMULATION) {
        return nullptr;
    }
    auto config = StickShakerMotorHALFactory::getDefaultConfig(StickShakerMotorType::ERM_DC_MOTOR);
    auto motor = board->create_stick_shaker_motor(config);
    if (!motor || motor->isSimulationMode()) return nullptr;
    return std::make_unique<StickShakerHardwareInterfaceProduction>(std::move(motor), config);
}

std::unique_ptr<StickShakerInterface> ActuatorInterfaceFactory::createStickShakerProduction(
    const ActuatorConfig&,
    std::unique_ptr<autopilot::hal::StickShakerMotorHAL> motor_hal) {
    if (!motor_hal) return nullptr;
    const auto config = autopilot::hal::StickShakerMotorHALFactory::getDefaultConfig(
        autopilot::hal::StickShakerMotorType::ERM_DC_MOTOR);
    return std::make_unique<StickShakerHardwareInterfaceProduction>(std::move(motor_hal), config);
}

} // namespace ap
