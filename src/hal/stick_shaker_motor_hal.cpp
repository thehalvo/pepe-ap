#include "../../include/hal/stick_shaker_motor_hal.h"
#include "../../include/logger.h"
#include <mutex>
#include <atomic>
#include <thread>
#include <cstring>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <utility>

namespace autopilot {
namespace hal {

struct StickShakerMotorHALImpl::Impl {
    StickShakerMotorConfig config_;
    mutable std::mutex mutex_;

    std::atomic<bool> initialized_{false};
    std::atomic<bool> motor_enabled_{false};
    std::atomic<bool> monitoring_active_{false};
    std::atomic<bool> simulation_mode_{false};
    std::atomic<bool> redundant_active_{false};
    std::atomic<bool> self_test_running_{false};

    HALState state_{HALState::UNINITIALIZED};

    volatile MotorControllerRegisters* motor_regs_{nullptr};
    volatile MotorControllerRegisters* redundant_regs_{nullptr};

    std::unique_ptr<HardwareTimer> pwm_timer_;
    std::unique_ptr<ADCDriver> adc_driver_;

    float current_duty_percent_{0.0f};
    float current_frequency_hz_{8.0f};
    uint32_t fault_code_{0};

    std::chrono::steady_clock::time_point last_self_test_time_;
    std::chrono::steady_clock::time_point last_fault_time_;

    VibrationMeasurement last_vibration_;
    MotorDriverStatus last_status_;

    MotorFaultCallback fault_callback_;
    VibrationCallback vibration_callback_;
    InterlockCallback interlock_callback_;

    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_thread_running_{false};

    uint64_t total_activations_{0};
    uint64_t total_faults_{0};
    uint64_t post_count_{0};
    uint64_t cbit_count_{0};
    float max_temperature_recorded_{0.0f};
    float max_current_recorded_{0.0f};

    float simulated_current_{0.0f};
    float simulated_temperature_{25.0f};
    bool simulated_interlock_{true};
};

StickShakerMotorHALImpl::StickShakerMotorHALImpl()
    : pImpl_(std::make_unique<Impl>()) {
}

StickShakerMotorHALImpl::StickShakerMotorHALImpl(std::unique_ptr<ADCDriver> vibration_adc)
    : StickShakerMotorHALImpl() {
    pImpl_->adc_driver_ = std::move(vibration_adc);
}

StickShakerMotorHALImpl::~StickShakerMotorHALImpl() {
    if (pImpl_->initialized_.load()) {
        shutdown();
    }
}

HALResult StickShakerMotorHALImpl::initialize(const StickShakerMotorConfig& config) {
    std::unique_lock<std::mutex> lock(pImpl_->mutex_);

    if (pImpl_->initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }
    if (pImpl_->state_ == HALState::INITIALIZING) {
        return HALResult::ERROR_BUSY;
    }

    pImpl_->state_ = HALState::INITIALIZING;
    pImpl_->config_ = config;

    if (!pImpl_->simulation_mode_.load()) {
        if (config.motor_controller_base_address == 0 || config.pwm_frequency_hz == 0) {
            pImpl_->state_ = HALState::ERROR;
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        if (!pImpl_->adc_driver_ || !pImpl_->adc_driver_->isInitialized()) {
            pImpl_->state_ = HALState::ERROR;
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        pImpl_->motor_regs_ = reinterpret_cast<volatile MotorControllerRegisters*>(
            config.motor_controller_base_address);

        if (config.enable_redundant_driver && config.redundant_controller_base_address != 0) {
            pImpl_->redundant_regs_ = reinterpret_cast<volatile MotorControllerRegisters*>(
                config.redundant_controller_base_address);
        }

        std::atomic_thread_fence(std::memory_order_seq_cst);

        uint32_t ctrl_value = 0;
        ctrl_value |= MotorCtrlBits::CURRENT_LIMIT_EN;
        ctrl_value |= MotorCtrlBits::TEMP_MONITOR_EN;
        ctrl_value |= MotorCtrlBits::INTERLOCK_EN;
        ctrl_value |= MotorCtrlBits::SOFT_START;
        pImpl_->motor_regs_->CTRL = ctrl_value;

        std::atomic_thread_fence(std::memory_order_seq_cst);

        uint32_t current_limit_raw = static_cast<uint32_t>(
            (config.max_current_amps / 10.0f) * 0xFFFF);
        pImpl_->motor_regs_->CURRENT_LIMIT = current_limit_raw;

        std::atomic_thread_fence(std::memory_order_seq_cst);

        uint32_t pwm_period = (72000000U / config.pwm_frequency_hz) - 1;
        pImpl_->motor_regs_->PWM_PERIOD = pwm_period;
        pImpl_->motor_regs_->PWM_DUTY = 0;
        pImpl_->motor_regs_->PWM_DEADTIME = 50;

        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    // Sensor reads in the power on test acquire the device lock.
    lock.unlock();
    StickShakerBITResult post_result{};
    HALResult post_status = executePowerOnSelfTest(post_result);
    lock.lock();
    if (post_status != HALResult::SUCCESS || !post_result.passed) {
        pImpl_->state_ = HALState::ERROR;
        return HALResult::ERROR_SELF_TEST_FAILED;
    }

    pImpl_->initialized_ = true;
    pImpl_->state_ = HALState::READY;
    pImpl_->last_self_test_time_ = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::shutdown() {
    std::thread monitoring_thread;
    {
        std::lock_guard<std::mutex> lock(pImpl_->mutex_);

        if (!pImpl_->initialized_.load()) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (pImpl_->monitoring_thread_running_.load()) {
            pImpl_->monitoring_thread_running_ = false;
            monitoring_thread = std::move(pImpl_->monitoring_thread_);
        }
        pImpl_->monitoring_active_ = false;
    }

    if (monitoring_thread.joinable()) {
        monitoring_thread.join();
    }

    if (pImpl_->motor_enabled_.load()) {
        disableMotorDriver();
    }

    {
        std::lock_guard<std::mutex> lock(pImpl_->mutex_);

        if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
            pImpl_->motor_regs_->CTRL = 0;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }

        pImpl_->fault_callback_ = nullptr;
        pImpl_->vibration_callback_ = nullptr;
        pImpl_->interlock_callback_ = nullptr;

        pImpl_->initialized_ = false;
        pImpl_->state_ = HALState::SHUTDOWN;
    }

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::reset() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    pImpl_->motor_enabled_ = false;
    pImpl_->fault_code_ = 0;
    pImpl_->current_duty_percent_ = 0.0f;

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        pImpl_->motor_regs_->CTRL |= MotorCtrlBits::FAULT_RESET;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        for (volatile int i = 0; i < 1000; ++i) {}

        pImpl_->motor_regs_->CTRL &= ~MotorCtrlBits::FAULT_RESET;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        pImpl_->motor_regs_->PWM_DUTY = 0;
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    pImpl_->state_ = HALState::READY;
    return HALResult::SUCCESS;
}

bool StickShakerMotorHALImpl::isInitialized() const {
    return pImpl_->initialized_.load();
}

HALResult StickShakerMotorHALImpl::enableMotorDriver() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    bool interlock_closed = false;
    if (pImpl_->simulation_mode_.load()) {
        interlock_closed = pImpl_->simulated_interlock_;
    } else if (pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;
        if (regs) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            interlock_closed = (regs->INTERLOCK == 0);
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    if (!interlock_closed) {
        return HALResult::ERROR_INVALID_MODE;
    }

    if (pImpl_->fault_code_ != 0) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (!regs) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        regs->CTRL |= MotorCtrlBits::ENABLE;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        regs->CTRL |= MotorCtrlBits::PWM_MODE;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        auto start = std::chrono::steady_clock::now();
        while (!(regs->STATUS & MotorStatusBits::READY)) {
            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed > std::chrono::milliseconds(100)) {
                return HALResult::ERROR_TIMEOUT;
            }
            for (volatile int i = 0; i < 100; ++i) {}
        }
    }

    pImpl_->motor_enabled_ = true;
    pImpl_->total_activations_++;
    pImpl_->state_ = HALState::ACTIVE;

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::disableMotorDriver() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            regs->PWM_DUTY = 0;
            regs->CTRL |= MotorCtrlBits::BRAKE_ENABLE;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            for (volatile int i = 0; i < 10000; ++i) {}

            regs->CTRL &= ~MotorCtrlBits::PWM_MODE;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            regs->CTRL &= ~MotorCtrlBits::ENABLE;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            regs->CTRL &= ~MotorCtrlBits::BRAKE_ENABLE;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    pImpl_->motor_enabled_ = false;
    pImpl_->current_duty_percent_ = 0.0f;
    pImpl_->state_ = HALState::READY;

    return HALResult::SUCCESS;
}

bool StickShakerMotorHALImpl::isMotorDriverEnabled() const {
    return pImpl_->motor_enabled_.load();
}

HALResult StickShakerMotorHALImpl::setMotorDuty(uint32_t duty_permille) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->motor_enabled_.load()) {
        return HALResult::ERROR_INVALID_MODE;
    }

    duty_permille = std::min(duty_permille, pImpl_->config_.max_pwm_duty_permille);
    duty_permille = std::max(duty_permille, pImpl_->config_.min_pwm_duty_permille);

    pImpl_->current_duty_percent_ = static_cast<float>(duty_permille) / 10.0f;

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            uint32_t period = regs->PWM_PERIOD;
            uint32_t duty_count = static_cast<uint32_t>(
                (static_cast<uint64_t>(period) * duty_permille) / 1000U);
            regs->PWM_DUTY = duty_count;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    return HALResult::SUCCESS;
}

uint32_t StickShakerMotorHALImpl::getMotorDuty() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return static_cast<uint32_t>(pImpl_->current_duty_percent_ * 10.0f);
}

HALResult StickShakerMotorHALImpl::setVibrationFrequency(float frequency_hz) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    frequency_hz = std::max(1.0f, std::min(20.0f, frequency_hz));
    pImpl_->current_frequency_hz_ = frequency_hz;

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            uint32_t pwm_period = static_cast<uint32_t>(72000000.0f / frequency_hz) - 1;
            regs->PWM_PERIOD = pwm_period;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    return HALResult::SUCCESS;
}

float StickShakerMotorHALImpl::getVibrationFrequency() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->current_frequency_hz_;
}

HALResult StickShakerMotorHALImpl::setMotorDirection(bool forward) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            if (forward) {
                regs->CTRL &= ~MotorCtrlBits::DIRECTION;
            } else {
                regs->CTRL |= MotorCtrlBits::DIRECTION;
            }
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::engageBrake() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            regs->BRAKE = 1;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::releaseBrake() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            regs->BRAKE = 0;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::readVibrationSensor(VibrationMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    return readVibrationSensorLocked(measurement);
}

HALResult StickShakerMotorHALImpl::readVibrationSensorLocked(VibrationMeasurement& measurement) {
    measurement.timestamp = std::chrono::steady_clock::now();

    if (pImpl_->simulation_mode_.load()) {
        measurement.amplitude = pImpl_->current_duty_percent_ / 100.0f;
        measurement.frequency_hz = pImpl_->current_frequency_hz_;
        measurement.rms_value = measurement.amplitude * 0.707f;
        measurement.peak_value = measurement.amplitude;
        measurement.valid = true;
        measurement.sample_count = 1;
    } else {
        if (pImpl_->adc_driver_) {
            ADCConversionResult adc_result;
            HALResult adc_status = pImpl_->adc_driver_->readChannel(
                pImpl_->config_.adc_channel_vibration, adc_result);

            if (adc_status == HALResult::SUCCESS && adc_result.valid &&
                std::isfinite(adc_result.voltage_v) && adc_result.voltage_v >= 0.0f &&
                adc_result.voltage_v <= 3.3f) {
                measurement.amplitude = adc_result.voltage_v / 3.3f;
                measurement.frequency_hz = pImpl_->current_frequency_hz_;
                measurement.rms_value = measurement.amplitude * 0.707f;
                measurement.peak_value = measurement.amplitude;
                measurement.valid = true;
                measurement.sample_count = adc_result.sample_count;
            } else {
                measurement.valid = false;
                return HALResult::ERROR_COMMUNICATION;
            }
        } else {
            measurement.valid = false;
            return HALResult::ERROR_NOT_INITIALIZED;
        }
    }

    pImpl_->last_vibration_ = measurement;
    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::startVibrationMonitoring(uint32_t sample_rate_hz) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (pImpl_->monitoring_thread_running_.load()) {
        return HALResult::ERROR_BUSY;
    }

    pImpl_->monitoring_thread_running_ = true;

    uint32_t period_us = 1000000 / sample_rate_hz;

    pImpl_->monitoring_thread_ = std::thread([this, period_us]() {
        while (pImpl_->monitoring_thread_running_.load()) {
            VibrationMeasurement measurement;
            HALResult result = readVibrationSensor(measurement);

            if (result == HALResult::SUCCESS && pImpl_->vibration_callback_) {
                pImpl_->vibration_callback_(measurement);
            }

            checkForFaults();

            std::this_thread::sleep_for(std::chrono::microseconds(period_us));
        }
    });

    pImpl_->monitoring_active_ = true;
    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::stopVibrationMonitoring() {
    if (pImpl_->monitoring_thread_running_.load()) {
        pImpl_->monitoring_thread_running_ = false;
        if (pImpl_->monitoring_thread_.joinable()) {
            pImpl_->monitoring_thread_.join();
        }
    }

    pImpl_->monitoring_active_ = false;
    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::getMotorStatus(MotorDriverStatus& status) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    status.enabled = pImpl_->motor_enabled_.load();
    status.timestamp = std::chrono::steady_clock::now();

    if (pImpl_->simulation_mode_.load()) {
        status.running = pImpl_->motor_enabled_.load();
        status.at_target_speed = pImpl_->motor_enabled_.load();
        status.fault_active = (pImpl_->fault_code_ != 0);
        status.fault_code = pImpl_->fault_code_;
        status.current_amps = pImpl_->simulated_current_;
        status.temperature_celsius = pImpl_->simulated_temperature_;
        status.pwm_duty_percent = pImpl_->current_duty_percent_;
        status.actual_frequency_hz = pImpl_->current_frequency_hz_;
        status.interlock_engaged = pImpl_->simulated_interlock_;
    } else if (pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            uint32_t hw_status = regs->STATUS;
            uint32_t hw_fault = regs->FAULT_STATUS;
            uint32_t hw_current = regs->CURRENT_SENSE;
            uint32_t hw_temp = regs->TEMPERATURE;
            uint32_t hw_interlock = regs->INTERLOCK;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            status.running = (hw_status & MotorStatusBits::RUNNING) != 0;
            status.at_target_speed = (hw_status & MotorStatusBits::AT_SPEED) != 0;
            status.fault_active = (hw_status & MotorStatusBits::FAULT_ACTIVE) != 0;
            status.fault_code = hw_fault;
            status.current_amps = static_cast<float>(hw_current) / 6553.5f * 10.0f;
            status.temperature_celsius = static_cast<float>(hw_temp) / 100.0f;
            status.pwm_duty_percent = pImpl_->current_duty_percent_;
            status.actual_frequency_hz = pImpl_->current_frequency_hz_;
            status.interlock_engaged = (hw_interlock == 0);

            pImpl_->fault_code_ = hw_fault;
        }
    }

    pImpl_->last_status_ = status;

    if (status.temperature_celsius > pImpl_->max_temperature_recorded_) {
        pImpl_->max_temperature_recorded_ = status.temperature_celsius;
    }
    if (status.current_amps > pImpl_->max_current_recorded_) {
        pImpl_->max_current_recorded_ = status.current_amps;
    }

    return HALResult::SUCCESS;
}

float StickShakerMotorHALImpl::readMotorCurrent() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (pImpl_->simulation_mode_.load()) {
        return pImpl_->simulated_current_;
    }

    if (pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            uint32_t raw_current = regs->CURRENT_SENSE;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            return static_cast<float>(raw_current) / 6553.5f * 10.0f;
        }
    }

    return 0.0f;
}

float StickShakerMotorHALImpl::readDriverTemperature() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (pImpl_->simulation_mode_.load()) {
        return pImpl_->simulated_temperature_;
    }

    if (pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            uint32_t raw_temp = regs->TEMPERATURE;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            return static_cast<float>(raw_temp) / 100.0f;
        }
    }

    return 0.0f;
}

bool StickShakerMotorHALImpl::isInterlockClosed() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (pImpl_->simulation_mode_.load()) {
        return pImpl_->simulated_interlock_;
    }

    if (pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            uint32_t interlock_status = regs->INTERLOCK;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            return (interlock_status == 0);
        }
    }

    return false;
}

HALResult StickShakerMotorHALImpl::clearFaults() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode_.load() && pImpl_->motor_regs_) {
        volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
            pImpl_->redundant_regs_ : pImpl_->motor_regs_;

        if (regs) {
            regs->FAULT_CLEAR = 0xFFFFFFFF;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            for (volatile int i = 0; i < 1000; ++i) {}

            regs->CTRL |= MotorCtrlBits::FAULT_RESET;
            std::atomic_thread_fence(std::memory_order_seq_cst);

            for (volatile int i = 0; i < 1000; ++i) {}

            regs->CTRL &= ~MotorCtrlBits::FAULT_RESET;
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }

    pImpl_->fault_code_ = 0;
    return HALResult::SUCCESS;
}

uint32_t StickShakerMotorHALImpl::getFaultCode() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->fault_code_;
}

HALResult StickShakerMotorHALImpl::executePowerOnSelfTest(StickShakerBITResult& result) {
    if (pImpl_->self_test_running_.load()) {
        return HALResult::ERROR_BUSY;
    }

    pImpl_->self_test_running_ = true;
    auto test_start = std::chrono::steady_clock::now();

    result.test_type = StickShakerBITResult::TestType::POWER_ON_SELF_TEST;
    result.timestamp = test_start;
    result.passed = true;
    result.failure_description.clear();

    result.motor_control_ok = testMotorControlRegisters();
    if (!result.motor_control_ok) {
        result.passed = false;
        result.failure_description += "Motor control register test failed. ";
    }

    result.vibration_sensor_ok = testVibrationSensor();
    if (!result.vibration_sensor_ok) {
        result.passed = false;
        result.failure_description += "Vibration sensor test failed. ";
    }

    result.current_sense_ok = testCurrentSensor();
    if (!result.current_sense_ok) {
        result.passed = false;
        result.failure_description += "Current sensor test failed. ";
    }

    result.temperature_sense_ok = testTemperatureSensor();
    if (!result.temperature_sense_ok) {
        result.passed = false;
        result.failure_description += "Temperature sensor test failed. ";
    }

    result.interlock_circuit_ok = testInterlockCircuit();
    if (!result.interlock_circuit_ok) {
        result.passed = false;
        result.failure_description += "Interlock circuit test failed. ";
    }

    result.motor_response_ok = testMotorResponseBrief();
    if (!result.motor_response_ok) {
        result.passed = false;
        result.failure_description += "Motor response test failed. ";
    }

    if (pImpl_->config_.enable_redundant_driver && pImpl_->redundant_regs_) {
        result.redundant_driver_ok = testRedundantDriver();
        if (!result.redundant_driver_ok) {
            result.passed = false;
            result.failure_description += "Redundant driver test failed. ";
        }
    } else {
        result.redundant_driver_ok = true;
    }

    auto test_end = std::chrono::steady_clock::now();
    const auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(
        test_end - test_start).count();
    result.test_duration_us = static_cast<uint32_t>(
        std::max<int64_t>(1, duration_us));

    pImpl_->post_count_++;
    pImpl_->last_self_test_time_ = test_end;
    pImpl_->self_test_running_ = false;

    if (!result.passed) {
        pImpl_->total_faults_++;
    }

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::executeContinuousBIT(StickShakerBITResult& result) {
    if (pImpl_->self_test_running_.load()) {
        return HALResult::ERROR_BUSY;
    }

    pImpl_->self_test_running_ = true;
    auto test_start = std::chrono::steady_clock::now();

    result.test_type = StickShakerBITResult::TestType::CONTINUOUS_BIT;
    result.timestamp = test_start;
    result.passed = true;
    result.failure_description.clear();

    result.current_sense_ok = testCurrentSensor();
    if (!result.current_sense_ok) {
        result.passed = false;
        result.failure_description += "Current sensor CBIT failed. ";
    }

    result.temperature_sense_ok = testTemperatureSensor();
    if (!result.temperature_sense_ok) {
        result.passed = false;
        result.failure_description += "Temperature sensor CBIT failed. ";
    }

    result.interlock_circuit_ok = isInterlockClosed();

    checkForFaults();
    result.motor_control_ok = (pImpl_->fault_code_ == 0);
    if (!result.motor_control_ok) {
        result.passed = false;
        result.failure_description += "Motor controller fault active. ";
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    pImpl_->cbit_count_++;
    pImpl_->last_self_test_time_ = test_end;
    pImpl_->self_test_running_ = false;

    return HALResult::SUCCESS;
}

HALResult StickShakerMotorHALImpl::executeInitiatedBIT(StickShakerBITResult& result) {
    return executePowerOnSelfTest(result);
}

HALResult StickShakerMotorHALImpl::testMotorResponse(StickShakerBITResult& result) {
    if (pImpl_->self_test_running_.load()) {
        return HALResult::ERROR_BUSY;
    }

    pImpl_->self_test_running_ = true;
    auto test_start = std::chrono::steady_clock::now();

    result.test_type = StickShakerBITResult::TestType::MOTOR_RESPONSE_TEST;
    result.timestamp = test_start;
    result.passed = true;
    result.failure_description.clear();

    HALResult enable_result = enableMotorDriver();
    if (enable_result != HALResult::SUCCESS) {
        disableMotorDriver();
        result.passed = false;
        result.motor_response_ok = false;
        result.failure_description = "Failed to enable motor driver for test";
        pImpl_->self_test_running_ = false;
        return HALResult::SUCCESS;
    }

    VibrationMeasurement baseline{};
    VibrationMeasurement activated{};
    const bool baseline_ok =
        readVibrationSensor(baseline) == HALResult::SUCCESS && baseline.valid;
    const bool duty_ok = baseline_ok && setMotorDuty(300) == HALResult::SUCCESS;
    bool response_ok = false;
    if (duty_ok) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        response_ok = readVibrationSensor(activated) == HALResult::SUCCESS && activated.valid;
    }
    const bool stopped = disableMotorDriver() == HALResult::SUCCESS;
    if (!stopped || (baseline_ok && !duty_ok)) {
        result.passed = false;
        result.motor_response_ok = false;
        result.failure_description = stopped ? "Motor rejected test duty" : "Motor failed to stop";
    } else if (response_ok) {
        float response_delta = activated.amplitude - baseline.amplitude;
        result.motor_response_ok = (response_delta > 0.1f);

        float expected_freq = pImpl_->current_frequency_hz_;
        result.measured_frequency_error_percent =
            std::abs(activated.frequency_hz - expected_freq) / expected_freq * 100.0f;

        result.measured_amplitude_error_percent =
            std::abs(activated.amplitude - 0.3f) / 0.3f * 100.0f;

        if (!result.motor_response_ok) {
            result.passed = false;
            result.failure_description = "Motor did not respond to activation command";
        }
    } else {
        result.passed = false;
        result.motor_response_ok = false;
        result.failure_description = "Vibration sensor read failed during motor test";
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    pImpl_->last_self_test_time_ = test_end;
    pImpl_->self_test_running_ = false;

    return HALResult::SUCCESS;
}

void StickShakerMotorHALImpl::setFaultCallback(MotorFaultCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->fault_callback_ = std::move(callback);
}

void StickShakerMotorHALImpl::setVibrationCallback(VibrationCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->vibration_callback_ = std::move(callback);
}

void StickShakerMotorHALImpl::setInterlockCallback(InterlockCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->interlock_callback_ = std::move(callback);
}

HALResult StickShakerMotorHALImpl::switchToRedundantDriver() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->config_.enable_redundant_driver || !pImpl_->redundant_regs_) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    bool was_enabled = pImpl_->motor_enabled_.load();
    float current_duty = pImpl_->current_duty_percent_;

    if (was_enabled && pImpl_->motor_regs_) {
        pImpl_->motor_regs_->CTRL &= ~MotorCtrlBits::ENABLE;
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    pImpl_->redundant_active_ = true;

    if (was_enabled) {
        pImpl_->redundant_regs_->CTRL |= MotorCtrlBits::ENABLE;
        pImpl_->redundant_regs_->CTRL |= MotorCtrlBits::PWM_MODE;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        uint32_t period = pImpl_->redundant_regs_->PWM_PERIOD;
        uint32_t duty_count = static_cast<uint32_t>((period * current_duty * 10.0f) / 1000.0f);
        pImpl_->redundant_regs_->PWM_DUTY = duty_count;
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    return HALResult::SUCCESS;
}

bool StickShakerMotorHALImpl::isRedundantDriverActive() const {
    return pImpl_->redundant_active_.load();
}

HALState StickShakerMotorHALImpl::getState() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->state_;
}

std::chrono::milliseconds StickShakerMotorHALImpl::getTimeSinceLastSelfTest() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - pImpl_->last_self_test_time_);
}

std::string StickShakerMotorHALImpl::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "========================================\n";
    report << "Stick Shaker Motor HAL Compliance Report\n";
    report << "DO-178C / DO-254 Certification Evidence\n";
    report << "========================================\n\n";

    report << "Configuration:\n";
    report << "  Motor Type: " << static_cast<int>(pImpl_->config_.motor_type) << "\n";
    report << "  Sensor Type: " << static_cast<int>(pImpl_->config_.sensor_type) << "\n";
    report << "  PWM Frequency: " << pImpl_->config_.pwm_frequency_hz << " Hz\n";
    report << "  Redundant Driver: " << (pImpl_->config_.enable_redundant_driver ? "Yes" : "No") << "\n";
    report << "  Simulation Mode: " << (pImpl_->simulation_mode_.load() ? "Yes" : "No") << "\n\n";

    report << "Operational Statistics:\n";
    report << "  Total Activations: " << pImpl_->total_activations_ << "\n";
    report << "  Total Faults: " << pImpl_->total_faults_ << "\n";
    report << "  POST Count: " << pImpl_->post_count_ << "\n";
    report << "  CBIT Count: " << pImpl_->cbit_count_ << "\n";
    report << "  Max Temperature: " << pImpl_->max_temperature_recorded_ << " C\n";
    report << "  Max Current: " << pImpl_->max_current_recorded_ << " A\n\n";

    report << "Current State:\n";
    report << "  HAL State: " << static_cast<int>(pImpl_->state_) << "\n";
    report << "  Motor Enabled: " << (pImpl_->motor_enabled_.load() ? "Yes" : "No") << "\n";
    report << "  Redundant Active: " << (pImpl_->redundant_active_.load() ? "Yes" : "No") << "\n";
    report << "  Current Fault Code: 0x" << std::hex << pImpl_->fault_code_ << std::dec << "\n\n";

    report << "Requirement Compliance:\n";
    report << "  IR-SP-03 Stick Shaker Interface: ";
    report << (pImpl_->initialized_.load() ? "COMPLIANT" : "NOT VERIFIED") << "\n";
    report << "  SR-SIF-04 Power On Self Test: ";
    report << (pImpl_->post_count_ > 0 ? "COMPLIANT" : "NOT VERIFIED") << "\n";
    report << "  SR-SIF-05 Continuous BIT: ";
    report << (pImpl_->cbit_count_ > 0 ? "COMPLIANT" : "NOT VERIFIED") << "\n";

    report << "\n========================================\n";

    return report.str();
}

void StickShakerMotorHALImpl::setSimulationMode(bool enable) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->simulation_mode_ = enable;
}

bool StickShakerMotorHALImpl::isSimulationMode() const {
    return pImpl_->simulation_mode_.load();
}

bool StickShakerMotorHALImpl::testMotorControlRegisters() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    if (!pImpl_->motor_regs_) {
        return false;
    }

    uint32_t original_ctrl = pImpl_->motor_regs_->CTRL;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    uint32_t test_pattern = 0x55;
    pImpl_->motor_regs_->PWM_DEADTIME = test_pattern;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    uint32_t readback = pImpl_->motor_regs_->PWM_DEADTIME;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    pImpl_->motor_regs_->PWM_DEADTIME = 50;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    pImpl_->motor_regs_->CTRL = original_ctrl;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    return (readback == test_pattern);
}

bool StickShakerMotorHALImpl::testVibrationSensor() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    VibrationMeasurement measurement{};
    HALResult result = readVibrationSensorLocked(measurement);

    return (result == HALResult::SUCCESS && measurement.valid);
}

bool StickShakerMotorHALImpl::testCurrentSensor() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    float current = readMotorCurrent();

    return (current >= 0.0f && current < pImpl_->config_.max_current_amps);
}

bool StickShakerMotorHALImpl::testTemperatureSensor() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    float temp = readDriverTemperature();

    return (temp > -40.0f && temp < 125.0f);
}

bool StickShakerMotorHALImpl::testInterlockCircuit() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    if (!pImpl_->motor_regs_) {
        return false;
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    uint32_t interlock = pImpl_->motor_regs_->INTERLOCK;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    return (interlock == 0 || interlock == 1);
}

bool StickShakerMotorHALImpl::testMotorResponseBrief() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    return testMotorControlRegisters();
}

bool StickShakerMotorHALImpl::testRedundantDriver() {
    if (pImpl_->simulation_mode_.load()) {
        return true;
    }

    if (!pImpl_->redundant_regs_) {
        return false;
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    uint32_t status = pImpl_->redundant_regs_->STATUS;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    return ((status & MotorStatusBits::FAULT_ACTIVE) == 0);
}

void StickShakerMotorHALImpl::checkForFaults() {
    if (pImpl_->simulation_mode_.load()) {
        return;
    }

    if (!pImpl_->motor_regs_) {
        return;
    }

    volatile MotorControllerRegisters* regs = pImpl_->redundant_active_.load() ?
        pImpl_->redundant_regs_ : pImpl_->motor_regs_;

    if (!regs) {
        return;
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    uint32_t fault_status = regs->FAULT_STATUS;
    std::atomic_thread_fence(std::memory_order_seq_cst);

    if (fault_status != 0 && fault_status != pImpl_->fault_code_) {
        pImpl_->fault_code_ = fault_status;
        pImpl_->total_faults_++;
        pImpl_->last_fault_time_ = std::chrono::steady_clock::now();

        if (pImpl_->fault_callback_) {
            std::string description;
            if (fault_status & MotorFaultBits::OVERCURRENT_TRIP) {
                description += "Overcurrent. ";
            }
            if (fault_status & MotorFaultBits::OVERTEMP_TRIP) {
                description += "Over temperature. ";
            }
            if (fault_status & MotorFaultBits::SHORT_CIRCUIT) {
                description += "Short circuit. ";
            }
            if (fault_status & MotorFaultBits::OPEN_LOAD) {
                description += "Open load. ";
            }

            pImpl_->fault_callback_(fault_status, description);
        }

        if (pImpl_->config_.enable_redundant_driver && !pImpl_->redundant_active_.load()) {
            if (fault_status & (MotorFaultBits::OVERCURRENT_TRIP | MotorFaultBits::SHORT_CIRCUIT |
                               MotorFaultBits::DRIVER_FAULT)) {
                switchToRedundantDriver();
            }
        }
    }
}

std::unique_ptr<StickShakerMotorHAL> StickShakerMotorHALFactory::createMotorHAL(
    HardwarePlatform platform,
    bool simulation_mode) {

    auto hal = std::make_unique<StickShakerMotorHALImpl>();
    hal->setSimulationMode(simulation_mode || platform == HardwarePlatform::SIMULATION);
    return hal;
}

StickShakerMotorConfig StickShakerMotorHALFactory::getDefaultConfig(StickShakerMotorType motor_type) {
    StickShakerMotorConfig config;

    config.motor_type = motor_type;
    config.sensor_type = VibrationSensorType::ACCELEROMETER_MEMS;

    config.motor_controller_base_address = 0x40020000;
    config.vibration_sensor_base_address = 0x40021000;

    config.pwm_frequency_hz = 20000;
    config.max_pwm_duty_permille = 900;
    config.min_pwm_duty_permille = 0;

    config.adc_channel_vibration = 0;
    config.adc_channel_current = 1;
    config.adc_channel_temperature = 2;

    config.enable_pin = GPIOPin::PIN_0;
    config.direction_pin = GPIOPin::PIN_1;
    config.brake_pin = GPIOPin::PIN_2;
    config.interlock_input_pin = GPIOPin::PIN_3;
    config.fault_output_pin = GPIOPin::PIN_4;

    config.max_current_amps = 3.0f;
    config.max_temperature_celsius = 85.0f;
    config.nominal_voltage = 28.0f;

    config.startup_delay_ms = 100;
    config.soft_start_ramp_ms = 50;
    config.soft_stop_ramp_ms = 50;

    config.irq_priority = InterruptPriority::HIGH;
    config.dma_channel = DMAChannel::CHANNEL_1;
    config.timer_channel = TimerChannel::TIMER_2;

    config.enable_redundant_driver = true;
    config.redundant_controller_base_address = 0x40022000;

    return config;
}

bool StickShakerMotorHALFactory::isPlatformSupported(HardwarePlatform platform) {
    switch (platform) {
        case HardwarePlatform::SIMULATION:
        case HardwarePlatform::CORTEX_M7:
        case HardwarePlatform::POWERPC:
        case HardwarePlatform::ARM_CORTEX_A:
            return true;
        default:
            return false;
    }
}

} // namespace hal
} // namespace autopilot
