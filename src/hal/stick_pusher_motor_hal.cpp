#include "../../include/hal/stick_pusher_motor_hal.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

namespace autopilot {
namespace hal {

struct StickPusherMotorHALImpl::Impl {
    StickPusherMotorConfig config{};
    mutable std::mutex mutex;

    std::atomic<bool> initialized{false};
    std::atomic<bool> actuator_enabled{false};
    std::atomic<bool> simulation_mode{false};
    std::atomic<bool> redundant_active{false};
    std::atomic<bool> self_test_running{false};

    HALState state{HALState::UNINITIALIZED};
    volatile StickPusherControllerRegisters* controller_registers{nullptr};
    volatile StickPusherControllerRegisters* redundant_registers{nullptr};

    float force_command{0.0F};
    float damping_coefficient{0.15F};
    float centering_force{0.2F};
    float breakout_force{0.1F};
    float stall_warning_force_increase{1.5F};
    float buffet_amplitude{0.0F};
    float buffet_frequency_hz{5.0F};
    uint32_t fault_code{0};
    bool last_override{false};

    StickPusherFeedback last_feedback{};
    std::chrono::steady_clock::time_point last_position_sample{
        std::chrono::steady_clock::now()};
    std::chrono::steady_clock::time_point last_self_test{};

    StickPusherFaultCallback fault_callback;
    StickPusherOverrideCallback override_callback;

    uint64_t activation_count{0};
    uint64_t fault_count{0};
    uint64_t post_count{0};
    uint64_t cbit_count{0};
    float maximum_temperature_recorded{0.0F};
    float maximum_current_recorded{0.0F};
};

namespace {

uint32_t scaledValue(float value, float scale, uint32_t maximum) {
    if (!std::isfinite(value) || value <= 0.0F) {
        return 0U;
    }

    const float scaled = value * scale;
    if (scaled >= static_cast<float>(maximum)) {
        return maximum;
    }

    return static_cast<uint32_t>(scaled);
}

std::string describeFaults(uint32_t fault_code) {
    std::string description;

    if ((fault_code & StickPusherFaultBits::OVERCURRENT) != 0U) {
        description += "Overcurrent. ";
    }
    if ((fault_code & StickPusherFaultBits::OVERTEMPERATURE) != 0U) {
        description += "Over temperature. ";
    }
    if ((fault_code & StickPusherFaultBits::POSITION_SENSOR) != 0U) {
        description += "Position sensor fault. ";
    }
    if ((fault_code & StickPusherFaultBits::FORCE_SENSOR) != 0U) {
        description += "Force sensor fault. ";
    }
    if ((fault_code & StickPusherFaultBits::PILOT_FORCE_SENSOR) != 0U) {
        description += "Pilot force sensor fault. ";
    }
    if ((fault_code & StickPusherFaultBits::ACTUATOR_JAM) != 0U) {
        description += "Actuator jam. ";
    }
    if ((fault_code & StickPusherFaultBits::INTERLOCK) != 0U) {
        description += "Safety interlock fault. ";
    }
    if ((fault_code & StickPusherFaultBits::COMMUNICATION) != 0U) {
        description += "Communication fault. ";
    }
    if ((fault_code & StickPusherFaultBits::UNDERVOLTAGE) != 0U) {
        description += "Undervoltage. ";
    }
    if ((fault_code & StickPusherFaultBits::DRIVER) != 0U) {
        description += "Driver fault. ";
    }
    if ((fault_code & StickPusherFaultBits::WATCHDOG) != 0U) {
        description += "Watchdog fault. ";
    }

    if (description.empty()) {
        description = "Unspecified stick pusher hardware fault.";
    }

    return description;
}

} // namespace

StickPusherMotorHALImpl::StickPusherMotorHALImpl()
    : pImpl_(std::make_unique<Impl>()) {
}

StickPusherMotorHALImpl::~StickPusherMotorHALImpl() {
    if (pImpl_->initialized.load()) {
        shutdown();
    }
}

bool StickPusherMotorHALImpl::validateConfig(
    const StickPusherMotorConfig& config) const {
    return config.command_resolution > 0U &&
           config.command_resolution <= 65535U &&
           std::isfinite(config.maximum_force) &&
           config.maximum_force > 0.0F &&
           config.maximum_force <= 1.0F &&
           std::isfinite(config.minimum_position_deg) &&
           std::isfinite(config.maximum_position_deg) &&
           config.minimum_position_deg < config.maximum_position_deg &&
           std::isfinite(config.maximum_current_amps) &&
           config.maximum_current_amps > 0.0F &&
           std::isfinite(config.maximum_temperature_celsius) &&
           config.maximum_temperature_celsius > 0.0F &&
           config.command_timeout_ms > 0U &&
           config.continuous_bit_period_ms > 0U;
}

HALResult StickPusherMotorHALImpl::initialize(
    const StickPusherMotorConfig& config) {
    {
        std::lock_guard<std::mutex> lock(pImpl_->mutex);

        if (pImpl_->initialized.load()) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        if (!validateConfig(config)) {
            pImpl_->state = HALState::ERROR;
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (!pImpl_->simulation_mode.load() && config.controller_base_address == 0U) {
            pImpl_->state = HALState::ERROR;
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (!pImpl_->simulation_mode.load() && config.enable_redundant_channel &&
            config.redundant_controller_base_address == 0U) {
            pImpl_->state = HALState::ERROR;
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        pImpl_->state = HALState::INITIALIZING;
        pImpl_->config = config;
        pImpl_->fault_code = 0U;
        pImpl_->force_command = 0.0F;
        pImpl_->actuator_enabled = false;
        pImpl_->redundant_active = false;
        pImpl_->controller_registers = nullptr;
        pImpl_->redundant_registers = nullptr;
        pImpl_->last_override = false;
        pImpl_->last_position_sample = std::chrono::steady_clock::now();
        pImpl_->last_self_test = {};
        pImpl_->last_feedback = {};

        if (!pImpl_->simulation_mode.load()) {
            pImpl_->controller_registers =
                reinterpret_cast<volatile StickPusherControllerRegisters*>(
                    config.controller_base_address);

            if (config.enable_redundant_channel) {
                pImpl_->redundant_registers =
                    reinterpret_cast<volatile StickPusherControllerRegisters*>(
                        config.redundant_controller_base_address);
            }

            if (pImpl_->controller_registers == nullptr ||
                (config.enable_redundant_channel &&
                 pImpl_->redundant_registers == nullptr)) {
                pImpl_->state = HALState::ERROR;
                return HALResult::ERROR_HARDWARE_FAULT;
            }

            auto configure_registers = [&](volatile StickPusherControllerRegisters* regs) {
                if (regs == nullptr) {
                    return;
                }
                regs->CTRL =
                    StickPusherControlBits::CURRENT_LIMIT_ENABLE |
                    StickPusherControlBits::TEMPERATURE_MONITOR_ENABLE |
                    StickPusherControlBits::INTERLOCK_ENABLE |
                    StickPusherControlBits::SOFT_START_ENABLE |
                    StickPusherControlBits::WATCHDOG_ENABLE;
                regs->FORCE_LIMIT =
                    scaledValue(config.maximum_force,
                                static_cast<float>(config.command_resolution),
                                config.command_resolution);
                regs->POSITION_LIMIT =
                    scaledValue(std::max(std::abs(config.minimum_position_deg),
                                         std::abs(config.maximum_position_deg)),
                                100.0F,
                                std::numeric_limits<uint32_t>::max());
                regs->FORCE_COMMAND = 0U;
                regs->POSITION_COMMAND = 0U;
                regs->FAULT_CLEAR = 0xFFFFFFFFU;
            };

            configure_registers(pImpl_->controller_registers);
            configure_registers(pImpl_->redundant_registers);
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }

        pImpl_->initialized = true;
        pImpl_->state = HALState::READY;
    }

    StickPusherBITResult post_result;
    const HALResult post_status = executePowerOnSelfTest(post_result);
    if (post_status != HALResult::SUCCESS || !post_result.passed) {
        std::lock_guard<std::mutex> lock(pImpl_->mutex);
        writeZeroOutputLocked();
        pImpl_->initialized = false;
        pImpl_->state = HALState::ERROR;
        return HALResult::ERROR_SELF_TEST_FAILED;
    }

    return HALResult::SUCCESS;
}

HALResult StickPusherMotorHALImpl::shutdown() {
    {
        std::lock_guard<std::mutex> lock(pImpl_->mutex);

        if (!pImpl_->initialized.load()) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        writeZeroOutputLocked();
        pImpl_->fault_callback = nullptr;
        pImpl_->override_callback = nullptr;
        pImpl_->initialized = false;
        pImpl_->actuator_enabled = false;
        pImpl_->redundant_active = false;
        pImpl_->controller_registers = nullptr;
        pImpl_->redundant_registers = nullptr;
        pImpl_->state = HALState::SHUTDOWN;
    }

    return HALResult::SUCCESS;
}

HALResult StickPusherMotorHALImpl::reset() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    writeZeroOutputLocked();
    pImpl_->fault_code = 0U;
    pImpl_->actuator_enabled = false;
    pImpl_->state = HALState::READY;
    return HALResult::SUCCESS;
}

bool StickPusherMotorHALImpl::isInitialized() const {
    return pImpl_->initialized.load();
}

void StickPusherMotorHALImpl::writeZeroOutputLocked() {
    pImpl_->force_command = 0.0F;

    if (!pImpl_->simulation_mode.load()) {
        auto clear_registers = [](volatile StickPusherControllerRegisters* regs) {
            if (regs == nullptr) {
                return;
            }
            regs->FORCE_COMMAND = 0U;
            regs->POSITION_COMMAND = 0U;
            regs->CTRL &= ~StickPusherControlBits::FORCE_MODE;
            regs->CTRL &= ~StickPusherControlBits::POSITION_MODE;
            regs->CTRL &= ~StickPusherControlBits::ENABLE;
        };

        clear_registers(pImpl_->controller_registers);
        if (pImpl_->redundant_registers != pImpl_->controller_registers) {
            clear_registers(pImpl_->redundant_registers);
        }
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }
}

HALResult StickPusherMotorHALImpl::enableActuator() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    bool interlock_closed = false;
    if (pImpl_->simulation_mode.load()) {
        interlock_closed = true;
    } else {
        volatile StickPusherControllerRegisters* interlock_regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (interlock_regs != nullptr) {
            std::atomic_thread_fence(std::memory_order_seq_cst);
            interlock_closed = (interlock_regs->INTERLOCK == 0U) &&
                               ((interlock_regs->STATUS &
                                 StickPusherStatusBits::INTERLOCK_OPEN) == 0U);
            std::atomic_thread_fence(std::memory_order_seq_cst);
        }
    }
    if (!interlock_closed) {
        return HALResult::ERROR_INVALID_MODE;
    }

    if (pImpl_->fault_code != 0U) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!pImpl_->simulation_mode.load()) {
        volatile StickPusherControllerRegisters* regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (regs == nullptr) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        regs->CTRL |= StickPusherControlBits::ENABLE |
                      StickPusherControlBits::FORCE_MODE;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        const auto start = std::chrono::steady_clock::now();
        while ((regs->STATUS & StickPusherStatusBits::READY) == 0U) {
            if (std::chrono::steady_clock::now() - start >=
                std::chrono::milliseconds(pImpl_->config.command_timeout_ms)) {
                regs->CTRL &= ~StickPusherControlBits::ENABLE;
                std::atomic_thread_fence(std::memory_order_seq_cst);
                return HALResult::ERROR_TIMEOUT;
            }
            std::this_thread::yield();
        }
    }

    pImpl_->actuator_enabled = true;
    pImpl_->activation_count++;
    pImpl_->state = HALState::ACTIVE;
    return HALResult::SUCCESS;
}

HALResult StickPusherMotorHALImpl::disableActuator() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    writeZeroOutputLocked();
    pImpl_->actuator_enabled = false;
    pImpl_->state = HALState::READY;
    return HALResult::SUCCESS;
}

bool StickPusherMotorHALImpl::isActuatorEnabled() const {
    return pImpl_->actuator_enabled.load();
}

HALResult StickPusherMotorHALImpl::setForceCommand(float force_normalized) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->actuator_enabled.load()) {
        return HALResult::ERROR_INVALID_MODE;
    }

    if (!std::isfinite(force_normalized)) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    force_normalized = std::max(0.0F,
                                std::min(pImpl_->config.maximum_force,
                                         force_normalized));
    pImpl_->force_command = force_normalized;

    if (!pImpl_->simulation_mode.load()) {
        volatile StickPusherControllerRegisters* regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (regs == nullptr) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        regs->FORCE_COMMAND = scaledValue(
            force_normalized,
            static_cast<float>(pImpl_->config.command_resolution),
            pImpl_->config.command_resolution);
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    return HALResult::SUCCESS;
}

float StickPusherMotorHALImpl::getForceCommand() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    return pImpl_->force_command;
}

HALResult StickPusherMotorHALImpl::configureForceFeedback(
    float damping_coefficient,
    float centering_force,
    float breakout_force,
    float stall_warning_force_increase,
    float buffet_amplitude,
    float buffet_frequency_hz) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!std::isfinite(damping_coefficient) ||
        !std::isfinite(centering_force) ||
        !std::isfinite(breakout_force) ||
        !std::isfinite(stall_warning_force_increase) ||
        !std::isfinite(buffet_amplitude) ||
        !std::isfinite(buffet_frequency_hz)) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    pImpl_->damping_coefficient = std::max(0.0F, std::min(1.0F, damping_coefficient));
    pImpl_->centering_force = std::max(0.0F, std::min(1.0F, centering_force));
    pImpl_->breakout_force = std::max(0.0F, std::min(1.0F, breakout_force));
    pImpl_->stall_warning_force_increase =
        std::max(0.0F, std::min(2.0F, stall_warning_force_increase));
    pImpl_->buffet_amplitude = std::max(0.0F, std::min(1.0F, buffet_amplitude));
    pImpl_->buffet_frequency_hz = std::max(0.0F, std::min(30.0F, buffet_frequency_hz));

    if (!pImpl_->simulation_mode.load()) {
        volatile StickPusherControllerRegisters* regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (regs == nullptr) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        regs->DAMPING = scaledValue(pImpl_->damping_coefficient, 1000.0F, 1000U);
        regs->CENTERING_FORCE = scaledValue(pImpl_->centering_force, 1000.0F, 1000U);
        regs->BREAKOUT_FORCE = scaledValue(pImpl_->breakout_force, 1000.0F, 1000U);
        regs->STALL_FORCE_INCREASE = scaledValue(
            pImpl_->stall_warning_force_increase, 1000.0F, 2000U);
        regs->BUFFET_AMPLITUDE = scaledValue(pImpl_->buffet_amplitude, 1000.0F, 1000U);
        regs->BUFFET_FREQUENCY = scaledValue(pImpl_->buffet_frequency_hz, 10.0F, 300U);
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    return HALResult::SUCCESS;
}

StickPusherFeedback StickPusherMotorHALImpl::readFeedbackLocked() {
    StickPusherFeedback feedback;
    feedback.timestamp = std::chrono::steady_clock::now();
    feedback.actuator_enabled = pImpl_->actuator_enabled.load();

    if (pImpl_->simulation_mode.load()) {
        feedback.force_normalized = pImpl_->force_command;
        feedback.position_deg = -feedback.force_normalized *
                               pImpl_->config.maximum_position_deg;
        feedback.pilot_force_normalized = -feedback.force_normalized * 0.8F;
        feedback.current_amps = feedback.force_normalized *
                                pImpl_->config.maximum_current_amps * 0.35F;
        feedback.temperature_celsius = 25.0F + feedback.force_normalized * 25.0F;
        feedback.position_valid = true;
        feedback.force_valid = true;
        feedback.pilot_force_valid = true;
        feedback.interlock_closed = true;
        feedback.fault_code = pImpl_->fault_code;
    } else {
        volatile StickPusherControllerRegisters* regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (regs == nullptr) {
            feedback.fault_code = StickPusherFaultBits::COMMUNICATION;
            return feedback;
        }

        std::atomic_thread_fence(std::memory_order_seq_cst);
        const uint32_t status = regs->STATUS;
        const uint32_t force_feedback = regs->FORCE_FEEDBACK;
        const uint32_t position_feedback = regs->POSITION_FEEDBACK;
        const uint32_t pilot_force_feedback = regs->PILOT_FORCE_FEEDBACK;
        const uint32_t current_sense = regs->CURRENT_SENSE;
        const uint32_t temperature = regs->TEMPERATURE;
        const uint32_t interlock = regs->INTERLOCK;
        const uint32_t fault_code = regs->FAULT_STATUS;
        std::atomic_thread_fence(std::memory_order_seq_cst);

        feedback.force_normalized = std::min(
            pImpl_->config.maximum_force,
            static_cast<float>(force_feedback) /
                static_cast<float>(pImpl_->config.command_resolution));
        feedback.position_deg = static_cast<float>(
            static_cast<int32_t>(position_feedback)) / 100.0F;
        feedback.pilot_force_normalized = static_cast<float>(
            static_cast<int32_t>(pilot_force_feedback)) /
            static_cast<float>(pImpl_->config.command_resolution);
        feedback.current_amps = static_cast<float>(current_sense) /
                                65535.0F * pImpl_->config.maximum_current_amps;
        feedback.temperature_celsius = static_cast<float>(temperature) / 100.0F;
        feedback.position_valid = (status & StickPusherStatusBits::FEEDBACK_VALID) != 0U;
        feedback.force_valid = feedback.position_valid;
        feedback.pilot_force_valid = feedback.position_valid;
        feedback.pilot_override_active =
            (status & StickPusherStatusBits::PILOT_OVERRIDE) != 0U;
        feedback.interlock_closed =
            (interlock == 0U) &&
            ((status & StickPusherStatusBits::INTERLOCK_OPEN) == 0U);
        feedback.fault_code = fault_code;
    }

    feedback.pilot_override_active = feedback.pilot_override_active ||
        (feedback.pilot_force_valid && feedback.actuator_enabled &&
         feedback.pilot_force_normalized < -0.5F);
    const double elapsed = std::chrono::duration<double>(
        feedback.timestamp - pImpl_->last_position_sample).count();
    if (elapsed > 0.0) {
        feedback.position_rate_deg_per_second = static_cast<float>(
            (feedback.position_deg - pImpl_->last_feedback.position_deg) / elapsed);
    }

    pImpl_->last_position_sample = feedback.timestamp;
    pImpl_->last_feedback = feedback;
    pImpl_->fault_code = feedback.fault_code;
    pImpl_->maximum_temperature_recorded = std::max(
        pImpl_->maximum_temperature_recorded, feedback.temperature_celsius);
    pImpl_->maximum_current_recorded = std::max(
        pImpl_->maximum_current_recorded, feedback.current_amps);
    return feedback;
}

void StickPusherMotorHALImpl::checkFaultsLocked(
    uint32_t fault_code,
    StickPusherFaultCallback& callback,
    std::string& description) {
    if (fault_code == 0U) {
        return;
    }

    callback = pImpl_->fault_callback;
    description = describeFaults(fault_code);
}

HALResult StickPusherMotorHALImpl::readFeedback(StickPusherFeedback& feedback) {
    StickPusherFaultCallback fault_callback;
    StickPusherOverrideCallback override_callback;
    std::string fault_description;
    bool override_changed = false;
    bool override_active = false;

    {
        std::lock_guard<std::mutex> lock(pImpl_->mutex);

        if (!pImpl_->initialized.load()) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        const uint32_t previous_fault = pImpl_->fault_code;
        feedback = readFeedbackLocked();
        if (feedback.fault_code != 0U && feedback.fault_code != previous_fault) {
            pImpl_->fault_count++;
            checkFaultsLocked(feedback.fault_code, fault_callback, fault_description);
        }

        override_active = feedback.pilot_override_active;
        override_changed = (override_active != pImpl_->last_override);
        pImpl_->last_override = override_active;
        if (override_changed) {
            override_callback = pImpl_->override_callback;
        }
    }

    if (fault_callback) {
        fault_callback(feedback.fault_code, fault_description);
    }
    if (override_callback) {
        override_callback(override_active);
    }

    return HALResult::SUCCESS;
}

float StickPusherMotorHALImpl::readPilotForce() {
    StickPusherFeedback feedback;
    if (readFeedback(feedback) != HALResult::SUCCESS || !feedback.pilot_force_valid ||
        !std::isfinite(feedback.pilot_force_normalized) ||
        std::abs(feedback.pilot_force_normalized) > 1.0F) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return feedback.pilot_force_normalized;
}

float StickPusherMotorHALImpl::readActuatorCurrent() {
    StickPusherFeedback feedback;
    if (readFeedback(feedback) != HALResult::SUCCESS) {
        return 0.0F;
    }
    return feedback.current_amps;
}

float StickPusherMotorHALImpl::readActuatorTemperature() {
    StickPusherFeedback feedback;
    if (readFeedback(feedback) != HALResult::SUCCESS) {
        return 0.0F;
    }
    return feedback.temperature_celsius;
}

bool StickPusherMotorHALImpl::isInterlockClosed() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return false;
    }

    if (pImpl_->simulation_mode.load()) {
        return true;
    }

    volatile StickPusherControllerRegisters* regs =
        pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                           pImpl_->controller_registers;
    if (regs == nullptr) {
        return false;
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    const bool closed = (regs->INTERLOCK == 0U) &&
                        ((regs->STATUS & StickPusherStatusBits::INTERLOCK_OPEN) == 0U);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return closed;
}

HALResult StickPusherMotorHALImpl::clearFaults() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!pImpl_->simulation_mode.load()) {
        volatile StickPusherControllerRegisters* regs =
            pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                               pImpl_->controller_registers;
        if (regs == nullptr) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        regs->FAULT_CLEAR = 0xFFFFFFFFU;
        regs->CTRL |= StickPusherControlBits::FAULT_RESET;
        std::atomic_thread_fence(std::memory_order_seq_cst);
        regs->CTRL &= ~StickPusherControlBits::FAULT_RESET;
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    pImpl_->fault_code = 0U;
    return HALResult::SUCCESS;
}

uint32_t StickPusherMotorHALImpl::getFaultCode() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    return pImpl_->fault_code;
}

bool StickPusherMotorHALImpl::testControllerRegistersLocked() {
    if (pImpl_->simulation_mode.load()) {
        return true;
    }

    if (pImpl_->controller_registers == nullptr) {
        return false;
    }

    const uint32_t original_command = pImpl_->controller_registers->FORCE_COMMAND;
    pImpl_->controller_registers->FORCE_COMMAND = 0U;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    const uint32_t readback = pImpl_->controller_registers->FORCE_COMMAND;
    pImpl_->controller_registers->FORCE_COMMAND = original_command;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return readback == 0U;
}

bool StickPusherMotorHALImpl::testFeedbackSensorsLocked(
    StickPusherBITResult& result) {
    const StickPusherFeedback feedback = readFeedbackLocked();
    result.position_sensor_ok = feedback.position_valid;
    result.force_sensor_ok = feedback.force_valid &&
                             feedback.force_normalized >= 0.0F &&
                             feedback.force_normalized <= pImpl_->config.maximum_force;
    result.pilot_force_sensor_ok = feedback.pilot_force_valid;
    return result.position_sensor_ok && result.force_sensor_ok &&
           result.pilot_force_sensor_ok;
}

bool StickPusherMotorHALImpl::testCurrentAndTemperatureLocked(
    StickPusherBITResult& result) {
    const StickPusherFeedback feedback = readFeedbackLocked();
    result.current_sense_ok = feedback.current_amps >= 0.0F &&
                              feedback.current_amps <=
                                  pImpl_->config.maximum_current_amps;
    result.temperature_sense_ok = feedback.temperature_celsius > -40.0F &&
                                  feedback.temperature_celsius < 125.0F;
    return result.current_sense_ok && result.temperature_sense_ok;
}

bool StickPusherMotorHALImpl::testInterlockLocked() {
    if (pImpl_->simulation_mode.load()) {
        return true;
    }

    if (pImpl_->controller_registers == nullptr) {
        return false;
    }

    return pImpl_->controller_registers->INTERLOCK == 0U;
}

bool StickPusherMotorHALImpl::testRedundantChannelLocked() {
    if (!pImpl_->config.enable_redundant_channel) {
        return true;
    }
    if (pImpl_->simulation_mode.load()) {
        return true;
    }
    return pImpl_->redundant_registers != nullptr;
}

bool StickPusherMotorHALImpl::testActuatorResponseLocked() {
    if (pImpl_->simulation_mode.load()) {
        return true;
    }

    volatile StickPusherControllerRegisters* regs =
        pImpl_->redundant_active.load() ? pImpl_->redundant_registers :
                                           pImpl_->controller_registers;
    if (regs == nullptr) {
        return false;
    }

    regs->FORCE_COMMAND = 0U;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return regs->FORCE_COMMAND == 0U;
}

HALResult StickPusherMotorHALImpl::executePowerOnSelfTest(
    StickPusherBITResult& result) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    if (pImpl_->self_test_running.exchange(true)) {
        return HALResult::ERROR_BUSY;
    }

    const auto start = std::chrono::steady_clock::now();
    result = StickPusherBITResult{};
    result.test_type = StickPusherBITResult::TestType::POWER_ON_SELF_TEST;
    result.timestamp = start;

    result.controller_registers_ok = testControllerRegistersLocked();
    result.actuator_response_ok = testActuatorResponseLocked();
    testFeedbackSensorsLocked(result);
    testCurrentAndTemperatureLocked(result);
    result.interlock_circuit_ok = testInterlockLocked();
    result.redundant_channel_ok = testRedundantChannelLocked();

    result.passed = result.controller_registers_ok &&
                    result.actuator_response_ok &&
                    result.position_sensor_ok &&
                    result.force_sensor_ok &&
                    result.pilot_force_sensor_ok &&
                    result.current_sense_ok &&
                    result.temperature_sense_ok &&
                    result.interlock_circuit_ok &&
                    result.redundant_channel_ok;

    if (!result.controller_registers_ok) {
        result.failure_description += "Controller register test failed. ";
    }
    if (!result.actuator_response_ok) {
        result.failure_description += "Actuator response test failed. ";
    }
    if (!result.position_sensor_ok) {
        result.failure_description += "Position sensor test failed. ";
    }
    if (!result.force_sensor_ok) {
        result.failure_description += "Force sensor test failed. ";
    }
    if (!result.pilot_force_sensor_ok) {
        result.failure_description += "Pilot force sensor test failed. ";
    }
    if (!result.current_sense_ok) {
        result.failure_description += "Current sensor test failed. ";
    }
    if (!result.temperature_sense_ok) {
        result.failure_description += "Temperature sensor test failed. ";
    }
    if (!result.interlock_circuit_ok) {
        result.failure_description += "Interlock test failed. ";
    }
    if (!result.redundant_channel_ok) {
        result.failure_description += "Redundant channel test failed. ";
    }

    result.test_duration_us = static_cast<uint32_t>(std::max<int64_t>(
        1, std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now() - start)
               .count()));
    pImpl_->post_count++;
    pImpl_->last_self_test = std::chrono::steady_clock::now();
    pImpl_->self_test_running = false;
    if (!result.passed) {
        pImpl_->fault_count++;
    }

    return HALResult::SUCCESS;
}

HALResult StickPusherMotorHALImpl::executeContinuousBIT(
    StickPusherBITResult& result) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    if (pImpl_->self_test_running.exchange(true)) {
        return HALResult::ERROR_BUSY;
    }

    const auto start = std::chrono::steady_clock::now();
    result = StickPusherBITResult{};
    result.test_type = StickPusherBITResult::TestType::CONTINUOUS_BIT;
    result.timestamp = start;
    testFeedbackSensorsLocked(result);
    testCurrentAndTemperatureLocked(result);
    result.interlock_circuit_ok = testInterlockLocked();
    result.redundant_channel_ok = testRedundantChannelLocked();
    result.controller_registers_ok = pImpl_->simulation_mode.load() ||
                                    pImpl_->controller_registers != nullptr;
    result.actuator_response_ok = pImpl_->fault_code == 0U;
    result.passed = result.controller_registers_ok &&
                    result.position_sensor_ok &&
                    result.force_sensor_ok &&
                    result.pilot_force_sensor_ok &&
                    result.current_sense_ok &&
                    result.temperature_sense_ok &&
                    result.interlock_circuit_ok &&
                    result.redundant_channel_ok &&
                    result.actuator_response_ok;

    if (!result.passed) {
        result.failure_description = "Continuous hardware test detected a fault.";
    }

    result.test_duration_us = static_cast<uint32_t>(std::max<int64_t>(
        1, std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now() - start)
               .count()));
    ++pImpl_->cbit_count;
    pImpl_->last_self_test = std::chrono::steady_clock::now();
    pImpl_->self_test_running = false;
    return HALResult::SUCCESS;
}

HALResult StickPusherMotorHALImpl::executeInitiatedBIT(
    StickPusherBITResult& result) {
    return executePowerOnSelfTest(result);
}

HALResult StickPusherMotorHALImpl::testActuatorResponse(
    StickPusherBITResult& result) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    if (pImpl_->self_test_running.exchange(true)) {
        return HALResult::ERROR_BUSY;
    }

    const auto start = std::chrono::steady_clock::now();
    result = StickPusherBITResult{};
    result.test_type = StickPusherBITResult::TestType::ACTUATOR_RESPONSE_TEST;
    result.timestamp = start;
    result.controller_registers_ok = testControllerRegistersLocked();
    result.actuator_response_ok = testActuatorResponseLocked();
    result.passed = result.controller_registers_ok && result.actuator_response_ok;
    if (!result.passed) {
        result.failure_description = "Actuator response test failed.";
    }
    result.test_duration_us = static_cast<uint32_t>(std::max<int64_t>(
        1, std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now() - start)
               .count()));
    pImpl_->self_test_running = false;
    return HALResult::SUCCESS;
}

void StickPusherMotorHALImpl::setFaultCallback(StickPusherFaultCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    pImpl_->fault_callback = std::move(callback);
}

void StickPusherMotorHALImpl::setOverrideCallback(
    StickPusherOverrideCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    pImpl_->override_callback = std::move(callback);
}

HALResult StickPusherMotorHALImpl::switchToRedundantChannel() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);

    if (!pImpl_->initialized.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    if (!pImpl_->config.enable_redundant_channel) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    if (!pImpl_->simulation_mode.load() &&
        pImpl_->redundant_registers == nullptr) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!pImpl_->simulation_mode.load()) {
        if (pImpl_->controller_registers == nullptr) {
            return HALResult::ERROR_HARDWARE_FAULT;
        }

        const bool redundant_interlock_closed =
            pImpl_->redundant_registers->INTERLOCK == 0U &&
            (pImpl_->redundant_registers->STATUS &
             StickPusherStatusBits::INTERLOCK_OPEN) == 0U;
        if (!redundant_interlock_closed) {
            return HALResult::ERROR_INVALID_MODE;
        }

        pImpl_->controller_registers->CTRL &= ~StickPusherControlBits::ENABLE;
        std::atomic_thread_fence(std::memory_order_seq_cst);
        pImpl_->redundant_registers->CTRL |=
            StickPusherControlBits::CURRENT_LIMIT_ENABLE |
            StickPusherControlBits::TEMPERATURE_MONITOR_ENABLE |
            StickPusherControlBits::INTERLOCK_ENABLE |
            StickPusherControlBits::SOFT_START_ENABLE |
            StickPusherControlBits::WATCHDOG_ENABLE;
        pImpl_->redundant_registers->FORCE_LIMIT =
            scaledValue(pImpl_->config.maximum_force,
                        static_cast<float>(pImpl_->config.command_resolution),
                        pImpl_->config.command_resolution);
        if (pImpl_->actuator_enabled.load()) {
            pImpl_->redundant_registers->CTRL |=
                StickPusherControlBits::ENABLE |
                StickPusherControlBits::FORCE_MODE;
            pImpl_->redundant_registers->FORCE_COMMAND = scaledValue(
                pImpl_->force_command,
                static_cast<float>(pImpl_->config.command_resolution),
                pImpl_->config.command_resolution);
        }
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }

    pImpl_->redundant_active = true;
    return HALResult::SUCCESS;
}

bool StickPusherMotorHALImpl::isRedundantChannelActive() const {
    return pImpl_->redundant_active.load();
}

HALState StickPusherMotorHALImpl::getState() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    return pImpl_->state;
}

std::chrono::milliseconds StickPusherMotorHALImpl::getTimeSinceLastSelfTest() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    if (pImpl_->last_self_test.time_since_epoch().count() == 0) {
        return std::chrono::milliseconds::max();
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - pImpl_->last_self_test);
}

std::string StickPusherMotorHALImpl::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    std::ostringstream report;
    report << std::fixed << std::setprecision(3);
    report << "Stick Pusher Motor HAL Compliance Report\n";
    report << "DO 178C and DO 254 hardware evidence\n";
    report << "Controller base address: 0x" << std::hex
           << pImpl_->config.controller_base_address << std::dec << "\n";
    report << "Redundant channel: "
           << (pImpl_->config.enable_redundant_channel ? "enabled" : "disabled")
           << "\n";
    report << "Active channel: "
           << (pImpl_->redundant_active.load() ? "redundant" : "primary") << "\n";
    report << "Power on tests: " << pImpl_->post_count << "\n";
    report << "Continuous tests: " << pImpl_->cbit_count << "\n";
    report << "Fault count: " << pImpl_->fault_count << "\n";
    report << "Maximum temperature: " << pImpl_->maximum_temperature_recorded
           << " C\n";
    report << "Maximum current: " << pImpl_->maximum_current_recorded << " A\n";
    report << "Current fault code: 0x" << std::hex << pImpl_->fault_code << std::dec
           << "\n";
    return report.str();
}

void StickPusherMotorHALImpl::setSimulationMode(bool enable) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex);
    if (!pImpl_->initialized.load()) {
        pImpl_->simulation_mode = enable;
    }
}

bool StickPusherMotorHALImpl::isSimulationMode() const {
    return pImpl_->simulation_mode.load();
}

std::unique_ptr<StickPusherMotorHAL> StickPusherMotorHALFactory::createMotorHAL(
    HardwarePlatform platform,
    bool simulation_mode) {
    auto hal = std::make_unique<StickPusherMotorHALImpl>();
    hal->setSimulationMode(simulation_mode || platform == HardwarePlatform::SIMULATION);
    return hal;
}

StickPusherMotorConfig StickPusherMotorHALFactory::getDefaultConfig(
    StickPusherActuatorType actuator_type) {
    StickPusherMotorConfig config;
    config.actuator_type = actuator_type;
    config.controller_base_address = static_cast<uintptr_t>(0x40030000U);
    config.redundant_controller_base_address = static_cast<uintptr_t>(0x40031000U);
    config.command_resolution = 1000U;
    config.maximum_force = 1.0F;
    config.minimum_position_deg = -35.0F;
    config.maximum_position_deg = 35.0F;
    config.maximum_current_amps = 12.0F;
    config.maximum_temperature_celsius = 90.0F;
    config.startup_delay_ms = 25U;
    config.command_timeout_ms = 100U;
    config.continuous_bit_period_ms = 1000U;
    config.enable_redundant_channel = true;
    return config;
}

bool StickPusherMotorHALFactory::isPlatformSupported(HardwarePlatform platform) {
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
