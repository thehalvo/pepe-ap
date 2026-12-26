#include "stick_shaker.h"
#include "stick_pusher.h"
#include "stall_protection.h"
#include <cmath>
#include <iostream>
#include <chrono>
#include <random>
#include <array>
#include <functional>
#include <algorithm>
#include <sstream>

namespace ap {

StickShaker::StickShaker()
    : active_(false),
      intensity_(0.0),
      activation_count_(0),
      last_activation_time_(),
      self_test_status_(SelfTestStatus::NOT_TESTED),
      health_status_(HealthStatus::HEALTHY),
      cumulative_activation_time_(0.0),
      threshold_margin_knots_(5.0),
      random_engine_(std::random_device{}()),
      vibration_dist_(0.0, 1.0),
      vibration_freq_hz_(5.0),
      vibration_phase_(0.0),
      monitoring_enabled_(true),
      last_update_time_(std::chrono::steady_clock::now()),
      hardware_feedback_(0.0),
      threshold_margin_violations_(0) {
    for (auto& count : fault_counts_) {
        count = 0;
    }
}

StickShaker::~StickShaker() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (hardware_) {
        hardware_->deactivateShaker(200);
        hardware_->setEnabled(false);
    }
}

StatusCode StickShaker::activate(double intensity, double airspeed, double stall_speed) {
    return setRequest(RequestSource::STANDALONE, true, intensity, airspeed, stall_speed);
}

StatusCode StickShaker::deactivate() {
    return setRequest(RequestSource::STANDALONE, false);
}

StickShaker::DeviceState StickShaker::getDeviceState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::lock_guard<std::mutex> health_lock(hardware_health_mutex_);

    DeviceState state;
    state.hardware_present = static_cast<bool>(hardware_);
    const bool actuator_faulted = (hardware_required_ && !hardware_) ||
        (hardware_ && (hardware_health_ != ActuatorHealth::HEALTHY ||
                       hardware_fault_code_ != 0U || hardware_fault_latched_));
    state.hardware_faulted = actuator_faulted || hardware_command_fault_latched_;
    state.hardware_health = hardware_health_;
    state.fault_code = hardware_fault_code_ != 0U
        ? hardware_fault_code_
        : hardware_command_fault_code_;
    if (state.hardware_faulted && state.hardware_health == ActuatorHealth::HEALTHY) {
        state.hardware_health = ActuatorHealth::FAILED;
    }
    state.active = active_ && !actuator_faulted &&
        health_status_ != HealthStatus::FAILED;
    state.intensity = state.active ? intensity_ : 0.0;
    for (std::size_t i = 0; i < requests_.size(); ++i) {
        state.requested[i] = requests_[i].active;
        state.requested_intensity[i] = requests_[i].intensity;
    }
    return state;
}

StatusCode StickShaker::setRequest(RequestSource source, bool active, double intensity,
                                   double airspeed, double stall_speed) {
    if (!isValidRequestSource(source) || (active && !std::isfinite(intensity))) {
        return StatusCode::INVALID_ARGUMENT;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    Request& request = requests_[static_cast<std::size_t>(source)];
    const bool was_requested = request.active;
    request.active = active;
    request.intensity = active ? std::clamp(intensity, 0.0, 1.0) : 0.0;

    if (active && !was_requested && std::isfinite(airspeed) &&
        std::isfinite(stall_speed) && stall_speed > 0.0 &&
        airspeed - stall_speed < threshold_margin_knots_) {
        ++threshold_margin_violations_;
    }

    return applyRequestsUnlocked();
}

bool StickShaker::hasRequest(RequestSource source) const {
    if (!isValidRequestSource(source)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_[static_cast<std::size_t>(source)].active;
}

double StickShaker::getRequestedIntensity(RequestSource source) const {
    if (!isValidRequestSource(source)) {
        return 0.0;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_[static_cast<std::size_t>(source)].intensity;
}

bool StickShaker::isActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (hardware_required_ && !hardware_) {
        return false;
    }
    if (hardware_ && getHardwareHealth() != ActuatorHealth::HEALTHY) {
        return false;
    }
    return active_;
}

double StickShaker::getIntensity() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if ((hardware_required_ && !hardware_) ||
        (hardware_ && getHardwareHealth() != ActuatorHealth::HEALTHY)) {
        return 0.0;
    }
    return active_ ? intensity_ : 0.0;
}

int StickShaker::getActivationCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return activation_count_;
}

std::chrono::steady_clock::time_point StickShaker::getLastActivationTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_activation_time_;
}

double StickShaker::getCumulativeActivationTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cumulative_activation_time_;
}

StatusCode StickShaker::runSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    self_test_status_ = SelfTestStatus::RUNNING;

    const bool state_valid =
        std::isfinite(intensity_) && intensity_ >= 0.0 && intensity_ <= 1.0 &&
        std::isfinite(vibration_freq_hz_) && vibration_freq_hz_ > 0.0 &&
        std::isfinite(threshold_margin_knots_) && threshold_margin_knots_ >= 0.0 &&
        std::isfinite(cumulative_activation_time_) && cumulative_activation_time_ >= 0.0 &&
        std::isfinite(hardware_feedback_) && activation_count_ >= 0;

    if (state_valid) {
        self_test_status_ = SelfTestStatus::PASSED;
        health_status_ = HealthStatus::HEALTHY;
        return StatusCode::SUCCESS;
    }

    std::cout << "Stick shaker self test failed: invalid internal state" << std::endl;
    self_test_status_ = SelfTestStatus::FAILED_ACTUATOR;
    health_status_ = HealthStatus::FAILED;
    return StatusCode::ERROR_SELF_TEST_FAILURE;
}

StickShaker::SelfTestStatus StickShaker::getSelfTestStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return self_test_status_;
}

StickShaker::HealthStatus StickShaker::getHealthStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (hardware_command_fault_latched_) {
        return HealthStatus::FAILED;
    }
    if (hardware_required_ && !hardware_) {
        return HealthStatus::FAILED;
    }
    if (hardware_) {
        const ActuatorHealth health = getHardwareHealth();
        if (health == ActuatorHealth::DEGRADED) {
            return HealthStatus::DEGRADED;
        }
        if (health == ActuatorHealth::FAILED || health == ActuatorHealth::UNKNOWN) {
            return HealthStatus::FAILED;
        }
    }
    return health_status_;
}

void StickShaker::update() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_update_time_).count();

    if (dt <= 0.0) {
        return;
    }
    last_update_time_ = current_time;

    if (hardware_) {
        refreshHardwareHealthUnlocked();
    }
    applyRequestsUnlocked();
    if (hardware_ || (hardware_required_ && !hardware_)) {
        hardware_feedback_ = hardware_ && getHardwareHealth() == ActuatorHealth::HEALTHY
            ? hardware_->getVibrationFeedback()
            : 0.0;
        return;
    }

    hardware_feedback_ = updateSoftwareUnlocked(dt);
}

double StickShaker::update(double delta_time_seconds) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (delta_time_seconds <= 0.0) {
        hardware_feedback_ = 0.0;
        return 0.0;
    }
    if (hardware_) {
        refreshHardwareHealthUnlocked();
    }
    applyRequestsUnlocked();
    if (hardware_ || (hardware_required_ && !hardware_)) {
        hardware_feedback_ = hardware_ && getHardwareHealth() == ActuatorHealth::HEALTHY
            ? hardware_->getVibrationFeedback()
            : 0.0;
        return hardware_feedback_;
    }
    return updateSoftwareUnlocked(delta_time_seconds);
}

std::string StickShaker::getActivationStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream statistics;
    statistics << "activations: " << activation_count_
               << ", violations: " << threshold_margin_violations_
               << ", cumulative time: " << cumulative_activation_time_;
    return statistics.str();
}

void StickShaker::setThresholdMargin(double margin_knots) {
    if (!std::isfinite(margin_knots) || margin_knots < 0.0) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    threshold_margin_knots_ = margin_knots;
}

double StickShaker::getThresholdMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return threshold_margin_knots_;
}

void StickShaker::setVibrationFrequency(double freq_hz) {
    if (!std::isfinite(freq_hz) || freq_hz <= 0.0) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    vibration_freq_hz_ = freq_hz;
}

double StickShaker::getVibrationFrequency() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return vibration_freq_hz_;
}

double StickShaker::getHardwareFeedback() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hardware_feedback_;
}

StatusCode StickShaker::installHardware(std::unique_ptr<StickShakerInterface> hardware) {
    if (!hardware) {
        return StatusCode::INVALID_ARGUMENT;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (hardware_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    hardware_ = std::move(hardware);
    hardware_command_active_ = false;
    hardware_command_intensity_ = 0.0;
    hardware_command_pending_ = false;
    hardware_command_fault_latched_ = false;
    hardware_command_fault_code_ = 0U;
    {
        std::lock_guard<std::mutex> health_lock(hardware_health_mutex_);
        hardware_fault_latched_ = false;
        hardware_health_ = ActuatorHealth::UNKNOWN;
        hardware_fault_code_ = 0U;
    }
    hardware_->registerStatusCallback([this](const ActuatorStatus& status) {
        setHardwareHealth(status.health, status.fault_code);
    });
    ActuatorStatus initial_status;
    if (hardware_->getStatus(initial_status) != StatusCode::SUCCESS) {
        setHardwareHealth(ActuatorHealth::FAILED, 0xF004U);
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    updateHardwareHealthFromPoll(initial_status);
    if (getHardwareHealth() != ActuatorHealth::HEALTHY || initial_status.fault_code != 0U) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    const StatusCode pending_request_status = applyRequestsUnlocked();
    return pending_request_status == StatusCode::SUCCESS
        ? StatusCode::SUCCESS
        : pending_request_status;
}

bool StickShaker::hasHardware() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<bool>(hardware_);
}

void StickShaker::setHardwareRequired(bool required) {
    std::lock_guard<std::mutex> lock(mutex_);
    hardware_required_ = required;
    if (!hardware_ && required) {
        setHardwareHealth(ActuatorHealth::FAILED, 0xF001U);
    } else if (!hardware_ && !required) {
        {
            std::lock_guard<std::mutex> health_lock(hardware_health_mutex_);
            hardware_fault_latched_ = false;
            hardware_health_ = ActuatorHealth::UNKNOWN;
            hardware_fault_code_ = 0U;
        }
        applyRequestsUnlocked();
    }
}

void StickShaker::setHardwareHealth(ActuatorHealth health, uint32_t fault_code) {
    std::lock_guard<std::mutex> lock(hardware_health_mutex_);
    if (health == ActuatorHealth::HEALTHY && fault_code == 0U) {
        hardware_fault_latched_ = false;
        hardware_health_ = ActuatorHealth::HEALTHY;
    } else {
        hardware_fault_latched_ = true;
        hardware_health_ = health == ActuatorHealth::HEALTHY
            ? ActuatorHealth::FAILED
            : health;
    }
    hardware_fault_code_ = fault_code;
}

ActuatorHealth StickShaker::getHardwareHealth() const {
    std::lock_guard<std::mutex> lock(hardware_health_mutex_);
    const ActuatorHealth health = hardware_health_;
    if (hardware_fault_latched_ && health == ActuatorHealth::HEALTHY) {
        return ActuatorHealth::FAILED;
    }
    return health;
}

uint32_t StickShaker::getHardwareFaultCode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::lock_guard<std::mutex> health_lock(hardware_health_mutex_);
    return hardware_fault_code_ != 0U
        ? hardware_fault_code_
        : hardware_command_fault_code_;
}

StatusCode StickShaker::applyRequestsUnlocked() {
    bool requested = false;
    double requested_intensity = 0.0;
    for (const Request& request : requests_) {
        if (request.active) {
            requested = true;
            if (request.intensity > requested_intensity) {
                requested_intensity = request.intensity;
            }
        }
    }

    if (requested && health_status_ == HealthStatus::FAILED) {
        setActualStateUnlocked(false, 0.0);
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (!hardware_) {
        if (hardware_required_) {
            setActualStateUnlocked(false, 0.0);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        setActualStateUnlocked(requested, requested_intensity);
        return StatusCode::SUCCESS;
    }

    const ActuatorHealth hardware_health = getHardwareHealth();
    if (hardware_health != ActuatorHealth::HEALTHY) {
        StatusCode stop_status = StatusCode::SUCCESS;
        if (hardware_command_active_ || hardware_command_pending_) {
            stop_status = hardware_->deactivateShaker(200);
            if (stop_status != StatusCode::SUCCESS) {
                hardware_command_fault_latched_ = true;
                hardware_command_fault_code_ = 0xF006U;
            } else {
                hardware_command_fault_latched_ = false;
                hardware_command_fault_code_ = 0U;
            }
        }
        hardware_command_active_ = false;
        hardware_command_intensity_ = 0.0;
        hardware_command_pending_ = stop_status != StatusCode::SUCCESS;
        setActualStateUnlocked(false, 0.0);
        return requested || stop_status != StatusCode::SUCCESS
            ? StatusCode::ERROR_HARDWARE_FAILURE
            : StatusCode::SUCCESS;
    }

    if (!requested) {
        if (hardware_command_active_ || hardware_command_pending_) {
            const StatusCode status = hardware_->deactivateShaker(200);
            if (status != StatusCode::SUCCESS) {
                hardware_command_fault_latched_ = true;
                hardware_command_fault_code_ = 0xF006U;
                ActuatorStatus hardware_status;
                if (hardware_->getStatus(hardware_status) == StatusCode::SUCCESS) {
                    updateHardwareHealthFromPoll(hardware_status);
                    setActualStateUnlocked(
                        getHardwareHealth() == ActuatorHealth::HEALTHY &&
                            hardware_status.fault_code == 0U &&
                            hardware_status.actual_force > 1.0e-6,
                        hardware_status.actual_force);
                } else {
                    setHardwareHealth(ActuatorHealth::FAILED, 0xF002U);
                    setActualStateUnlocked(false, 0.0);
                }
                hardware_command_pending_ = true;
                return status;
            }
            hardware_command_active_ = false;
            hardware_command_intensity_ = 0.0;
            hardware_command_pending_ = false;
            hardware_command_fault_latched_ = false;
            hardware_command_fault_code_ = 0U;
        }
        setActualStateUnlocked(false, 0.0);
        return StatusCode::SUCCESS;
    }

    if (!std::isfinite(requested_intensity) || requested_intensity <= 0.0) {
        requested_intensity = 0.0;
    }
    const bool command_changed =
        !hardware_command_active_ || hardware_command_pending_ ||
        hardware_command_fault_latched_ ||
        std::abs(requested_intensity - hardware_command_intensity_) > 1.0e-6;
    if (command_changed) {
        const StatusCode status = hardware_->activateShaker(requested_intensity, 100);
        if (status != StatusCode::SUCCESS) {
            hardware_command_fault_latched_ = true;
            hardware_command_fault_code_ = 0xF005U;
            ActuatorStatus hardware_status;
            if (hardware_->getStatus(hardware_status) == StatusCode::SUCCESS) {
                updateHardwareHealthFromPoll(hardware_status);
            } else {
                setHardwareHealth(ActuatorHealth::FAILED, 0xF003U);
            }
            hardware_command_pending_ = true;
            setActualStateUnlocked(false, 0.0);
            return status;
        }
        hardware_command_active_ = true;
        hardware_command_intensity_ = requested_intensity;
        hardware_command_pending_ = false;
        hardware_command_fault_latched_ = false;
        hardware_command_fault_code_ = 0U;
    }
    setActualStateUnlocked(true, requested_intensity);
    return StatusCode::SUCCESS;
}

void StickShaker::refreshHardwareHealthUnlocked() {
    if (!hardware_) {
        return;
    }
    ActuatorStatus status;
    if (hardware_->getStatus(status) == StatusCode::SUCCESS) {
        updateHardwareHealthFromPoll(status);
    } else {
        setHardwareHealth(ActuatorHealth::FAILED, 0xF004U);
    }
}

void StickShaker::updateHardwareHealthFromPoll(const ActuatorStatus& status) {
    std::lock_guard<std::mutex> health_lock(hardware_health_mutex_);
    if (status.health != ActuatorHealth::HEALTHY || status.fault_code != 0U) {
        hardware_fault_latched_ = true;
        hardware_health_ = status.health == ActuatorHealth::HEALTHY
            ? ActuatorHealth::FAILED
            : status.health;
        hardware_fault_code_ = status.fault_code;
    } else if (!hardware_fault_latched_) {
        hardware_health_ = ActuatorHealth::HEALTHY;
        hardware_fault_code_ = 0U;
    }
}

void StickShaker::setActualStateUnlocked(bool active, double intensity) {
    if (active_ && !active) {
        cumulative_activation_time_ += std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_activation_time_).count();
    }
    if (!active_ && active) {
        ++activation_count_;
        last_activation_time_ = std::chrono::steady_clock::now();
    }
    active_ = active;
    intensity_ = active ? std::clamp(intensity, 0.0, 1.0) : 0.0;
}

bool StickShaker::isValidRequestSource(RequestSource source) {
    return static_cast<std::size_t>(source) < static_cast<std::size_t>(RequestSource::COUNT);
}

double StickShaker::updateSoftwareUnlocked(double delta_time_seconds) {
    if (delta_time_seconds <= 0.0 || !active_) {
        hardware_feedback_ = 0.0;
        return 0.0;
    }

    vibration_phase_ += 2.0 * M_PI * vibration_freq_hz_ * delta_time_seconds;
    vibration_phase_ = std::fmod(vibration_phase_, 2.0 * M_PI);
    const double deterministic = std::sin(vibration_phase_);
    const double random = vibration_dist_(random_engine_) * 2.0 - 1.0;
    const double vibration =
        (0.7 * deterministic + 0.3 * random) * intensity_;
    hardware_feedback_ = vibration *
        (health_status_ == HealthStatus::HEALTHY ? 0.95 : 0.7);
    return vibration;
}

std::unique_ptr<StickShaker> createStickShaker() {
    return std::make_unique<StickShaker>();
}

/**
 * @brief Stick Pusher control class
 *
 * Controls the stick pusher hardware
 *
 * DAL: A (catastrophic failure condition)
 */
StickPusher::StickPusher()
    : active_(false),
      force_(0.0),
      activation_count_(0),
      last_update_time_(std::chrono::steady_clock::now()) {}

void StickPusher::activate(double force) {
    if (!active_) {
        activation_count_++;
    }

    active_ = true;
    force_ = std::max(0.0, std::min(1.0, force));
}

void StickPusher::deactivate() {
    active_ = false;
    force_ = 0.0;
}

bool StickPusher::isActive() const {
    return active_;
}

double StickPusher::getForce() const {
    return force_;
}

int StickPusher::getActivationCount() const {
    return activation_count_;
}

double StickPusher::update() {
    last_update_time_ = std::chrono::steady_clock::now();
    return active_ ? force_ : 0.0;
}

std::unique_ptr<StickPusher> createStickPusher() {
    return std::make_unique<StickPusher>();
}

} // namespace ap
