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

StatusCode StickShaker::activate(double intensity, double airspeed, double stall_speed) {
    if (health_status_ == HealthStatus::FAILED) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (!active_) {
        activation_count_++;
        last_activation_time_ = std::chrono::steady_clock::now();
    }

    if (stall_speed > 0.0 && airspeed - stall_speed < threshold_margin_knots_) {
        ++threshold_margin_violations_;
    }

    active_ = true;
    intensity_ = std::max(0.0, std::min(1.0, intensity));

    return StatusCode::SUCCESS;
}

StatusCode StickShaker::deactivate() {
    if (active_) {
        auto now = std::chrono::steady_clock::now();
        cumulative_activation_time_ += std::chrono::duration<double>(
            now - last_activation_time_).count();
    }

    active_ = false;
    intensity_ = 0.0;

    return StatusCode::SUCCESS;
}

bool StickShaker::isActive() const {
    return active_;
}

double StickShaker::getIntensity() const {
    return intensity_;
}

int StickShaker::getActivationCount() const {
    return activation_count_;
}

std::chrono::steady_clock::time_point StickShaker::getLastActivationTime() const {
    return last_activation_time_;
}

double StickShaker::getCumulativeActivationTime() const {
    return cumulative_activation_time_;
}

StatusCode StickShaker::runSelfTest() {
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
    return self_test_status_;
}

StickShaker::HealthStatus StickShaker::getHealthStatus() const {
    return health_status_;
}

void StickShaker::update() {
    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_update_time_).count();

    if (dt <= 0.0) {
        return;
    }
    last_update_time_ = current_time;

    update(dt);
}

double StickShaker::update(double delta_time_seconds) {
    if (delta_time_seconds <= 0.0 || !active_) {
        hardware_feedback_ = 0.0;
        return 0.0;
    }

    vibration_phase_ += 2.0 * M_PI * vibration_freq_hz_ * delta_time_seconds;
    vibration_phase_ = std::fmod(vibration_phase_, 2.0 * M_PI);

    double deterministic = sin(vibration_phase_);
    double random = vibration_dist_(random_engine_) * 2.0 - 1.0;
    double vibration = 0.7 * deterministic + 0.3 * random;
    vibration *= intensity_;

    hardware_feedback_ = vibration * (health_status_ == HealthStatus::HEALTHY ? 0.95 : 0.7);
    return vibration;
}

std::string StickShaker::getActivationStatistics() const {
    std::ostringstream statistics;
    statistics << "activations: " << activation_count_
               << ", violations: " << threshold_margin_violations_
               << ", cumulative time: " << cumulative_activation_time_;
    return statistics.str();
}

void StickShaker::setThresholdMargin(double margin_knots) {
    threshold_margin_knots_ = margin_knots;
}

double StickShaker::getThresholdMargin() const {
    return threshold_margin_knots_;
}

void StickShaker::setVibrationFrequency(double freq_hz) {
    vibration_freq_hz_ = freq_hz;
}

double StickShaker::getVibrationFrequency() const {
    return vibration_freq_hz_;
}

double StickShaker::getHardwareFeedback() const {
    return hardware_feedback_;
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
