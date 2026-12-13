#include "actuator_interface.h"
#include "hil_hardware_interfaces.h"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <mutex>
#include <utility>

namespace ap {

class StandardControlSurfaceActuator final : public ActuatorInterface {
public:
    explicit StandardControlSurfaceActuator(const ActuatorConfig& config)
        : config_(config),
          initialized_(false),
          enabled_(false),
          current_position_(0.0),
          target_position_(0.0),
          current_rate_(0.0),
          last_update_time_(std::chrono::steady_clock::now()) {
        current_status_.health = ActuatorHealth::UNKNOWN;
        current_status_.position_valid = false;
        current_status_.rate_valid = false;
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (config.actuator_id.empty() ||
            !std::isfinite(config.min_position) ||
            !std::isfinite(config.max_position) ||
            config.min_position >= config.max_position ||
            !std::isfinite(config.max_rate) ||
            config.max_rate <= 0.0) {
            return StatusCode::INVALID_PARAMETER;
        }

        config_ = config;
        initialized_ = true;
        enabled_ = false;
        current_position_ = std::clamp(0.0, config_.min_position, config_.max_position);
        target_position_ = current_position_;
        current_rate_ = 0.0;
        last_command_ = {};
        last_update_time_ = std::chrono::steady_clock::now();

        current_status_ = ActuatorStatus{};
        current_status_.health = ActuatorHealth::HEALTHY;
        current_status_.actual_position = current_position_;
        current_status_.timestamp = last_update_time_;
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        if (!std::isfinite(command.position) ||
            !std::isfinite(command.rate) ||
            (command.rate_limit && (!std::isfinite(*command.rate_limit) || *command.rate_limit <= 0.0)) ||
            command.position < config_.min_position ||
            command.position > config_.max_position) {
            current_status_.health = ActuatorHealth::DEGRADED;
            current_status_.fault_code = 1;
            return StatusCode::INVALID_PARAMETER;
        }

        const auto now = std::chrono::steady_clock::now();
        updatePositionLocked(now);
        target_position_ = command.position;
        const double max_rate = rateLimit(command);
        current_rate_ = std::clamp(command.rate, -max_rate, max_rate);
        last_command_ = command;
        last_command_.rate = current_rate_;
        current_status_.health = ActuatorHealth::HEALTHY;
        current_status_.fault_code = 0;
        current_status_.timestamp = now;
        return StatusCode::OK;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_) {
            status = current_status_;
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        const auto now = std::chrono::steady_clock::now();
        updatePositionLocked(now);
        status = current_status_;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        current_status_.health = ActuatorHealth::HEALTHY;
        current_status_.fault_code = 0;
        current_status_.position_valid = true;
        current_status_.rate_valid = true;
        current_status_.force_valid = true;
        return StatusCode::OK;
    }

    StatusCode setEnabled(bool enable) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        if (enable && current_status_.health == ActuatorHealth::FAILED) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        enabled_ = enable;
        current_status_.health = enable ? ActuatorHealth::HEALTHY : ActuatorHealth::DEGRADED;
        current_status_.position_valid = enable;
        current_status_.rate_valid = enable;
        if (!enable) {
            target_position_ = current_position_;
            current_rate_ = 0.0;
        }
        return StatusCode::OK;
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
        status_callbacks_.push_back(std::move(callback));
    }

    std::map<std::string, double> getTimingMetrics() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return {
            {"command_latency_ms", 0.1},
            {"feedback_latency_ms", 0.1},
            {"update_rate_hz", config_.update_rate_hz},
            {"feedback_rate_hz", config_.feedback_rate_hz}
        };
    }

private:
    double rateLimit(const ActuatorCommand& command) const noexcept {
        return std::min(config_.max_rate, command.rate_limit.value_or(config_.max_rate));
    }

    void updatePositionLocked(const std::chrono::steady_clock::time_point& now) {
        if (!initialized_) {
            return;
        }

        const double elapsed = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;
        if (elapsed <= 0.0) {
            return;
        }

        const double max_change = rateLimit(last_command_) * elapsed;
        const double requested_change = target_position_ - current_position_;
        const double applied_change = std::clamp(requested_change, -max_change, max_change);
        current_position_ += applied_change;
        current_position_ = std::clamp(current_position_, config_.min_position, config_.max_position);

        current_status_.actual_position = current_position_;
        current_status_.actual_rate = applied_change / elapsed;
        current_status_.actual_force = 0.0;
        current_status_.temperature_celsius = 20.0;
        current_status_.current_amps = enabled_ && std::abs(applied_change) > 0.0 ? 1.0 : 0.0;
        current_status_.timestamp = now;
    }

    ActuatorConfig config_;
    bool initialized_;
    bool enabled_;
    double current_position_;
    double target_position_;
    double current_rate_;
    ActuatorCommand last_command_;
    ActuatorStatus current_status_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;
    mutable std::mutex mutex_;
};

/**
 * @brief Mock implementation of stick pusher interface for development
 * Real implementation would interface with actual hardware through BSP
 */
class MockStickPusherInterface : public StickPusherInterface {
public:
    MockStickPusherInterface() 
        : enabled_(false),
          pilot_force_(0.0),
          current_force_(0.0),
          target_force_(0.0),
          force_ramp_rate_(0.0),
          modulation_amplitude_(0.0),
          modulation_frequency_(0.0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    StatusCode initialize(const ActuatorConfig& config) override {
        AP_REQUIREMENT_TRACE("STALL-5.1", "Initialize stick pusher hardware interface");
        
        config_ = config;
        
        // Initialize force gradient with default values
        force_gradient_.centering_force = 0.2;
        force_gradient_.damping_coefficient = 0.1;
        force_gradient_.breakout_force = 0.05;
        
        // Perform initial self-test
        StatusCode test_result = performSelfTest();
        if (test_result != StatusCode::OK) {
            std::cout << "Stick pusher self-test failed during initialization" << std::endl;
            return test_result;
        }
        
        std::cout << "Stick pusher interface initialized successfully" << std::endl;
        return StatusCode::OK;
    }
    
    StatusCode sendCommand(const ActuatorCommand& command) override {
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Store command for processing
        last_command_ = command;
        
        if (command.engage) {
            target_force_ = command.force;
            force_ramp_rate_ = command.rate;
        } else {
            target_force_ = 0.0;
            force_ramp_rate_ = 1.0; // Fast release
        }
        
        return StatusCode::OK;
    }
    
    StatusCode getStatus(ActuatorStatus& status) override {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Update internal state
        updateForceOutput();
        
        status = current_status_;
        status.actual_position = current_force_;
        status.actual_force = current_force_;
        status.actual_rate = force_ramp_rate_;
        status.health = ActuatorHealth::HEALTHY;
        status.timestamp = std::chrono::steady_clock::now();
        
        return StatusCode::OK;
    }
    
    StatusCode performSelfTest() override {
        std::cout << "Performing stick pusher self-test..." << std::endl;
        
        // Simulate hardware self-test
        // In real implementation, this would:
        // 1. Check power supply
        // 2. Test actuator motor
        // 3. Verify force sensors
        // 4. Check position encoders
        // 5. Test communication bus
        
        current_status_.health = ActuatorHealth::HEALTHY;
        current_status_.fault_code = 0;
        
        std::cout << "Stick pusher self-test PASSED" << std::endl;
        return StatusCode::OK;
    }
    
    StatusCode setEnabled(bool enable) override {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (enable && !enabled_) {
            // Perform startup checks
            if (current_status_.health != ActuatorHealth::HEALTHY) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
        }
        
        enabled_ = enable;
        
        if (!enable) {
            // Safely disable - release any forces
            current_force_ = 0.0;
            target_force_ = 0.0;
        }
        
        return StatusCode::OK;
    }
    
    bool isEnabled() const override {
        return enabled_;
    }
    
    const ActuatorConfig& getConfig() const override {
        return config_;
    }
    
    void registerStatusCallback(std::function<void(const ActuatorStatus&)> callback) override {
        std::lock_guard<std::mutex> lock(mutex_);
        status_callbacks_.push_back(callback);
    }
    
    std::map<std::string, double> getTimingMetrics() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        
        return {
            {"command_latency_ms", 0.5},
            {"feedback_latency_ms", 0.3},
            {"force_accuracy_percent", 98.5},
            {"update_rate_hz", 100.0}
        };
    }
    
    // StickPusherInterface specific methods
    StatusCode setForceGradient(const ForceGradient& gradient) override {
        AP_REQUIREMENT_TRACE("STALL-5.1", "Configure stick force gradient for approach to stall feedback");
        
        std::lock_guard<std::mutex> lock(mutex_);
        force_gradient_ = gradient;
        
        std::cout << "Stick pusher force gradient updated:" << std::endl;
        std::cout << "  - Centering force: " << gradient.centering_force << std::endl;
        std::cout << "  - Damping: " << gradient.damping_coefficient << std::endl;
        std::cout << "  - Stall warning force increase: " << gradient.stall_warning_force_increase << std::endl;
        
        return StatusCode::OK;
    }
    
    const ForceGradient& getForceGradient() const override {
        return force_gradient_;
    }
    
    StatusCode activatePusher(double initial_force, double ramp_rate, double max_force) override {
        AP_REQUIREMENT_TRACE("STALL-2.2", "Activate stick pusher within 1 second of critical AoA");
        
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Validate parameters
        initial_force = std::max(0.0, std::min(1.0, initial_force));
        max_force = std::max(initial_force, std::min(1.0, max_force));
        ramp_rate = std::max(0.1, ramp_rate);
        
        // Set activation parameters
        current_force_ = initial_force;
        target_force_ = max_force;
        force_ramp_rate_ = ramp_rate;
        
        std::cout << "Stick pusher activated: initial=" << initial_force 
                  << ", target=" << max_force << ", rate=" << ramp_rate << std::endl;
        
        return StatusCode::OK;
    }
    
    StatusCode deactivatePusher(double release_rate) override {
        std::lock_guard<std::mutex> lock(mutex_);
        
        target_force_ = 0.0;
        force_ramp_rate_ = std::max(0.1, release_rate);
        
        std::cout << "Stick pusher deactivating with release rate: " << release_rate << std::endl;
        
        return StatusCode::OK;
    }
    
    StatusCode applyForceModulation(double amplitude, double frequency_hz) override {
        std::lock_guard<std::mutex> lock(mutex_);
        
        modulation_amplitude_ = std::max(0.0, std::min(1.0, amplitude));
        modulation_frequency_ = std::max(0.0, std::min(20.0, frequency_hz));
        
        return StatusCode::OK;
    }
    
    double getPilotForce() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return pilot_force_;
    }
    
    bool isPilotOverriding(double threshold) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::abs(pilot_force_) > threshold;
    }
    
private:
    void updateForceOutput() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;
        
        if (dt <= 0.0) return;
        
        // Ramp force towards target
        if (current_force_ < target_force_) {
            current_force_ += force_ramp_rate_ * dt;
            current_force_ = std::min(current_force_, target_force_);
        } else if (current_force_ > target_force_) {
            current_force_ -= force_ramp_rate_ * dt;
            current_force_ = std::max(current_force_, target_force_);
        }
        
        // Apply modulation if active
        if (modulation_amplitude_ > 0.0 && modulation_frequency_ > 0.0) {
            double phase = fmod(modulation_frequency_ * dt * 2.0 * M_PI, 2.0 * M_PI);
            double modulation = modulation_amplitude_ * sin(phase);
            current_force_ += modulation;
        }
        
        // Ensure force stays within limits
        current_force_ = std::max(0.0, std::min(1.0, current_force_));
        
        // Update status
        current_status_.actual_force = current_force_;
        current_status_.timestamp = now;
        
        // Notify callbacks
        for (const auto& callback : status_callbacks_) {
            callback(current_status_);
        }
        
        // Simulate pilot force feedback (in real system, this would come from force sensors)
        // Pilot force opposes pusher force
        pilot_force_ = -current_force_ * 0.7; // Pilot can overcome 70% of pusher force
    }
    
    bool enabled_;
    ActuatorConfig config_;
    ForceGradient force_gradient_;
    ActuatorCommand last_command_;
    ActuatorStatus current_status_;
    
    double pilot_force_;
    double current_force_;
    double target_force_;
    double force_ramp_rate_;
    double modulation_amplitude_;
    double modulation_frequency_;
    
    std::chrono::steady_clock::time_point last_update_time_;
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;
    
    mutable std::mutex mutex_;
};

/**
 * @brief Mock implementation of stick shaker interface
 */
class MockStickShakerInterface : public StickShakerInterface {
public:
    MockStickShakerInterface()
        : enabled_(false),
          active_(false),
          current_intensity_(0.0),
          target_intensity_(0.0),
          vibration_frequency_(5.0),
          vibration_amplitude_(0.0),
          pattern_type_(0) {
    }
    
    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        
        // Perform self-test
        StatusCode test_result = performSelfTest();
        if (test_result != StatusCode::OK) {
            return test_result;
        }
        
        std::cout << "Stick shaker interface initialized successfully" << std::endl;
        return StatusCode::OK;
    }
    
    StatusCode sendCommand(const ActuatorCommand& command) override {
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        if (command.engage) {
            return activateShaker(command.force, 100);
        } else {
            return deactivateShaker(100);
        }
    }
    
    StatusCode getStatus(ActuatorStatus& status) override {
        status = current_status_;
        status.actual_position = current_intensity_;
        status.actual_force = vibration_amplitude_;
        status.health = ActuatorHealth::HEALTHY;
        status.timestamp = std::chrono::steady_clock::now();
        
        return StatusCode::OK;
    }
    
    StatusCode performSelfTest() override {
        std::cout << "Performing stick shaker self-test..." << std::endl;
        
        current_status_.health = ActuatorHealth::HEALTHY;
        current_status_.fault_code = 0;
        
        std::cout << "Stick shaker self-test PASSED" << std::endl;
        return StatusCode::OK;
    }
    
    StatusCode setEnabled(bool enable) override {
        enabled_ = enable;
        
        if (!enable) {
            active_ = false;
            current_intensity_ = 0.0;
            vibration_amplitude_ = 0.0;
        }
        
        return StatusCode::OK;
    }
    
    bool isEnabled() const override {
        return enabled_;
    }
    
    const ActuatorConfig& getConfig() const override {
        return config_;
    }
    
    void registerStatusCallback(std::function<void(const ActuatorStatus&)> callback) override {
        status_callbacks_.push_back(callback);
    }
    
    std::map<std::string, double> getTimingMetrics() const override {
        return {
            {"activation_latency_ms", 0.5},
            {"feedback_accuracy_percent", 99.0},
            {"vibration_frequency_accuracy_hz", 0.1}
        };
    }
    
    // StickShakerInterface specific methods
    StatusCode setVibrationPattern(double frequency_hz, double amplitude, int pattern_type) override {
        vibration_frequency_ = std::max(1.0, std::min(20.0, frequency_hz));
        vibration_amplitude_ = std::max(0.0, std::min(1.0, amplitude));
        pattern_type_ = pattern_type;
        
        return StatusCode::OK;
    }
    
    StatusCode activateShaker(double intensity, uint32_t ramp_time_ms) override {
        AP_REQUIREMENT_TRACE("STALL-2.1", "Activate stick shaker at least 5 knots above stall");
        
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        active_ = true;
        target_intensity_ = std::max(0.0, std::min(1.0, intensity));
        ramp_duration_ms_ = ramp_time_ms;
        activation_time_ = std::chrono::steady_clock::now();
        
        std::cout << "Stick shaker activated with intensity: " << intensity << std::endl;
        
        return StatusCode::OK;
    }
    
    StatusCode deactivateShaker(uint32_t ramp_time_ms) override {
        active_ = false;
        target_intensity_ = 0.0;
        ramp_duration_ms_ = ramp_time_ms;
        
        std::cout << "Stick shaker deactivated" << std::endl;
        
        return StatusCode::OK;
    }
    
    double getVibrationFeedback() const override {
        return current_intensity_ * vibration_amplitude_;
    }
    
private:
    bool enabled_;
    bool active_;
    ActuatorConfig config_;
    ActuatorStatus current_status_;
    
    double current_intensity_;
    double target_intensity_;
    double vibration_frequency_;
    double vibration_amplitude_;
    int pattern_type_;
    uint32_t ramp_duration_ms_;
    
    std::chrono::steady_clock::time_point activation_time_;
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;
};

// Factory implementations
std::unique_ptr<ActuatorInterface> ActuatorInterfaceFactory::createActuator(
    const ActuatorConfig& config) {
    
    switch (config.type) {
        case ActuatorType::STICK_PUSHER:
            return createStickPusher(config);
            
        case ActuatorType::STICK_SHAKER:
            return createStickShaker(config);
            
        case ActuatorType::ELEVATOR:
        case ActuatorType::AILERON:
        case ActuatorType::RUDDER:
        case ActuatorType::STABILIZER:
        case ActuatorType::SPOILER:
        case ActuatorType::FLAP:
        case ActuatorType::SLAT:
        case ActuatorType::LANDING_GEAR:
        case ActuatorType::WHEEL_BRAKE:
        case ActuatorType::THROTTLE:
        case ActuatorType::THRUST_REVERSER:
        case ActuatorType::CUSTOM:
            return std::make_unique<StandardControlSurfaceActuator>(config);

        default:
            return nullptr;
    }
}

std::unique_ptr<StickPusherInterface> ActuatorInterfaceFactory::createStickPusher(
    const ActuatorConfig& config) {
    
    // In production, this would create different implementations based on
    // hardware platform, bus type, etc.
    return std::make_unique<MockStickPusherInterface>();
}

std::unique_ptr<StickShakerInterface> ActuatorInterfaceFactory::createStickShaker(
    const ActuatorConfig& config) {
    
    // In production, this would create different implementations based on
    // hardware platform, bus type, etc.
    return std::make_unique<MockStickShakerInterface>();
}

} // namespace ap
