#include "actuator_interface.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>
#include <thread>
#include <atomic>

namespace ap {

/**
 * @brief Concrete implementation of stick pusher hardware interface
 *
 * This class provides the hardware integration layer for the stick pusher
 * actuator system, implementing force control, pilot override detection,
 * and safety monitoring.
 *
 * Features:
 * - Progressive force application with configurable profiles
 * - Pilot override detection with adaptive thresholds
 * - Force feedback measurement and monitoring
 * - Built-in safety limits and fault detection
 * - Real-time performance metrics for DO-178C compliance
 *
 * @requirement [IR-SP-04] Interface with the stick pusher mechanism or equivalent elevator override
 * @requirement [FR-SP-05] Initiate corrective pitch down commands via autopilot or direct elevator override
 * @requirement [DR-SP-02] Implement stick pusher force limits to allow pilot override
 *
 * DAL: A (catastrophic failure condition)
 */
class StickPusherHardwareInterface : public StickPusherInterface {
public:
    StickPusherHardwareInterface()
        : enabled_(false),
          pusher_active_(false),
          current_force_(0.0),
          target_force_(0.0),
          pilot_force_(0.0),
          force_rate_limit_(0.5), // 50% per second default
          max_force_limit_(0.8),  // 80% max force default
          pilot_override_threshold_(0.5),
          last_update_time_(std::chrono::steady_clock::now()),
          fault_code_(0),
          health_status_(ActuatorHealth::HEALTHY),
          self_test_passed_(false),
          force_modulation_active_(false),
          modulation_amplitude_(0.0),
          modulation_frequency_(0.0) {

        // Initialize force gradient with default values
        force_gradient_.damping_coefficient = 0.15;
        force_gradient_.centering_force = 0.2;
        force_gradient_.breakout_force = 0.1;
        force_gradient_.stall_warning_force_increase = 1.5;
        force_gradient_.stall_buffet_amplitude = 0.15;
        force_gradient_.stall_buffet_frequency_hz = 8.0;

        // Initialize performance metrics
        metrics_.command_latency_ms = 0.0;
        metrics_.force_response_time_ms = 0.0;
        metrics_.position_tracking_error = 0.0;
        metrics_.force_tracking_error = 0.0;
        metrics_.update_rate_hz = 0.0;

        // Initialize hardware simulation thread
        hardware_thread_running_ = true;
        hardware_thread_ = std::thread(&StickPusherHardwareInterface::hardwareSimulationLoop, this);
    }

    ~StickPusherHardwareInterface() override {
        // Stop hardware thread
        hardware_thread_running_ = false;
        if (hardware_thread_.joinable()) {
            hardware_thread_.join();
        }
    }

    // ActuatorInterface implementation
    StatusCode initialize(const ActuatorConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        try {
            config_ = config;

            // Validate configuration
            if (config_.type != ActuatorType::STICK_PUSHER) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Invalid actuator type for stick pusher");
                return StatusCode::INVALID_ARGUMENT;
            }

            // Initialize hardware-specific parameters
            force_rate_limit_ = config_.max_rate;
            max_force_limit_ = std::min(config_.max_force, 1.0);

            // Perform initial self-test
            StatusCode test_result = performSelfTest();
            if (test_result != StatusCode::SUCCESS) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Stick pusher self-test failed");
                return test_result;
            }

            // Initialize force feedback sensors
            if (!initializeForceSensors()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize force sensors");
                return StatusCode::HARDWARE_FAILURE;
            }

            // Initialize position encoders
            if (!initializePositionEncoders()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize position encoders");
                return StatusCode::HARDWARE_FAILURE;
            }

            // Configure safety limits
            configureSafetyLimits();

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick pusher hardware initialized successfully");

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception during stick pusher initialization: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ENABLED;
        }

        auto command_time = std::chrono::steady_clock::now();

        try {
            // Store command for processing
            last_command_ = command;
            last_command_time_ = command_time;

            // Update target force based on command
            if (command.engage) {
                target_force_ = std::min(command.force, max_force_limit_);
                pusher_active_ = true;
            } else {
                target_force_ = 0.0;
                pusher_active_ = false;
            }

            // Apply rate limiting to force changes
            applyForceRateLimit();

            // Send to hardware (simulated in this implementation)
            bool success = sendForceToHardware(current_force_);

            if (!success) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to send force command to hardware");
                return StatusCode::HARDWARE_FAILURE;
            }

            // Update performance metrics
            auto response_time = std::chrono::steady_clock::now();
            metrics_.command_latency_ms = std::chrono::duration<double, std::milli>(
                response_time - command_time).count();

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception sending stick pusher command: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        std::lock_guard<std::mutex> lock(mutex_);

        try {
            // Read current hardware state
            readHardwareState();

            // Populate status structure
            status.actual_position = current_position_;
            status.actual_rate = position_rate_;
            status.actual_force = current_force_;
            status.temperature_celsius = temperature_celsius_;
            status.current_amps = current_draw_amps_;
            status.health = health_status_;
            status.position_valid = position_valid_;
            status.rate_valid = true;
            status.force_valid = force_valid_;
            status.fault_code = fault_code_;
            status.timestamp = std::chrono::steady_clock::now();

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception getting stick pusher status: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode performSelfTest() override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Starting stick pusher self-test");

        try {
            self_test_passed_ = false;

            // Test 1: Force sensor calibration check
            if (!testForceSensorCalibration()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Force sensor calibration test failed");
                fault_code_ = 0x0001;
                return StatusCode::HARDWARE_FAILURE;
            }

            // Test 2: Position encoder test
            if (!testPositionEncoders()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Position encoder test failed");
                fault_code_ = 0x0002;
                return StatusCode::HARDWARE_FAILURE;
            }

            // Test 3: Actuator response test (small movement)
            if (!testActuatorResponse()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Actuator response test failed");
                fault_code_ = 0x0004;
                return StatusCode::HARDWARE_FAILURE;
            }

            // Test 4: Safety limit verification
            if (!verifySafetyLimits()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Safety limit verification failed");
                fault_code_ = 0x0008;
                return StatusCode::HARDWARE_FAILURE;
            }

            // Test 5: Communication bus integrity
            if (!testCommunicationBus()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Communication bus test failed");
                fault_code_ = 0x0010;
                return StatusCode::HARDWARE_FAILURE;
            }

            self_test_passed_ = true;
            fault_code_ = 0;
            health_status_ = ActuatorHealth::HEALTHY;

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick pusher self-test passed");

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception during self-test: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

    StatusCode setEnabled(bool enable) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (enable && !self_test_passed_) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick pusher - self-test not passed");
            return StatusCode::NOT_INITIALIZED;
        }

        if (enable && health_status_ == ActuatorHealth::FAILED) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick pusher - actuator failed");
            return StatusCode::HARDWARE_FAILURE;
        }

        enabled_ = enable;

        if (!enable) {
            // Safely disengage pusher when disabling
            target_force_ = 0.0;
            pusher_active_ = false;
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick pusher " + std::string(enable ? "enabled" : "disabled"));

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
        timing_metrics["command_latency_ms"] = metrics_.command_latency_ms;
        timing_metrics["force_response_time_ms"] = metrics_.force_response_time_ms;
        timing_metrics["update_rate_hz"] = metrics_.update_rate_hz;
        timing_metrics["position_tracking_error"] = metrics_.position_tracking_error;
        timing_metrics["force_tracking_error"] = metrics_.force_tracking_error;

        return timing_metrics;
    }

    // StickPusherInterface specific methods
    StatusCode setForceGradient(const ForceGradient& gradient) override {
        std::lock_guard<std::mutex> lock(mutex_);

        force_gradient_ = gradient;

        // Apply new gradient to hardware
        return applyForceGradientToHardware();
    }

    const ForceGradient& getForceGradient() const override {
        return force_gradient_;
    }

    /**
     * @brief Activate stick pusher mechanism with configurable force profile
     * @requirement [IR-SP-04] Interface with the stick pusher mechanism or equivalent elevator override
     * @requirement [DR-SP-02] Implement stick pusher force limits to allow pilot override
     */
    StatusCode activatePusher(double initial_force,
                            double ramp_rate,
                            double max_force) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ENABLED;
        }

        // Validate parameters
        initial_force = std::max(0.0, std::min(1.0, initial_force));
        max_force = std::max(initial_force, std::min(max_force_limit_, max_force));
        ramp_rate = std::max(0.1, std::min(2.0, ramp_rate));

        // Configure activation profile
        activation_profile_.initial_force = initial_force;
        activation_profile_.max_force = max_force;
        activation_profile_.ramp_rate = ramp_rate;
        activation_profile_.activation_time = std::chrono::steady_clock::now();

        // Start activation
        pusher_active_ = true;
        target_force_ = initial_force;

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick pusher activated (Initial force=" + std::to_string(initial_force) +
                   ", Max force=" + std::to_string(max_force) +
                   ", Ramp rate=" + std::to_string(ramp_rate) + ")");

        return StatusCode::SUCCESS;
    }

    StatusCode deactivatePusher(double release_rate) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!pusher_active_) {
            return StatusCode::SUCCESS;
        }

        // Configure deactivation profile
        deactivation_profile_.release_rate = std::max(0.1, std::min(2.0, release_rate));
        deactivation_profile_.deactivation_time = std::chrono::steady_clock::now();

        // Start deactivation
        target_force_ = 0.0;

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick pusher deactivation started (Release rate=" +
                   std::to_string(release_rate) + ")");

        return StatusCode::SUCCESS;
    }

    StatusCode applyForceModulation(double amplitude,
                                  double frequency_hz) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ENABLED;
        }

        // Validate parameters
        amplitude = std::max(0.0, std::min(0.5, amplitude)); // Limit to 50% modulation
        frequency_hz = std::max(1.0, std::min(20.0, frequency_hz)); // 1-20 Hz range

        // Configure modulation
        modulation_amplitude_ = amplitude;
        modulation_frequency_ = frequency_hz;
        force_modulation_active_ = (amplitude > 0.0);
        modulation_phase_ = 0.0;

        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                    "Force modulation " + std::string(force_modulation_active_ ? "enabled" : "disabled") +
                    " (Amplitude=" + std::to_string(amplitude) +
                    ", Frequency=" + std::to_string(frequency_hz) + "Hz)");

        return StatusCode::SUCCESS;
    }

    double getPilotForce() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return pilot_force_;
    }

    /**
     * @brief Detect if pilot is overriding the stick pusher
     * @requirement [IR-SP-04] Interface with stick pusher mechanism with pilot override detection
     * @requirement [DR-SP-02] Allow pilot override of stick pusher force
     */
    bool isPilotOverriding(double threshold) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Pilot is overriding if pulling back against pusher force
        // Negative pilot force means pulling back
        return (pilot_force_ < -threshold) && pusher_active_;
    }

private:
    // Hardware simulation and monitoring
    void hardwareSimulationLoop() {
        while (hardware_thread_running_) {
            {
                std::lock_guard<std::mutex> lock(mutex_);

                // Update hardware state
                updateHardwareSimulation();

                // Monitor for faults
                monitorHardwareHealth();

                // Notify callbacks
                notifyStatusCallbacks();

                // Update metrics
                updatePerformanceMetrics();
            }

            // Run at configured update rate
            std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50 Hz
        }
    }

    void updateHardwareSimulation() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;

        // Apply force rate limiting
        if (pusher_active_) {
            // Ramp up to target force
            double force_error = target_force_ - current_force_;
            double max_force_change = force_rate_limit_ * dt;

            if (std::abs(force_error) > max_force_change) {
                current_force_ += (force_error > 0 ? max_force_change : -max_force_change);
            } else {
                current_force_ = target_force_;
            }

            // Apply force modulation if active
            if (force_modulation_active_) {
                double modulation = modulation_amplitude_ *
                                  std::sin(2.0 * M_PI * modulation_frequency_ * modulation_phase_);
                current_force_ *= (1.0 + modulation);
                modulation_phase_ += dt;
            }

            // Update position based on force (simplified model)
            double force_to_position = current_force_ * 30.0; // 30 degrees at full force
            target_position_ = -force_to_position; // Negative for nose-down

        } else {
            // Release force when not active
            double release_rate = deactivation_profile_.release_rate;
            current_force_ = std::max(0.0, current_force_ - release_rate * dt);
            target_position_ = 0.0;
        }

        // Simulate position response with lag
        double position_error = target_position_ - current_position_;
        double position_rate_limit = 60.0; // degrees per second
        double max_position_change = position_rate_limit * dt;

        if (std::abs(position_error) > max_position_change) {
            position_rate_ = (position_error > 0 ? position_rate_limit : -position_rate_limit);
            current_position_ += position_rate_ * dt;
        } else {
            current_position_ = target_position_;
            position_rate_ = position_error / dt;
        }

        // Simulate pilot force feedback
        if (pusher_active_) {
            // Pilot feels the pusher force
            // Negative if pilot is pulling back against pusher
            pilot_force_ = -current_force_ * 0.8 + (std::rand() % 100 - 50) / 500.0;
        } else {
            pilot_force_ *= 0.95; // Decay when pusher not active
        }

        // Simulate temperature and current
        if (pusher_active_) {
            temperature_celsius_ = std::min(85.0, temperature_celsius_ + current_force_ * 10.0 * dt);
            current_draw_amps_ = 2.0 + current_force_ * 8.0;
        } else {
            temperature_celsius_ = std::max(20.0, temperature_celsius_ - 5.0 * dt);
            current_draw_amps_ = 0.5;
        }
    }

    void applyForceRateLimit() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();

        if (dt <= 0) return;

        double force_error = target_force_ - current_force_;
        double max_force_change = force_rate_limit_ * dt;

        if (std::abs(force_error) > max_force_change) {
            target_force_ = current_force_ +
                           (force_error > 0 ? max_force_change : -max_force_change);
        }
    }

    bool sendForceToHardware(double force) {
        // In real implementation, this would interface with actual hardware
        // For now, we simulate successful transmission
        return true;
    }

    void readHardwareState() {
        // In real implementation, this would read from actual sensors
        // Current state is maintained by the simulation loop
        position_valid_ = (health_status_ != ActuatorHealth::FAILED);
        force_valid_ = (health_status_ != ActuatorHealth::FAILED);
    }

    bool initializeForceSensors() {
        // Simulate force sensor initialization
        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, "Initializing force sensors");
        return true;
    }

    bool initializePositionEncoders() {
        // Simulate position encoder initialization
        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, "Initializing position encoders");
        return true;
    }

    void configureSafetyLimits() {
        // Configure hardware safety limits
        max_position_limit_ = 35.0;  // degrees
        max_temperature_limit_ = 90.0; // celsius
        max_current_limit_ = 12.0;    // amps
    }

    StatusCode applyForceGradientToHardware() {
        // In real implementation, this would configure hardware force feedback
        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                    "Applied force gradient to hardware");
        return StatusCode::SUCCESS;
    }

    // Self-test methods
    bool testForceSensorCalibration() {
        // Simulate force sensor calibration test
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    }

    bool testPositionEncoders() {
        // Simulate position encoder test
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    }

    bool testActuatorResponse() {
        // Simulate actuator response test
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        return true;
    }

    bool verifySafetyLimits() {
        // Verify safety limits are properly configured
        return (max_force_limit_ <= 1.0 &&
                max_position_limit_ > 0 &&
                max_temperature_limit_ > 0 &&
                max_current_limit_ > 0);
    }

    bool testCommunicationBus() {
        // Simulate communication bus test
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        return true;
    }

    void monitorHardwareHealth() {
        // Check for over-temperature
        if (temperature_celsius_ > max_temperature_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x0100;
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Stick pusher over-temperature fault");
        }

        // Check for over-current
        if (current_draw_amps_ > max_current_limit_) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x0200;
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                          "Stick pusher over-current warning");
        }

        // Check position limits
        if (std::abs(current_position_) > max_position_limit_) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x0400;
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                          "Stick pusher position limit exceeded");
        }

        // Clear faults if conditions return to normal
        if (temperature_celsius_ < max_temperature_limit_ - 5.0 &&
            current_draw_amps_ < max_current_limit_ - 1.0 &&
            std::abs(current_position_) < max_position_limit_ - 5.0) {
            if (health_status_ != ActuatorHealth::HEALTHY) {
                health_status_ = ActuatorHealth::HEALTHY;
                fault_code_ = 0;
                AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                           "Stick pusher health restored");
            }
        }
    }

    void notifyStatusCallbacks() {
        if (status_callbacks_.empty()) return;

        ActuatorStatus status;
        getStatus(status);

        for (const auto& callback : status_callbacks_) {
            callback(status);
        }
    }

    void updatePerformanceMetrics() {
        // Calculate update rate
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

        // Calculate tracking errors
        metrics_.position_tracking_error = std::abs(target_position_ - current_position_);
        metrics_.force_tracking_error = std::abs(target_force_ - current_force_);

        // Force response time (time to reach 90% of target)
        static auto force_change_start = std::chrono::steady_clock::now();
        static double last_target_force = 0.0;

        if (std::abs(target_force_ - last_target_force) > 0.1) {
            force_change_start = now;
            last_target_force = target_force_;
        } else if (std::abs(current_force_ - target_force_) < 0.1 * target_force_) {
            metrics_.force_response_time_ms = std::chrono::duration<double, std::milli>(
                now - force_change_start).count();
        }
    }

    // Configuration and state
    ActuatorConfig config_;
    mutable std::mutex mutex_;
    bool enabled_;
    bool pusher_active_;
    bool self_test_passed_;

    // Force control
    double current_force_;        // Current applied force (0.0 to 1.0)
    double target_force_;         // Target force (0.0 to 1.0)
    double pilot_force_;          // Pilot applied force (-1.0 to 1.0)
    double force_rate_limit_;     // Force change rate limit (units/sec)
    double max_force_limit_;      // Maximum allowed force
    double pilot_override_threshold_; // Threshold for pilot override detection

    // Position feedback
    double current_position_;     // Current position (degrees)
    double target_position_;      // Target position (degrees)
    double position_rate_;        // Position rate (deg/sec)
    bool position_valid_;         // Position sensor validity
    bool force_valid_;           // Force sensor validity

    // Hardware state
    double temperature_celsius_;  // Actuator temperature
    double current_draw_amps_;    // Current draw
    uint32_t fault_code_;        // Current fault code
    ActuatorHealth health_status_; // Health status

    // Safety limits
    double max_position_limit_;   // Maximum position (degrees)
    double max_temperature_limit_; // Maximum temperature (celsius)
    double max_current_limit_;    // Maximum current (amps)

    // Force gradient and modulation
    ForceGradient force_gradient_;
    bool force_modulation_active_;
    double modulation_amplitude_;
    double modulation_frequency_;
    double modulation_phase_;

    // Activation/deactivation profiles
    struct ActivationProfile {
        double initial_force;
        double max_force;
        double ramp_rate;
        std::chrono::steady_clock::time_point activation_time;
    } activation_profile_;

    struct DeactivationProfile {
        double release_rate;
        std::chrono::steady_clock::time_point deactivation_time;
    } deactivation_profile_;

    // Command tracking
    ActuatorCommand last_command_;
    std::chrono::steady_clock::time_point last_command_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Performance metrics
    struct PerformanceMetrics {
        double command_latency_ms;
        double force_response_time_ms;
        double position_tracking_error;
        double force_tracking_error;
        double update_rate_hz;
    } metrics_;

    // Callbacks
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;

    // Hardware simulation thread
    std::thread hardware_thread_;
    std::atomic<bool> hardware_thread_running_;
};

// Factory implementation
std::unique_ptr<StickPusherInterface> ActuatorInterfaceFactory::createStickPusher(
    const ActuatorConfig& config) {
    return std::make_unique<StickPusherHardwareInterface>();
}

} // namespace ap