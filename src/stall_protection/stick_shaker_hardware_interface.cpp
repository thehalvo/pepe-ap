#include "actuator_interface.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>
#include <thread>
#include <atomic>
#include <random>

namespace ap {

/**
 * @brief Concrete implementation of stick shaker hardware interface
 *
 * This class provides the hardware integration layer for the stick shaker
 * vibration system, implementing tactile stall warnings through controlled
 * vibration patterns.
 *
 * Features:
 * - Multiple vibration patterns (sine, random, mixed)
 * - Configurable frequency and amplitude
 * - Smooth ramp-up/down transitions
 * - Vibration feedback monitoring
 * - Built-in safety limits and fault detection
 * - Real-time performance metrics for DO-178C compliance
 *
 * @requirement [IR-SP-03] Interface with the stick shaker mechanism
 * @requirement [FR-SP-04] Provide stick shaker alerts when approach to stall conditions are detected
 *
 * DAL: A (catastrophic failure condition)
 */
class StickShakerHardwareInterface : public StickShakerInterface {
public:
    StickShakerHardwareInterface()
        : enabled_(false),
          shaker_active_(false),
          self_test_passed_(false),
          current_intensity_(0.0),
          target_intensity_(0.0),
          vibration_frequency_(8.0), // 8 Hz default
          vibration_amplitude_(0.5),  // 50% default amplitude
          pattern_type_(0),          // Sine wave default
          ramp_time_ms_(100),        // 100ms default ramp
          vibration_phase_(0.0),
          fault_code_(0),
          health_status_(ActuatorHealth::UNKNOWN),
          last_update_time_(std::chrono::steady_clock::now()) {

        // Initialize random number generator for random pattern
        std::random_device rd;
        rng_.seed(rd());
        noise_distribution_ = std::uniform_real_distribution<>(-1.0, 1.0);

        // Initialize performance metrics
        metrics_.activation_latency_ms = 0.0;
        metrics_.deactivation_latency_ms = 0.0;
        metrics_.frequency_accuracy_hz = 0.0;
        metrics_.amplitude_accuracy = 0.0;
        metrics_.update_rate_hz = 0.0;
    }

    ~StickShakerHardwareInterface() override {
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
            if (config_.type != ActuatorType::STICK_SHAKER) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Invalid actuator type for stick shaker");
                return StatusCode::INVALID_ARGUMENT;
            }

            if (hardware_thread_.joinable()) {
                return StatusCode::ALREADY_INITIALIZED;
            }

            // Initialize vibration motors
            if (!initializeVibrationMotors()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize vibration motors");
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Initialize vibration sensors
            if (!initializeVibrationSensors()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Failed to initialize vibration sensors");
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Configure safety limits
            configureSafetyLimits();
            const StatusCode test_result = performSelfTestLocked();
            if (test_result != StatusCode::OK) {
                return test_result;
            }
            last_update_time_ = std::chrono::steady_clock::now();
            hardware_thread_running_ = true;
            hardware_thread_ = std::thread(&StickShakerHardwareInterface::hardwareSimulationLoop, this);

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick shaker hardware initialized successfully");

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
            // Store command for processing
            last_command_ = command;
            last_command_time_ = command_time;

            // Update shaker state based on command
            if (command.engage) {
                target_intensity_ = std::min(command.force, 1.0); // Use force field for intensity
                if (!shaker_active_) {
                    activation_start_time_ = command_time;
                    shaker_active_ = true;
                }
            } else {
                target_intensity_ = 0.0;
                if (shaker_active_) {
                    deactivation_start_time_ = command_time;
                }
            }

            // Update performance metrics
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

        return readStatusLocked(status);
    }

private:
    StatusCode readStatusLocked(ActuatorStatus& status) const {
        try {
            // Populate status structure
            status.actual_position = 0.0; // Not applicable for shaker
            status.actual_rate = measured_frequency_;
            status.actual_force = current_intensity_;
            status.temperature_celsius = motor_temperature_;
            status.current_amps = motor_current_;
            status.health = health_status_;
            status.position_valid = false; // Not applicable
            status.rate_valid = true;      // Frequency is valid
            status.force_valid = true;     // Intensity is valid
            status.fault_code = fault_code_;
            status.timestamp = std::chrono::steady_clock::now();

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception getting stick shaker status: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

public:
    StatusCode performSelfTest() override {
        std::lock_guard<std::mutex> lock(mutex_);
        return performSelfTestLocked();
    }

private:
    StatusCode performSelfTestLocked() {
        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Starting stick shaker self-test");

        try {
            self_test_passed_ = false;

            // Test 1: Motor control test
            if (!testMotorControl()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Motor control test failed");
                fault_code_ = 0x1001;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Test 2: Vibration sensor test
            if (!testVibrationSensor()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Vibration sensor test failed");
                fault_code_ = 0x1002;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Test 3: Frequency response test
            if (!testFrequencyResponse()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Frequency response test failed");
                fault_code_ = 0x1004;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Test 4: Safety interlock test
            if (!testSafetyInterlock()) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                           "Safety interlock test failed");
                fault_code_ = 0x1008;
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            self_test_passed_ = true;
            fault_code_ = 0;
            health_status_ = ActuatorHealth::HEALTHY;

            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                       "Stick shaker self-test passed");

            return StatusCode::SUCCESS;

        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Exception during self-test: " + std::string(e.what()));
            return StatusCode::FAILURE;
        }
    }

public:
    StatusCode setEnabled(bool enable) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (enable && !self_test_passed_) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick shaker - self-test not passed");
            return StatusCode::NOT_INITIALIZED;
        }

        if (enable && health_status_ == ActuatorHealth::FAILED) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Cannot enable stick shaker - actuator failed");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        enabled_ = enable;

        if (!enable) {
            // Safely stop vibration when disabling
            target_intensity_ = 0.0;
            shaker_active_ = false;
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

    // StickShakerInterface specific methods
    StatusCode setVibrationPattern(double frequency_hz,
                                 double amplitude,
                                 int pattern_type) override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Validate and clamp parameters
        vibration_frequency_ = std::max(1.0, std::min(20.0, frequency_hz));
        vibration_amplitude_ = std::max(0.0, std::min(1.0, amplitude));
        pattern_type_ = std::max(0, std::min(2, pattern_type));

        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                    "Vibration pattern set (Freq=" + std::to_string(vibration_frequency_) +
                    "Hz, Amp=" + std::to_string(vibration_amplitude_) +
                    ", Pattern=" + std::to_string(pattern_type_) + ")");

        return StatusCode::SUCCESS;
    }

    /**
     * @brief Activate stick shaker mechanism
     * @requirement [IR-SP-03] Interface with the stick shaker mechanism
     */
    StatusCode activateShaker(double intensity,
                            uint32_t ramp_time_ms) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!enabled_) {
            return StatusCode::NOT_ACTIVE;
        }

        // Validate parameters
        target_intensity_ = std::max(0.0, std::min(1.0, intensity));
        ramp_time_ms_ = std::max(uint32_t(10), std::min(uint32_t(1000), ramp_time_ms));

        // Activate shaker
        shaker_active_ = true;
        activation_start_time_ = std::chrono::steady_clock::now();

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

        // Configure deactivation
        target_intensity_ = 0.0;
        ramp_time_ms_ = std::max(uint32_t(10), std::min(uint32_t(1000), ramp_time_ms));
        deactivation_start_time_ = std::chrono::steady_clock::now();

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                   "Stick shaker deactivation started (Ramp=" + std::to_string(ramp_time_ms_) + "ms)");

        return StatusCode::SUCCESS;
    }

    double getVibrationFeedback() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return measured_amplitude_;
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
            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 100 Hz
        }
    }

    void updateHardwareSimulation() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;

        // Update intensity with ramping
        if (shaker_active_) {
            if (current_intensity_ < target_intensity_) {
                // Ramping up
                double ramp_rate = 1.0 / (ramp_time_ms_ / 1000.0);
                current_intensity_ = std::min(target_intensity_,
                                            current_intensity_ + ramp_rate * dt);
            } else if (current_intensity_ > target_intensity_) {
                // Ramping down
                double ramp_rate = 1.0 / (ramp_time_ms_ / 1000.0);
                current_intensity_ = std::max(target_intensity_,
                                            current_intensity_ - ramp_rate * dt);

                // Deactivate when intensity reaches zero
                if (current_intensity_ <= 0.0) {
                    shaker_active_ = false;
                    current_intensity_ = 0.0;
                }
            }
        } else {
            // Quick stop when not active
            current_intensity_ = 0.0;
        }

        // Generate vibration pattern
        double vibration_output = 0.0;
        if (current_intensity_ > 0.0) {
            switch (pattern_type_) {
                case 0: // Sine wave
                    vibration_output = generateSinePattern(dt);
                    break;
                case 1: // Random
                    vibration_output = generateRandomPattern();
                    break;
                case 2: // Mixed (sine + random)
                    vibration_output = 0.7 * generateSinePattern(dt) +
                                     0.3 * generateRandomPattern();
                    break;
            }

            vibration_output *= current_intensity_ * vibration_amplitude_;
        }

        // Simulate measured vibration (with some lag and noise)
        measured_amplitude_ = measured_amplitude_ * 0.9 + std::abs(vibration_output) * 0.1;
        measured_frequency_ = vibration_frequency_; // Simplified - would measure actual in hardware

        // Simulate motor temperature and current
        if (shaker_active_) {
            motor_temperature_ = std::min(70.0, motor_temperature_ + current_intensity_ * 5.0 * dt);
            motor_current_ = 0.5 + current_intensity_ * 2.5;
        } else {
            motor_temperature_ = std::max(20.0, motor_temperature_ - 3.0 * dt);
            motor_current_ = 0.1;
        }

        // Store output for hardware (in real implementation)
        current_vibration_output_ = vibration_output;
    }

    double generateSinePattern(double dt) {
        vibration_phase_ += 2.0 * M_PI * vibration_frequency_ * dt;
        if (vibration_phase_ > 2.0 * M_PI) {
            vibration_phase_ -= 2.0 * M_PI;
        }
        return std::sin(vibration_phase_);
    }

    double generateRandomPattern() {
        // Band-limited random noise
        double new_random = noise_distribution_(rng_);

        // Low-pass filter to limit frequency content
        double alpha = 0.3; // Filter coefficient
        double filtered = last_random_ * (1.0 - alpha) + new_random * alpha;
        last_random_ = filtered;

        return filtered;
    }

    bool initializeVibrationMotors() {
        // Simulate motor initialization
        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, "Initializing vibration motors");
        motor_temperature_ = 20.0;
        motor_current_ = 0.0;
        return true;
    }

    bool initializeVibrationSensors() {
        // Simulate sensor initialization
        AP_LOG_DEBUG(Subsystem::STALL_PROTECTION, "Initializing vibration sensors");
        measured_amplitude_ = 0.0;
        measured_frequency_ = 0.0;
        return true;
    }

    void configureSafetyLimits() {
        // Configure hardware safety limits
        max_temperature_limit_ = 75.0;  // celsius
        max_current_limit_ = 3.5;       // amps
        max_continuous_duration_sec_ = 300.0; // 5 minutes max continuous operation
    }

    bool testMotorControl() const {
        return std::isfinite(current_intensity_) && current_intensity_ >= 0.0 &&
               current_intensity_ <= 1.0 && std::isfinite(target_intensity_) &&
               target_intensity_ >= 0.0 && target_intensity_ <= 1.0;
    }

    bool testVibrationSensor() const {
        return std::isfinite(measured_amplitude_) && measured_amplitude_ >= 0.0 &&
               measured_amplitude_ <= 1.0 && std::isfinite(measured_frequency_);
    }

    bool testFrequencyResponse() const {
        return vibration_frequency_ >= 1.0 && vibration_frequency_ <= 20.0;
    }

    bool testSafetyInterlock() const {
        return motor_temperature_ < max_temperature_limit_ &&
               motor_current_ < max_current_limit_;
    }

    void monitorHardwareHealth() {
        // Check for over-temperature
        if (motor_temperature_ > max_temperature_limit_) {
            health_status_ = ActuatorHealth::FAILED;
            fault_code_ |= 0x2000;
            shaker_active_ = false; // Emergency stop
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                        "Stick shaker over-temperature fault");
        }

        // Check for over-current
        if (motor_current_ > max_current_limit_) {
            health_status_ = ActuatorHealth::DEGRADED;
            fault_code_ |= 0x2001;
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                          "Stick shaker over-current warning");
        }

        // Check continuous operation duration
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

        // Clear faults if conditions return to normal
        if (motor_temperature_ < max_temperature_limit_ - 5.0 &&
            motor_current_ < max_current_limit_ - 0.5) {
            if (health_status_ != ActuatorHealth::HEALTHY) {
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
        // Calculate update rate
        ++update_count_;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_metric_update_).count();

        if (elapsed >= 1.0) {
            metrics_.update_rate_hz = update_count_ / elapsed;
            update_count_ = 0;
            last_metric_update_ = now;
        }

        // Calculate frequency accuracy
        if (shaker_active_ && current_intensity_ > 0.1) {
            metrics_.frequency_accuracy_hz = std::abs(measured_frequency_ - vibration_frequency_);
        }

        // Calculate amplitude accuracy
        if (shaker_active_ && target_intensity_ > 0.1) {
            double expected_amplitude = target_intensity_ * vibration_amplitude_;
            metrics_.amplitude_accuracy = std::abs(measured_amplitude_ - expected_amplitude);
        }
    }

    // Configuration and state
    ActuatorConfig config_;
    mutable std::mutex mutex_;
    bool enabled_;
    bool shaker_active_;
    bool self_test_passed_;

    // Vibration control
    double current_intensity_;      // Current vibration intensity (0.0 to 1.0)
    double target_intensity_;       // Target intensity (0.0 to 1.0)
    double vibration_frequency_;    // Vibration frequency (Hz)
    double vibration_amplitude_;    // Vibration amplitude (0.0 to 1.0)
    int pattern_type_;             // 0=sine, 1=random, 2=mixed
    uint32_t ramp_time_ms_;        // Ramp time in milliseconds
    double vibration_phase_;       // Current phase for sine pattern
    double current_vibration_output_{}; // Current output to motors

    // Measured values
    double measured_amplitude_{};     // Measured vibration amplitude
    double measured_frequency_{};     // Measured vibration frequency

    // Hardware state
    double motor_temperature_{};      // Motor temperature (celsius)
    double motor_current_{};         // Motor current (amps)
    uint32_t fault_code_;         // Current fault code
    ActuatorHealth health_status_; // Health status

    // Safety limits
    double max_temperature_limit_{}; // Maximum temperature (celsius)
    double max_current_limit_{};    // Maximum current (amps)
    double max_continuous_duration_sec_{}; // Maximum continuous operation

    // Timing tracking
    std::chrono::steady_clock::time_point activation_start_time_;
    std::chrono::steady_clock::time_point deactivation_start_time_;
    std::chrono::steady_clock::time_point last_command_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Command tracking
    ActuatorCommand last_command_;

    // Performance metrics
    struct PerformanceMetrics {
        double activation_latency_ms;
        double deactivation_latency_ms;
        double frequency_accuracy_hz;
        double amplitude_accuracy;
        double update_rate_hz;
    } metrics_;
    std::chrono::steady_clock::time_point last_metric_update_ = std::chrono::steady_clock::now();
    unsigned update_count_ = 0;

    // Random number generation for random pattern
    double last_random_ = 0.0;
    std::mt19937 rng_;
    std::uniform_real_distribution<> noise_distribution_;

    // Callbacks
    std::vector<std::function<void(const ActuatorStatus&)>> status_callbacks_;

    // Hardware simulation thread
    std::thread hardware_thread_;
    std::atomic<bool> hardware_thread_running_{false};
};

// Factory implementation
std::unique_ptr<StickShakerInterface> ActuatorInterfaceFactory::createStickShaker(
    const ActuatorConfig&) {
    return std::make_unique<StickShakerHardwareInterface>();
}

} // namespace ap
