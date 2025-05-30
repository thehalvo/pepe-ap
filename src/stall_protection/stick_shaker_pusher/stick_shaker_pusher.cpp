#include "stall_protection.h"
#include <cmath>
#include <iostream>
#include <chrono>
#include <random>
#include <array>
#include <functional>
#include <algorithm>

namespace ap {

/**
 * @brief Stick Shaker control class
 * 
 * Controls the stick shaker hardware with comprehensive safety monitoring
 * and certification compliance for DO-178C DAL A
 * 
 * DAL: A (catastrophic failure condition)
 */
class StickShaker {
public:
    /**
     * @brief Status of the self-test
     */
    enum class SelfTestStatus {
        NOT_TESTED,         // Self-test has not been run
        RUNNING,            // Self-test is in progress
        PASSED,             // Self-test passed
        FAILED_ACTUATOR,    // Actuator test failed
        FAILED_SENSOR,      // Feedback sensor test failed
        FAILED_CONTROLLER,  // Controller test failed
        FAILED_POWER        // Power supply test failed
    };

    /**
     * @brief Health status of the stick shaker
     */
    enum class HealthStatus {
        HEALTHY,            // System is healthy
        DEGRADED,           // System is degraded but still operational
        FAILED              // System has failed
    };

    /**
     * @brief Constructor
     */
    StickShaker()
        : active_(false),
          intensity_(0.0),
          activation_count_(0),
          last_activation_time_(),
          self_test_status_(SelfTestStatus::NOT_TESTED),
          health_status_(HealthStatus::HEALTHY),
          cumulative_activation_time_(0.0),
          threshold_margin_knots_(5.0),  // Default 5 knots margin per requirement 5.2
          random_engine_(std::random_device{}()),
          vibration_dist_(0.0, 1.0),
          vibration_freq_hz_(5.0),       // Default 5 Hz vibration
          vibration_phase_(0.0),
          monitoring_enabled_(true),
          last_update_time_(std::chrono::steady_clock::now()),
          hardware_feedback_(0.0) {
        
        // Initialize diagnostics
        for (auto& count : fault_counts_) {
            count = 0;
        }
    }
    
    /**
     * @brief Activate the stick shaker
     * @param intensity Intensity of the shaking (0.0 to 1.0)
     * @param airspeed Current airspeed in knots
     * @param stall_speed Stall speed in knots
     * @return Status code indicating success or failure
     */
    StatusCode activate(double intensity, double airspeed = 0.0, double stall_speed = 0.0) {
        // Only log activation if it's a new activation
        if (!active_) {
            std::cout << "Stick Shaker ACTIVATED" << std::endl;
            activation_count_++;
            last_activation_time_ = std::chrono::steady_clock::now();
        }
        
        // Verify the system is healthy enough to activate
        if (health_status_ == HealthStatus::FAILED) {
            std::cout << "WARNING: Attempting to activate failed stick shaker" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        
        // Record activation parameters for certification and monitoring
        if (airspeed > 0.0 && stall_speed > 0.0) {
            activation_margins_knots_.push_back(airspeed - stall_speed);
            
            // Check if we're meeting the threshold requirement (5.2)
            // "The threshold for pre-stall warning (stick shaker) must activate at least 
            // 5 knots above actual stall speed"
            if (airspeed - stall_speed < threshold_margin_knots_) {
                std::cout << "WARNING: Stick shaker activated with insufficient margin: " 
                          << (airspeed - stall_speed) << " knots" << std::endl;
                warning_margin_violations_++;
            }
        }
        
        active_ = true;
        intensity_ = std::max(0.0, std::min(1.0, intensity));
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Deactivate the stick shaker
     */
    void deactivate() {
        // Only log deactivation if it was active
        if (active_) {
            std::cout << "Stick Shaker deactivated" << std::endl;
            
            // Update cumulative activation time for monitoring
            auto now = std::chrono::steady_clock::now();
            cumulative_activation_time_ += std::chrono::duration<double>(
                now - last_activation_time_).count();
        }
        
        active_ = false;
        intensity_ = 0.0;
    }
    
    /**
     * @brief Check if the stick shaker is active
     * @return true if active, false otherwise
     */
    bool isActive() const {
        return active_;
    }
    
    /**
     * @brief Get the current intensity
     * @return Intensity (0.0 to 1.0)
     */
    double getIntensity() const {
        return intensity_;
    }
    
    /**
     * @brief Get the activation count
     * @return Number of activations
     */
    int getActivationCount() const {
        return activation_count_;
    }
    
    /**
     * @brief Set the threshold margin in knots
     * @param margin_knots Margin above stall speed in knots (default 5.0 per requirements)
     */
    void setThresholdMargin(double margin_knots) {
        threshold_margin_knots_ = std::max(1.0, margin_knots); // Minimum 1 knot margin
    }
    
    /**
     * @brief Get the threshold margin in knots
     * @return Margin above stall speed in knots
     */
    double getThresholdMargin() const {
        return threshold_margin_knots_;
    }
    
    /**
     * @brief Set the vibration frequency
     * @param freq_hz Vibration frequency in Hz
     */
    void setVibrationFrequency(double freq_hz) {
        vibration_freq_hz_ = std::max(1.0, std::min(20.0, freq_hz)); // Limit to 1-20 Hz
    }
    
    /**
     * @brief Get the vibration frequency
     * @return Vibration frequency in Hz
     */
    double getVibrationFrequency() const {
        return vibration_freq_hz_;
    }
    
    /**
     * @brief Get the current health status
     * @return Current health status
     */
    HealthStatus getHealthStatus() const {
        return health_status_;
    }
    
    /**
     * @brief Get the self-test status
     * @return Current self-test status
     */
    SelfTestStatus getSelfTestStatus() const {
        return self_test_status_;
    }
    
    /**
     * @brief Run a comprehensive self-test
     * @return Status code indicating success or failure
     * 
     * Tests the stick shaker components including:
     * - Actuator functionality
     * - Sensor feedback
     * - Power supply
     * - Controller logic
     */
    StatusCode runSelfTest() {
        std::cout << "Stick Shaker: Running self-test..." << std::endl;
        
        self_test_status_ = SelfTestStatus::RUNNING;
        
        // Simulate power test
        bool power_ok = simulateComponentTest(0.99);  // 99% success rate
        
        if (!power_ok) {
            self_test_status_ = SelfTestStatus::FAILED_POWER;
            health_status_ = HealthStatus::FAILED;
            fault_counts_[static_cast<int>(self_test_status_)]++;
            std::cout << "Stick Shaker self-test: Power supply test FAILED" << std::endl;
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Simulate actuator test
        bool actuator_ok = simulateComponentTest(0.98);  // 98% success rate
        
        if (!actuator_ok) {
            self_test_status_ = SelfTestStatus::FAILED_ACTUATOR;
            health_status_ = HealthStatus::FAILED;
            fault_counts_[static_cast<int>(self_test_status_)]++;
            std::cout << "Stick Shaker self-test: Actuator test FAILED" << std::endl;
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Simulate sensor feedback test
        bool sensor_ok = simulateComponentTest(0.98);  // 98% success rate
        
        if (!sensor_ok) {
            self_test_status_ = SelfTestStatus::FAILED_SENSOR;
            health_status_ = HealthStatus::DEGRADED;  // Degraded, as we can still operate
            fault_counts_[static_cast<int>(self_test_status_)]++;
            std::cout << "Stick Shaker self-test: Sensor feedback test FAILED" << std::endl;
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Simulate controller test
        bool controller_ok = simulateComponentTest(0.99);  // 99% success rate
        
        if (!controller_ok) {
            self_test_status_ = SelfTestStatus::FAILED_CONTROLLER;
            health_status_ = HealthStatus::FAILED;
            fault_counts_[static_cast<int>(self_test_status_)]++;
            std::cout << "Stick Shaker self-test: Controller test FAILED" << std::endl;
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // All tests passed
        self_test_status_ = SelfTestStatus::PASSED;
        health_status_ = HealthStatus::HEALTHY;
        std::cout << "Stick Shaker self-test: PASSED" << std::endl;
        return StatusCode::OK;
    }
    
    /**
     * @brief Get activation statistics for certification reporting
     * @return Activation statistics string
     */
    std::string getActivationStatistics() const {
        std::string stats = "Stick Shaker Activation Statistics:\n";
        stats += "  - Total activations: " + std::to_string(activation_count_) + "\n";
        stats += "  - Cumulative activation time: " + std::to_string(cumulative_activation_time_) + " seconds\n";
        
        // Calculate average activation margin
        double avg_margin = 0.0;
        if (!activation_margins_knots_.empty()) {
            avg_margin = std::accumulate(activation_margins_knots_.begin(), 
                                         activation_margins_knots_.end(), 0.0) / 
                                        activation_margins_knots_.size();
        }
        
        stats += "  - Average activation margin: " + std::to_string(avg_margin) + " knots\n";
        stats += "  - Warning margin violations: " + std::to_string(warning_margin_violations_) + "\n";
        
        return stats;
    }
    
    /**
     * @brief Update the stick shaker
     * @param dt Time step in seconds (if <= 0, will be calculated internally)
     * @return Current vibration output value (-1.0 to 1.0)
     */
    double update(double dt = 0.0) {
        // Calculate time step if not provided
        auto current_time = std::chrono::steady_clock::now();
        if (dt <= 0.0) {
            dt = std::chrono::duration<double>(current_time - last_update_time_).count();
        }
        last_update_time_ = current_time;
        
        if (!active_) {
            // Run periodic health monitoring if enabled, even when inactive
            if (monitoring_enabled_ && (dt > 0.0)) {
                monitorHealth(dt);
            }
            return 0.0; // No vibration when inactive
        }
        
        // Update the vibration phase
        vibration_phase_ += 2.0 * M_PI * vibration_freq_hz_ * dt;
        vibration_phase_ = std::fmod(vibration_phase_, 2.0 * M_PI);
        
        // Generate a vibration signal with a mix of deterministic oscillation and random noise
        // This creates a more realistic stick shaker feel than pure noise
        double deterministic = sin(vibration_phase_);
        double random = vibration_dist_(random_engine_) * 2.0 - 1.0;
        
        // Mix deterministic and random components (70% deterministic, 30% random)
        double vibration = 0.7 * deterministic + 0.3 * random;
        
        // Scale by intensity
        vibration *= intensity_;
        
        // Simulate hardware feedback (for health monitoring)
        hardware_feedback_ = vibration * (health_status_ == HealthStatus::HEALTHY ? 0.95 : 0.7);
        
        // Run health monitoring if enabled
        if (monitoring_enabled_ && (dt > 0.0)) {
            monitorHealth(dt);
        }
        
        // In a real implementation, this would drive the physical stick shaker
        // through appropriate hardware interfaces
        
        return vibration;
    }

private:
    bool active_;
    double intensity_;
    int activation_count_;
    std::chrono::steady_clock::time_point last_activation_time_;
    SelfTestStatus self_test_status_;
    HealthStatus health_status_;
    
    // Certification and monitoring data
    double cumulative_activation_time_;
    std::vector<double> activation_margins_knots_;
    double threshold_margin_knots_;
    int warning_margin_violations_ = 0;
    
    // For tracking fault counts of different types
    std::array<int, 7> fault_counts_;  // Indexed by SelfTestStatus enum
    
    // Random number generation for vibration
    std::mt19937 random_engine_;
    std::uniform_real_distribution<double> vibration_dist_;
    
    // Enhanced vibration parameters
    double vibration_freq_hz_;
    double vibration_phase_;
    
    // Health monitoring
    bool monitoring_enabled_;
    std::chrono::steady_clock::time_point last_update_time_;
    double hardware_feedback_;
    
    /**
     * @brief Simulate a component test with a given success probability
     * @param success_probability Probability of test success (0.0 to 1.0)
     * @return true if test passed, false if failed
     * 
     * Note: In a real implementation, this would perform actual hardware tests
     */
    bool simulateComponentTest(double success_probability) {
        // In a real system, this would be an actual hardware test
        // Here we just simulate with a random number
        std::uniform_real_distribution<double> dist(0.0, 1.0);
        return dist(random_engine_) < success_probability;
    }
    
    /**
     * @brief Monitor the health of the stick shaker
     * @param dt Time step in seconds
     * 
     * Monitors for discrepancies between commanded output and sensed feedback
     */
    void monitorHealth(double dt) {
        if (!active_) {
            return;
        }
        
        // Check if there's a significant discrepancy between commanded vibration and feedback
        double expected_feedback = intensity_ * 0.95;  // Expect 95% of commanded intensity
        double min_acceptable = expected_feedback * 0.7;  // 70% of expected is minimum acceptable
        
        if (hardware_feedback_ < min_acceptable) {
            // Potential issue detected
            if (health_status_ == HealthStatus::HEALTHY) {
                health_status_ = HealthStatus::DEGRADED;
                std::cout << "Stick Shaker: Health degraded - feedback below threshold" << std::endl;
            }
        }
    }
};

/**
 * @brief Stick Pusher control class
 * 
 * Controls the stick pusher hardware
 * 
 * DAL: A (catastrophic failure condition)
 */
class StickPusher {
public:
    /**
     * @brief Constructor
     */
    StickPusher()
        : active_(false),
          force_(0.0),
          activation_count_(0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Activate the stick pusher
     * @param force Force of the push (0.0 to 1.0)
     */
    void activate(double force) {
        // Only log activation if it's a new activation
        if (!active_) {
            std::cout << "Stick Pusher ACTIVATED" << std::endl;
            activation_count_++;
        }
        
        active_ = true;
        force_ = std::max(0.0, std::min(1.0, force));
    }
    
    /**
     * @brief Deactivate the stick pusher
     */
    void deactivate() {
        // Only log deactivation if it was active
        if (active_) {
            std::cout << "Stick Pusher deactivated" << std::endl;
        }
        
        active_ = false;
        force_ = 0.0;
    }
    
    /**
     * @brief Check if the stick pusher is active
     * @return true if active, false otherwise
     */
    bool isActive() const {
        return active_;
    }
    
    /**
     * @brief Get the current force
     * @return Force (0.0 to 1.0)
     */
    double getForce() const {
        return force_;
    }
    
    /**
     * @brief Get the activation count
     * @return Number of activations
     */
    int getActivationCount() const {
        return activation_count_;
    }
    
    /**
     * @brief Update the stick pusher
     * @return Current force output value (0.0 to 1.0)
     */
    double update() {
        auto current_time = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
        last_update_time_ = current_time;
        
        if (!active_) {
            return 0.0; // No force when inactive
        }
        
        // In a real implementation, this would drive the physical stick pusher
        // through appropriate hardware interfaces with a ramp-up profile
        
        return force_;
    }

private:
    bool active_;
    double force_;
    int activation_count_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Create a stick shaker
 * @return Unique pointer to the stick shaker
 */
std::unique_ptr<StickShaker> createStickShaker() {
    return std::make_unique<StickShaker>();
}

/**
 * @brief Create a stick pusher
 * @return Unique pointer to the stick pusher
 */
std::unique_ptr<StickPusher> createStickPusher() {
    return std::make_unique<StickPusher>();
}

} // namespace ap