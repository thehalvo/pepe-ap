#include "stall_protection.h"
#include <cmath>
#include <iostream>
#include <chrono>
#include <random>

namespace ap {

/**
 * @brief Stick Shaker control class
 * 
 * Controls the stick shaker hardware
 * 
 * DAL: A (catastrophic failure condition)
 */
class StickShaker {
public:
    /**
     * @brief Constructor
     */
    StickShaker()
        : active_(false),
          intensity_(0.0),
          activation_count_(0),
          random_engine_(std::random_device{}()),
          vibration_dist_(0.0, 1.0) {
    }
    
    /**
     * @brief Activate the stick shaker
     * @param intensity Intensity of the shaking (0.0 to 1.0)
     */
    void activate(double intensity) {
        // Only log activation if it's a new activation
        if (!active_) {
            std::cout << "Stick Shaker ACTIVATED" << std::endl;
            activation_count_++;
        }
        
        active_ = true;
        intensity_ = std::max(0.0, std::min(1.0, intensity));
    }
    
    /**
     * @brief Deactivate the stick shaker
     */
    void deactivate() {
        // Only log deactivation if it was active
        if (active_) {
            std::cout << "Stick Shaker deactivated" << std::endl;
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
     * @brief Update the stick shaker
     * @return Current vibration output value (-1.0 to 1.0)
     */
    double update() {
        if (!active_) {
            return 0.0; // No vibration when inactive
        }
        
        // Generate a random vibration signal
        double vibration = vibration_dist_(random_engine_) * 2.0 - 1.0;
        
        // Scale by intensity
        vibration *= intensity_;
        
        // In a real implementation, this would drive the physical stick shaker
        // through appropriate hardware interfaces
        
        return vibration;
    }

private:
    bool active_;
    double intensity_;
    int activation_count_;
    
    // Random number generation for vibration
    std::mt19937 random_engine_;
    std::uniform_real_distribution<double> vibration_dist_;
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