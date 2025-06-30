#include "sensor_interface.h"
#include <random>
#include <chrono>
#include <cmath>

namespace ap {

/**
 * @brief Sample radio altimeter sensor implementation for testing and simulation
 * 
 * Provides simulated radio altitude measurements with realistic noise and
 * characteristics for DO-178C compliance testing.
 * 
 * DAL: A (catastrophic failure condition - critical for landing safety)
 */
class SampleRadioAltimeterSensor : public RadioAltimeterSensor {
public:
    SampleRadioAltimeterSensor(const std::string& name = "RadioAltimeter-1") 
        : name_(name)
        , initialized_(false)
        , valid_(true)
        , simulated_radio_altitude_(500.0)  // Start at 500 ft AGL
        , simulated_altitude_rate_(0.0)
        , decision_height_(200.0)  // Default decision height
        , generator_(std::chrono::steady_clock::now().time_since_epoch().count()) {
        last_update_time_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        valid_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Update timestamp
        last_update_time_ = std::chrono::steady_clock::now();
        
        // Simulate realistic radio altitude changes (approach simulation)
        updateSimulatedAltitude();
        
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    Feet getRadioAltitude() const override {
        // Add small amount of realistic noise (±1 ft typical for radio altimeter)
        std::normal_distribution<double> noise_dist(0.0, 0.5);
        return simulated_radio_altitude_ + noise_dist(generator_);
    }
    
    double getRadioAltitudeRate() const override {
        // Convert ft/s to ft/min and add small noise
        std::normal_distribution<double> noise_dist(0.0, 5.0);  // ±5 ft/min noise
        return (simulated_altitude_rate_ * 60.0) + noise_dist(generator_);
    }
    
    bool isInValidRange() const override {
        // Radio altimeter typically valid from 0-2500 ft AGL
        return simulated_radio_altitude_ >= 0.0 && simulated_radio_altitude_ <= 2500.0;
    }
    
    double getMeasurementConfidence() const override {
        // Higher confidence at lower altitudes, reduced confidence near limits
        if (!isInValidRange()) {
            return 0.0;
        }
        
        if (simulated_radio_altitude_ > 2000.0) {
            return 0.7;  // Reduced confidence near upper limit
        } else if (simulated_radio_altitude_ < 10.0) {
            return 0.8;  // Reduced confidence very close to ground
        } else {
            return 1.0;  // Full confidence in normal operating range
        }
    }
    
    bool isAtDecisionHeight(Feet decision_height) const override {
        return simulated_radio_altitude_ <= decision_height;
    }
    
    bool getGroundProximityWarning() const override {
        // Trigger ground proximity warning if below 50 ft and descending
        return (simulated_radio_altitude_ < 50.0) && (simulated_altitude_rate_ < -1.0);
    }
    
    // Configuration methods for testing
    void setSimulatedAltitude(Feet altitude) {
        simulated_radio_altitude_ = altitude;
    }
    
    void setSimulatedAltitudeRate(double rate_ft_per_sec) {
        simulated_altitude_rate_ = rate_ft_per_sec;
    }
    
    void setDecisionHeight(Feet decision_height) {
        decision_height_ = decision_height;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }

private:
    void updateSimulatedAltitude() {
        // Simulate a realistic approach pattern
        static auto last_update = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update);
        double dt_sec = dt_ms.count() / 1000.0;
        last_update = now;
        
        // Simulate descent during approach
        static double descent_phase = 0.0;
        descent_phase += dt_sec * 0.1;  // Slow progression through approach
        
        if (simulated_radio_altitude_ > 10.0) {
            // Simulate approach descent: start at 500 ft, descend to landing
            double target_altitude = 500.0 * std::exp(-descent_phase * 0.5);
            if (target_altitude < 10.0) target_altitude = 10.0;
            
            // Calculate descent rate to reach target
            double altitude_error = simulated_radio_altitude_ - target_altitude;
            simulated_altitude_rate_ = -altitude_error * 0.1;  // Proportional descent
            
            // Limit descent rate to realistic values (-10 ft/s max)
            simulated_altitude_rate_ = std::max(simulated_altitude_rate_, -10.0);
            simulated_altitude_rate_ = std::min(simulated_altitude_rate_, 0.0);
            
            // Update altitude
            simulated_radio_altitude_ += simulated_altitude_rate_ * dt_sec;
            
            // Add small random variations for realism
            std::normal_distribution<double> variation_dist(0.0, 0.1);
            simulated_radio_altitude_ += variation_dist(generator_);
        } else {
            // On ground or very low - stabilize
            simulated_altitude_rate_ = 0.0;
            simulated_radio_altitude_ = std::max(0.0, simulated_radio_altitude_);
        }
    }
    
    std::string name_;
    bool initialized_;
    bool valid_;
    double simulated_radio_altitude_;   // ft AGL
    double simulated_altitude_rate_;    // ft/s (negative = descending)
    Feet decision_height_;              // ft AGL
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Random number generation for simulation
    mutable std::default_random_engine generator_;
};

} // namespace ap