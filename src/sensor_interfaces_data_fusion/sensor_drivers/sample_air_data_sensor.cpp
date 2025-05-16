#include "sensor_interface.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <string>

namespace ap {

/**
 * @brief Sample air data sensor implementation
 * 
 * This is a simulated air data sensor for testing purposes.
 * 
 * DAL: B (hazardous failure condition)
 */
class SampleAirDataSensor : public AirDataSensor {
public:
    SampleAirDataSensor(const std::string& name, bool simulate_failures = false)
        : name_(name),
          simulate_failures_(simulate_failures),
          valid_(false),
          airspeed_(0.0),
          altitude_(0.0),
          aoa_(0.0),
          sideslip_(0.0),
          last_update_time_(std::chrono::steady_clock::now()),
          random_engine_(std::random_device{}()),
          normal_dist_(0.0, 1.0),
          failure_dist_(0.0, 1.0) {
    }
    
    ~SampleAirDataSensor() override = default;
    
    /**
     * @brief Initialize the sensor
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override {
        // In a real implementation, this would initialize hardware
        
        // Set initial values
        airspeed_ = 100.0;
        altitude_ = 5000.0;
        aoa_ = 2.0;
        sideslip_ = 0.0;
        
        valid_ = true;
        last_update_time_ = std::chrono::steady_clock::now();
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Read the sensor data
     * @return Status code indicating success or failure
     */
    StatusCode read() override {
        // In a real implementation, this would read from hardware
        
        // Simulate random variations
        airspeed_ += normal_dist_(random_engine_) * 0.5;   // 0.5 knots std dev
        altitude_ += normal_dist_(random_engine_) * 10.0;  // 10 feet std dev
        aoa_ += normal_dist_(random_engine_) * 0.1;        // 0.1 degree std dev
        sideslip_ += normal_dist_(random_engine_) * 0.1;   // 0.1 degree std dev
        
        // Limit to reasonable ranges
        airspeed_ = std::max(60.0, std::min(300.0, airspeed_));
        altitude_ = std::max(0.0, std::min(30000.0, altitude_));
        aoa_ = std::max(-10.0, std::min(20.0, aoa_));
        sideslip_ = std::max(-10.0, std::min(10.0, sideslip_));
        
        // Update the timestamp
        last_update_time_ = std::chrono::steady_clock::now();
        
        // Simulate random failures
        if (simulate_failures_ && failure_dist_(random_engine_) < 0.001) {
            valid_ = false;
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        
        valid_ = true;
        return StatusCode::OK;
    }
    
    /**
     * @brief Check if the sensor is valid
     * @return true if the sensor is valid, false otherwise
     */
    bool isValid() const override {
        return valid_;
    }
    
    /**
     * @brief Get the sensor name
     * @return Sensor name
     */
    std::string getName() const override {
        return name_;
    }
    
    /**
     * @brief Get the time of the last update
     * @return Time of the last update
     */
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    /**
     * @brief Get the airspeed
     * @return Airspeed in knots
     */
    Knots getAirspeed() const override {
        return airspeed_;
    }
    
    /**
     * @brief Get the altitude
     * @return Altitude in feet
     */
    Feet getAltitude() const override {
        return altitude_;
    }
    
    /**
     * @brief Get the angle of attack
     * @return Angle of attack in degrees
     */
    Degrees getAngleOfAttack() const override {
        return aoa_;
    }
    
    /**
     * @brief Get the sideslip angle
     * @return Sideslip angle in degrees
     */
    Degrees getSideslipAngle() const override {
        return sideslip_;
    }

private:
    std::string name_;
    bool simulate_failures_;
    bool valid_;
    
    // Sensor data
    Knots airspeed_;
    Feet altitude_;
    Degrees aoa_;
    Degrees sideslip_;
    
    // Timestamp
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Random number generation
    std::mt19937 random_engine_;
    std::normal_distribution<double> normal_dist_;
    std::uniform_real_distribution<double> failure_dist_;
};

/**
 * @brief Create a sample air data sensor
 * @param name Sensor name
 * @param simulate_failures Whether to simulate random failures
 * @return Unique pointer to the sensor
 */
std::unique_ptr<AirDataSensor> createSampleAirDataSensor(const std::string& name, bool simulate_failures = false) {
    return std::make_unique<SampleAirDataSensor>(name, simulate_failures);
}

} // namespace ap