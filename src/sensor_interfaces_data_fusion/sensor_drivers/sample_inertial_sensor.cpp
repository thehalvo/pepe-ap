#include "sensor_interface.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <string>

namespace ap {

/**
 * @brief Sample inertial sensor implementation
 * 
 * This is a simulated inertial sensor for testing purposes.
 * 
 * DAL: B (hazardous failure condition)
 */
class SampleInertialSensor : public InertialSensor {
public:
    SampleInertialSensor(const std::string& name, bool simulate_failures = false)
        : name_(name),
          simulate_failures_(simulate_failures),
          valid_(false),
          attitude_{{0.0, 0.0, 0.0}},
          pitch_rate_(0.0),
          roll_rate_(0.0),
          yaw_rate_(0.0),
          nx_(0.0),
          ny_(0.0),
          nz_(1.0),
          last_update_time_(std::chrono::steady_clock::now()),
          random_engine_(std::random_device{}()),
          normal_dist_(0.0, 1.0),
          failure_dist_(0.0, 1.0) {
    }
    
    ~SampleInertialSensor() override = default;
    
    /**
     * @brief Initialize the sensor
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override {
        // In a real implementation, this would initialize hardware
        
        // Set initial values
        attitude_.pitch = 0.0;
        attitude_.roll = 0.0;
        attitude_.yaw = 0.0;
        
        pitch_rate_ = 0.0;
        roll_rate_ = 0.0;
        yaw_rate_ = 0.0;
        
        nx_ = 0.0;
        ny_ = 0.0;
        nz_ = 1.0;
        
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
        
        // Calculate time delta
        auto current_time = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
        last_update_time_ = current_time;
        
        // Limit dt to a reasonable value
        if (dt > 0.1) {
            dt = 0.1; // Cap at 100ms
        } else if (dt < 0.001) {
            dt = 0.001; // At least 1ms
        }
        
        // Simulate random variations
        pitch_rate_ += normal_dist_(random_engine_) * 0.1;  // 0.1 deg/s std dev
        roll_rate_ += normal_dist_(random_engine_) * 0.1;   // 0.1 deg/s std dev
        yaw_rate_ += normal_dist_(random_engine_) * 0.1;    // 0.1 deg/s std dev
        
        nx_ += normal_dist_(random_engine_) * 0.01;         // 0.01 g std dev
        ny_ += normal_dist_(random_engine_) * 0.01;         // 0.01 g std dev
        nz_ += normal_dist_(random_engine_) * 0.01;         // 0.01 g std dev
        
        // Update attitude based on rates
        attitude_.pitch += pitch_rate_ * dt;
        attitude_.roll += roll_rate_ * dt;
        attitude_.yaw += yaw_rate_ * dt;
        
        // Normalize yaw to [0, 360) range
        while (attitude_.yaw >= 360.0) {
            attitude_.yaw -= 360.0;
        }
        while (attitude_.yaw < 0.0) {
            attitude_.yaw += 360.0;
        }
        
        // Add some sensor noise to attitude
        attitude_.pitch += normal_dist_(random_engine_) * 0.05;  // 0.05 deg std dev
        attitude_.roll += normal_dist_(random_engine_) * 0.05;   // 0.05 deg std dev
        attitude_.yaw += normal_dist_(random_engine_) * 0.1;     // 0.1 deg std dev
        
        // Limit to reasonable ranges
        pitch_rate_ = std::max(-20.0, std::min(20.0, pitch_rate_));
        roll_rate_ = std::max(-20.0, std::min(20.0, roll_rate_));
        yaw_rate_ = std::max(-20.0, std::min(20.0, yaw_rate_));
        
        nx_ = std::max(-2.0, std::min(2.0, nx_));
        ny_ = std::max(-2.0, std::min(2.0, ny_));
        nz_ = std::max(0.0, std::min(2.0, nz_));
        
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
     * @brief Get the attitude
     * @return Attitude (pitch, roll, yaw)
     */
    Attitude getAttitude() const override {
        return attitude_;
    }
    
    /**
     * @brief Get the angular rates
     * @return Angular rates in degrees per second
     */
    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }
    
    /**
     * @brief Get the accelerations
     * @return Accelerations in g
     */
    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }

private:
    std::string name_;
    bool simulate_failures_;
    bool valid_;
    
    // Sensor data
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_;
    double ny_;
    double nz_;
    
    // Timestamp
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Random number generation
    std::mt19937 random_engine_;
    std::normal_distribution<double> normal_dist_;
    std::uniform_real_distribution<double> failure_dist_;
};

/**
 * @brief Create a sample inertial sensor
 * @param name Sensor name
 * @param simulate_failures Whether to simulate random failures
 * @return Unique pointer to the sensor
 */
std::unique_ptr<InertialSensor> createSampleInertialSensor(const std::string& name, bool simulate_failures = false) {
    return std::make_unique<SampleInertialSensor>(name, simulate_failures);
}

} // namespace ap