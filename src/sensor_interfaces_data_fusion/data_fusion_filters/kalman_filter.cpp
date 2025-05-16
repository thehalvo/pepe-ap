#include "data_fusion.h"
#include <cmath>
#include <iostream>

namespace ap {

KalmanFilter::KalmanFilter()
    : process_noise_(0.001),
      measurement_noise_(0.01),
      initialized_(false),
      valid_(false),
      last_update_time_(std::chrono::steady_clock::now()) {
    
    // Initialize state vector (in a real implementation, this would be proper matrices)
    // State vector: [pitch, roll, yaw, pitch_rate, roll_rate, yaw_rate, airspeed, altitude, aoa, sideslip]
    state_.resize(10, 0.0);
    
    // Initialize covariance matrix (diagonal elements)
    covariance_.resize(10, 1.0);
}

StatusCode KalmanFilter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset state and covariance
    std::fill(state_.begin(), state_.end(), 0.0);
    std::fill(covariance_.begin(), covariance_.end(), 1.0);
    
    initialized_ = true;
    valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

void KalmanFilter::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset state and covariance
    std::fill(state_.begin(), state_.end(), 0.0);
    std::fill(covariance_.begin(), covariance_.end(), 1.0);
    
    valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode KalmanFilter::update(const SensorData& sensor_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if sensor data is valid
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.aoa_valid || !sensor_data.rates_valid) {
        valid_ = false;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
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
    
    // If filter is not valid yet, initialize the state with current measurements
    if (!valid_) {
        state_[0] = sensor_data.state.attitude.pitch;
        state_[1] = sensor_data.state.attitude.roll;
        state_[2] = sensor_data.state.attitude.yaw;
        state_[3] = sensor_data.state.pitch_rate;
        state_[4] = sensor_data.state.roll_rate;
        state_[5] = sensor_data.state.yaw_rate;
        state_[6] = sensor_data.state.airspeed;
        state_[7] = sensor_data.state.altitude;
        state_[8] = sensor_data.state.angle_of_attack;
        state_[9] = sensor_data.state.sideslip_angle;
        
        valid_ = true;
        return StatusCode::OK;
    }
    
    // Prediction step
    
    // Update attitude based on angular rates
    state_[0] += state_[3] * dt; // pitch += pitch_rate * dt
    state_[1] += state_[4] * dt; // roll += roll_rate * dt
    state_[2] += state_[5] * dt; // yaw += yaw_rate * dt
    
    // Update covariance with process noise
    for (auto& cov : covariance_) {
        cov += process_noise_;
    }
    
    // Correct heading to be in [0, 360) range
    while (state_[2] >= 360.0) {
        state_[2] -= 360.0;
    }
    while (state_[2] < 0.0) {
        state_[2] += 360.0;
    }
    
    // Create measurement vector
    std::vector<double> measurement = {
        sensor_data.state.attitude.pitch,
        sensor_data.state.attitude.roll,
        sensor_data.state.attitude.yaw,
        sensor_data.state.pitch_rate,
        sensor_data.state.roll_rate,
        sensor_data.state.yaw_rate,
        sensor_data.state.airspeed,
        sensor_data.state.altitude,
        sensor_data.state.angle_of_attack,
        sensor_data.state.sideslip_angle
    };
    
    // Update step
    for (size_t i = 0; i < state_.size(); ++i) {
        // Kalman gain
        double k = covariance_[i] / (covariance_[i] + measurement_noise_);
        
        // Special handling for yaw to account for wrap-around
        if (i == 2) { // yaw index
            double yaw_error = measurement[i] - state_[i];
            
            // Normalize yaw error to [-180, 180] range
            if (yaw_error > 180.0) {
                yaw_error -= 360.0;
            } else if (yaw_error < -180.0) {
                yaw_error += 360.0;
            }
            
            // Update state with normalized error
            state_[i] += k * yaw_error;
            
            // Correct heading again to be in [0, 360) range
            while (state_[i] >= 360.0) {
                state_[i] -= 360.0;
            }
            while (state_[i] < 0.0) {
                state_[i] += 360.0;
            }
        } else {
            // Normal update for non-yaw states
            state_[i] += k * (measurement[i] - state_[i]);
        }
        
        // Update covariance
        covariance_[i] *= (1.0 - k);
    }
    
    // Update the filtered aircraft state
    filtered_state_.attitude.pitch = state_[0];
    filtered_state_.attitude.roll = state_[1];
    filtered_state_.attitude.yaw = state_[2];
    filtered_state_.pitch_rate = state_[3];
    filtered_state_.roll_rate = state_[4];
    filtered_state_.yaw_rate = state_[5];
    filtered_state_.airspeed = state_[6];
    filtered_state_.altitude = state_[7];
    filtered_state_.angle_of_attack = state_[8];
    filtered_state_.sideslip_angle = state_[9];
    
    return StatusCode::OK;
}

AircraftState KalmanFilter::getFilteredState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_state_;
}

bool KalmanFilter::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && valid_;
}

void KalmanFilter::setProcessNoise(double process_noise) {
    std::lock_guard<std::mutex> lock(mutex_);
    process_noise_ = process_noise;
}

void KalmanFilter::setMeasurementNoise(double measurement_noise) {
    std::lock_guard<std::mutex> lock(mutex_);
    measurement_noise_ = measurement_noise;
}

} // namespace ap