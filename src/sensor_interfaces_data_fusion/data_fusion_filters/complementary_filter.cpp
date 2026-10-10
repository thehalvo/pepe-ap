#include "data_fusion.h"
#include <cmath>
#include <iostream>

namespace ap {

ComplementaryFilter::ComplementaryFilter()
    : alpha_(0.98),
      initialized_(false),
      valid_(false),
      last_update_time_(std::chrono::steady_clock::now()) {
}

StatusCode ComplementaryFilter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset the filter state
    filtered_state_ = AircraftState{};
    
    initialized_ = true;
    valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

void ComplementaryFilter::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset the filter state
    filtered_state_ = AircraftState{};
    
    valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode ComplementaryFilter::update(const SensorData& sensor_data) {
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
    
    // If filter is not valid yet, initialize with current measurements
    if (!valid_) {
        filtered_state_ = sensor_data.state;
        valid_ = true;
        return StatusCode::OK;
    }
    
    // Complementary filter for attitude
    // Estimate new attitude based on gyro rates (high-pass filter)
    Attitude gyro_attitude;
    gyro_attitude.pitch = filtered_state_.attitude.pitch + filtered_state_.pitch_rate * dt;
    gyro_attitude.roll = filtered_state_.attitude.roll + filtered_state_.roll_rate * dt;
    gyro_attitude.yaw = filtered_state_.attitude.yaw + filtered_state_.yaw_rate * dt;
    
    // Correct heading to be in [0, 360) range
    while (gyro_attitude.yaw >= 360.0) {
        gyro_attitude.yaw -= 360.0;
    }
    while (gyro_attitude.yaw < 0.0) {
        gyro_attitude.yaw += 360.0;
    }
    
    // Combine gyro estimate with sensor data (low-pass filter for sensor data)
    filtered_state_.attitude.pitch = alpha_ * gyro_attitude.pitch + (1.0 - alpha_) * sensor_data.state.attitude.pitch;
    filtered_state_.attitude.roll = alpha_ * gyro_attitude.roll + (1.0 - alpha_) * sensor_data.state.attitude.roll;
    
    // Special handling for yaw to account for wrap-around
    double yaw_error = sensor_data.state.attitude.yaw - gyro_attitude.yaw;
    
    // Normalize yaw error to [-180, 180] range
    if (yaw_error > 180.0) {
        yaw_error -= 360.0;
    } else if (yaw_error < -180.0) {
        yaw_error += 360.0;
    }
    
    // Apply complementary filter to yaw
    filtered_state_.attitude.yaw = gyro_attitude.yaw + (1.0 - alpha_) * yaw_error;
    
    // Correct heading again to be in [0, 360) range
    while (filtered_state_.attitude.yaw >= 360.0) {
        filtered_state_.attitude.yaw -= 360.0;
    }
    while (filtered_state_.attitude.yaw < 0.0) {
        filtered_state_.attitude.yaw += 360.0;
    }

    filtered_state_.heading = sensor_data.state.heading;
    
    // Apply complementary filter to other state variables
    filtered_state_.pitch_rate = alpha_ * filtered_state_.pitch_rate + (1.0 - alpha_) * sensor_data.state.pitch_rate;
    filtered_state_.roll_rate = alpha_ * filtered_state_.roll_rate + (1.0 - alpha_) * sensor_data.state.roll_rate;
    filtered_state_.yaw_rate = alpha_ * filtered_state_.yaw_rate + (1.0 - alpha_) * sensor_data.state.yaw_rate;
    
    filtered_state_.nx = alpha_ * filtered_state_.nx + (1.0 - alpha_) * sensor_data.state.nx;
    filtered_state_.ny = alpha_ * filtered_state_.ny + (1.0 - alpha_) * sensor_data.state.ny;
    filtered_state_.nz = alpha_ * filtered_state_.nz + (1.0 - alpha_) * sensor_data.state.nz;
    
    filtered_state_.airspeed = alpha_ * filtered_state_.airspeed + (1.0 - alpha_) * sensor_data.state.airspeed;
    filtered_state_.altitude = alpha_ * filtered_state_.altitude + (1.0 - alpha_) * sensor_data.state.altitude;
    filtered_state_.angle_of_attack = alpha_ * filtered_state_.angle_of_attack + (1.0 - alpha_) * sensor_data.state.angle_of_attack;
    filtered_state_.sideslip_angle = alpha_ * filtered_state_.sideslip_angle + (1.0 - alpha_) * sensor_data.state.sideslip_angle;
    
    return StatusCode::OK;
}

AircraftState ComplementaryFilter::getFilteredState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_state_;
}

bool ComplementaryFilter::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && valid_;
}

void ComplementaryFilter::setTimeConstant(double time_constant) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Convert time constant to alpha
    // Alpha = time_constant / (time_constant + dt)
    // For simplicity, assume dt = 0.02 (50Hz)
    double dt = 0.02;
    alpha_ = time_constant / (time_constant + dt);
    
    // Limit alpha to [0, 1] range
    alpha_ = std::max(0.0, std::min(1.0, alpha_));
}

} // namespace ap
