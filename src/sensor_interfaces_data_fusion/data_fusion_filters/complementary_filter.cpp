#include "data_fusion.h"
#include "circular_angle_math.h"
#include "arinc429_aircraft_configuration_codec.h"
#include <algorithm>
#include <cmath>

namespace ap {

namespace {

double applyCircularComplementaryCorrection(double predicted_angle,
                                            double measured_angle,
                                            double alpha) {
    const double error = circularDifferenceDegrees(measured_angle, predicted_angle);
    return normalizeCircularDegrees(predicted_angle + (1.0 - alpha) * error);
}

}

ComplementaryFilter::ComplementaryFilter()
    : alpha_(0.98),
      initialized_(false),
      valid_(false) {
}

StatusCode ComplementaryFilter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset the filter state
    filtered_state_ = AircraftState{};
    
    initialized_ = true;
    valid_ = false;
    
    return StatusCode::OK;
}

void ComplementaryFilter::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset the filter state
    filtered_state_ = AircraftState{};
    
    valid_ = false;
}

StatusCode ComplementaryFilter::update(const SensorData& sensor_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if sensor data is valid
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.aoa_valid || !sensor_data.rates_valid ||
        !std::isfinite(sensor_data.state.heading) ||
        !std::isfinite(sensor_data.state.attitude.yaw) ||
        !std::isfinite(sensor_data.state.yaw_rate)) {
        valid_ = false;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    // If filter is not valid yet, initialize with current measurements
    if (!valid_) {
        filtered_state_ = sensor_data.state;
        filtered_state_.heading = normalizeCircularDegrees(sensor_data.state.heading);
        filtered_state_.timestamp = sensor_data.timestamp;
        valid_ = true;
        return StatusCode::OK;
    }

    if (sensor_data.timestamp <= filtered_state_.timestamp) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    const double dt = std::clamp(
        std::chrono::duration<double>(sensor_data.timestamp - filtered_state_.timestamp).count(),
        0.001, 0.1);
    
    // Complementary filter for attitude
    // Estimate new attitude based on gyro rates (high-pass filter)
    Attitude gyro_attitude;
    gyro_attitude.pitch = filtered_state_.attitude.pitch + filtered_state_.pitch_rate * dt;
    gyro_attitude.roll = filtered_state_.attitude.roll + filtered_state_.roll_rate * dt;
    const double yaw_change = filtered_state_.yaw_rate * dt;
    gyro_attitude.yaw = filtered_state_.attitude.yaw + yaw_change;
    
    // Combine gyro estimate with sensor data (low-pass filter for sensor data)
    filtered_state_.attitude.pitch = alpha_ * gyro_attitude.pitch + (1.0 - alpha_) * sensor_data.state.attitude.pitch;
    filtered_state_.attitude.roll = alpha_ * gyro_attitude.roll + (1.0 - alpha_) * sensor_data.state.attitude.roll;
    
    // Yaw and magnetic heading share gyro motion but have distinct references.
    filtered_state_.attitude.yaw = applyCircularComplementaryCorrection(
        gyro_attitude.yaw, sensor_data.state.attitude.yaw, alpha_);
    filtered_state_.heading = applyCircularComplementaryCorrection(
        filtered_state_.heading + yaw_change, sensor_data.state.heading, alpha_);
    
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
    arinc429_aircraft_configuration::copyConfiguration(
        sensor_data.state, filtered_state_);
    // Keep the stall schedule inputs together with the latest configuration.
    filtered_state_.mach_number = sensor_data.state.mach_number;
    filtered_state_.weight_kg = sensor_data.state.weight_kg;
    filtered_state_.weight_lbs = sensor_data.state.weight_lbs;
    filtered_state_.center_of_gravity_pct = sensor_data.state.center_of_gravity_pct;
    filtered_state_.cg_mac = sensor_data.state.cg_mac;
    filtered_state_.timestamp = sensor_data.timestamp;
    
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
