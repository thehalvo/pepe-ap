#include "enhanced_sensor_models.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <Eigen/Dense>

namespace ap {
namespace test {

// --------------------- EnhancedAirDataSensor Implementation ---------------------

EnhancedAirDataSensor::EnhancedAirDataSensor() : MockAirDataSensor() {
    // Initialize with clean state
}

StatusCode EnhancedAirDataSensor::read() {
    // Call base class read first
    StatusCode status = MockAirDataSensor::read();
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    // Get current raw data from base class getters
    AirData raw_data;
    raw_data.indicated_airspeed = getAirspeed();
    raw_data.pressure_altitude = getAltitude();
    raw_data.angle_of_attack = getAngleOfAttack();
    raw_data.angle_of_sideslip = getSideslipAngle();
    
    // Apply latency if configured
    if (latency_ms_ > 0.0) {
        // Add current data to queue with timestamp
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            data_queue_.push_back({raw_data, std::chrono::steady_clock::now()});
        }
        
        // Determine when to return data (with jitter)
        double actual_latency_ms = latency_ms_;
        if (jitter_ms_ > 0.0) {
            actual_latency_ms += normal_dist_(gen_) * jitter_ms_;
            actual_latency_ms = std::max(0.0, actual_latency_ms); // Ensure non-negative
        }
        
        // Convert to steady_clock duration
        auto latency_duration = std::chrono::milliseconds(static_cast<long>(actual_latency_ms));
        auto threshold_time = std::chrono::steady_clock::now() - latency_duration;
        
        // Find oldest data that meets the latency requirement
        AirData delayed_data = raw_data; // Default if queue is empty
        
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            // Remove old entries and find the appropriate one
            while (!data_queue_.empty() && data_queue_.front().second <= threshold_time) {
                delayed_data = data_queue_.front().first;
                data_queue_.pop_front();
            }
            
            // Prevent queue from growing too large
            const size_t MAX_QUEUE_SIZE = 100;
            while (data_queue_.size() > MAX_QUEUE_SIZE) {
                data_queue_.pop_front();
            }
        }
        
        raw_data = delayed_data;
    }
    
    // Apply error models to each component
    AirData modified_data = raw_data;
    
    // Update time-dependent errors for all parameters
    for (auto& [parameter, errors] : error_models_) {
        updateTimeBasedErrors(parameter);
    }
    
    // Apply all error models to each parameter
    modified_data.indicated_airspeed = applyErrorModels("indicated_airspeed", raw_data.indicated_airspeed);
    modified_data.calibrated_airspeed = applyErrorModels("calibrated_airspeed", raw_data.calibrated_airspeed);
    modified_data.true_airspeed = applyErrorModels("true_airspeed", raw_data.true_airspeed);
    modified_data.mach = applyErrorModels("mach", raw_data.mach);
    modified_data.pressure_altitude = applyErrorModels("pressure_altitude", raw_data.pressure_altitude);
    modified_data.barometric_altitude = applyErrorModels("barometric_altitude", raw_data.barometric_altitude);
    modified_data.vertical_speed = applyErrorModels("vertical_speed", raw_data.vertical_speed);
    modified_data.angle_of_attack = applyErrorModels("angle_of_attack", raw_data.angle_of_attack);
    modified_data.angle_of_sideslip = applyErrorModels("angle_of_sideslip", raw_data.angle_of_sideslip);
    modified_data.static_pressure = applyErrorModels("static_pressure", raw_data.static_pressure);
    modified_data.dynamic_pressure = applyErrorModels("dynamic_pressure", raw_data.dynamic_pressure);
    modified_data.total_temperature = applyErrorModels("total_temperature", raw_data.total_temperature);
    modified_data.static_temperature = applyErrorModels("static_temperature", raw_data.static_temperature);

    // Update timestamp
    modified_data.timestamp = std::chrono::system_clock::now();

    // Store processed data
    processed_air_data_ = modified_data;

    return StatusCode::SUCCESS;
}

AirData EnhancedAirDataSensor::getAirData() const {
    return processed_air_data_;
}

void EnhancedAirDataSensor::configureError(const std::string& parameter, ErrorType error_type, double error_magnitude) {
    ErrorModel model;
    model.type = error_type;
    model.magnitude = error_magnitude;
    model.reference_value = 0.0;
    model.accumulated_drift = 0.0;
    model.last_update_time = std::chrono::steady_clock::now();
    
    // Add to error models for this parameter
    error_models_[parameter].push_back(model);
}

void EnhancedAirDataSensor::configureLatency(double latency_ms, double jitter_ms) {
    latency_ms_ = latency_ms;
    jitter_ms_ = jitter_ms;
}

void EnhancedAirDataSensor::setEnvironmentalTemperature(double temperature_C) {
    environmental_temperature_C_ = temperature_C;
}

void EnhancedAirDataSensor::resetErrorModels() {
    error_models_.clear();
    latency_ms_ = 0.0;
    jitter_ms_ = 0.0;
    
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        data_queue_.clear();
    }
}

double EnhancedAirDataSensor::applyErrorModels(const std::string& parameter, double value) {
    // Get error models for this parameter
    auto it = error_models_.find(parameter);
    if (it == error_models_.end()) {
        return value; // No error models for this parameter
    }
    
    double modified_value = value;
    
    // Apply each error model
    for (const auto& model : it->second) {
        switch (model.type) {
            case ErrorType::BIAS:
                // Add constant bias
                modified_value += model.magnitude;
                break;
                
            case ErrorType::SCALE_FACTOR:
                // Apply multiplicative error
                modified_value *= (1.0 + model.magnitude);
                break;
                
            case ErrorType::QUANTIZATION:
                // Apply quantization
                modified_value = applyQuantization(modified_value, model.magnitude);
                break;
                
            case ErrorType::NOISE:
                // Add random noise
                modified_value += normal_dist_(gen_) * model.magnitude;
                break;
                
            case ErrorType::CROSS_COUPLING:
                // Cross-coupling not implemented directly here - would need references to other parameters
                break;
                
            case ErrorType::TEMPERATURE:
                // Temperature-dependent error
                modified_value += model.magnitude * (environmental_temperature_C_ - model.reference_value);
                break;
                
            case ErrorType::DRIFT:
                // Time-dependent drift (accumulated in updateTimeBasedErrors)
                modified_value += model.accumulated_drift;
                break;
                
            case ErrorType::HYSTERESIS:
                // Value-based hysteresis (simplified)
                if (std::abs(modified_value - model.reference_value) < model.magnitude) {
                    modified_value = model.reference_value;
                }
                break;
                
            default:
                // Other error types handled elsewhere
                break;
        }
    }
    
    return modified_value;
}

double EnhancedAirDataSensor::applyQuantization(double value, double quant_step) {
    return std::round(value / quant_step) * quant_step;
}

void EnhancedAirDataSensor::updateTimeBasedErrors(const std::string& parameter) {
    auto it = error_models_.find(parameter);
    if (it == error_models_.end()) {
        return; // No error models for this parameter
    }
    
    auto now = std::chrono::steady_clock::now();
    
    // Update each time-based error model
    for (auto& model : it->second) {
        if (model.type == ErrorType::DRIFT) {
            // Time elapsed since last update in seconds
            double dt = std::chrono::duration<double>(now - model.last_update_time).count();
            
            // Add random walk drift
            model.accumulated_drift += normal_dist_(gen_) * model.magnitude * std::sqrt(dt);
            
            // Update last update time
            model.last_update_time = now;
        }
        else if (model.type == ErrorType::HYSTERESIS) {
            // Update reference value for hysteresis
            // In a real implementation, this would store the last value for comparison
        }
    }
}

// --------------------- EnhancedInertialSensor Implementation ---------------------

EnhancedInertialSensor::EnhancedInertialSensor() : MockInertialSensor() {
    // Initialize with clean state
}

StatusCode EnhancedInertialSensor::read() {
    // Call base class read first
    StatusCode status = MockInertialSensor::read();
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    InertialData raw_data;
    Attitude attitude = getAttitude();
    raw_data.pitch = attitude.pitch;
    raw_data.roll = attitude.roll;
    raw_data.yaw = attitude.yaw;

    DegreesPerSecond pitch_rate, roll_rate, yaw_rate;
    getAngularRates(pitch_rate, roll_rate, yaw_rate);
    raw_data.pitch_rate = pitch_rate;
    raw_data.roll_rate = roll_rate;
    raw_data.yaw_rate = yaw_rate;

    double nx, ny, nz;
    getAccelerations(nx, ny, nz);
    raw_data.x_acceleration = nx;
    raw_data.y_acceleration = ny;
    raw_data.z_acceleration = nz;
    
    // Apply latency if configured
    if (latency_ms_ > 0.0) {
        // Add current data to queue with timestamp
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            data_queue_.push_back({raw_data, std::chrono::steady_clock::now()});
        }
        
        // Determine when to return data (with jitter)
        double actual_latency_ms = latency_ms_;
        if (jitter_ms_ > 0.0) {
            actual_latency_ms += normal_dist_(gen_) * jitter_ms_;
            actual_latency_ms = std::max(0.0, actual_latency_ms); // Ensure non-negative
        }
        
        // Convert to steady_clock duration
        auto latency_duration = std::chrono::milliseconds(static_cast<long>(actual_latency_ms));
        auto threshold_time = std::chrono::steady_clock::now() - latency_duration;
        
        // Find oldest data that meets the latency requirement
        InertialData delayed_data = raw_data; // Default if queue is empty
        
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            // Remove old entries and find the appropriate one
            while (!data_queue_.empty() && data_queue_.front().second <= threshold_time) {
                delayed_data = data_queue_.front().first;
                data_queue_.pop_front();
            }
            
            // Prevent queue from growing too large
            const size_t MAX_QUEUE_SIZE = 100;
            while (data_queue_.size() > MAX_QUEUE_SIZE) {
                data_queue_.pop_front();
            }
        }
        
        raw_data = delayed_data;
    }
    
    InertialData modified_data = raw_data;

    modified_data.pitch = applyErrorModels("pitch", raw_data.pitch);
    modified_data.roll = applyErrorModels("roll", raw_data.roll);
    modified_data.yaw = applyErrorModels("yaw", raw_data.yaw);
    modified_data.pitch_rate = applyErrorModels("pitch_rate", raw_data.pitch_rate);
    modified_data.roll_rate = applyErrorModels("roll_rate", raw_data.roll_rate);
    modified_data.yaw_rate = applyErrorModels("yaw_rate", raw_data.yaw_rate);
    modified_data.x_acceleration = applyErrorModels("x_acceleration", raw_data.x_acceleration);
    modified_data.y_acceleration = applyErrorModels("y_acceleration", raw_data.y_acceleration);
    modified_data.z_acceleration = applyErrorModels("z_acceleration", raw_data.z_acceleration);
    modified_data.latitude = applyErrorModels("latitude", raw_data.latitude);
    modified_data.longitude = applyErrorModels("longitude", raw_data.longitude);
    modified_data.ground_speed = applyErrorModels("ground_speed", raw_data.ground_speed);
    modified_data.ground_track = applyErrorModels("ground_track", raw_data.ground_track);

    applyGSensitivityErrors(modified_data);
    applyAlignmentErrors(modified_data);
    
    // Calculate time step for random walk
    static std::chrono::steady_clock::time_point last_time = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_time).count();
    last_time = now;
    
    // Apply random walk errors
    applyRandomWalkErrors(dt, modified_data);

    // Update timestamp
    modified_data.timestamp = std::chrono::system_clock::now();

    // Store processed data
    processed_inertial_data_ = modified_data;

    return StatusCode::SUCCESS;
}

InertialData EnhancedInertialSensor::getInertialData() const {
    return processed_inertial_data_;
}

void EnhancedInertialSensor::configureError(const std::string& parameter, ErrorType error_type, double error_magnitude) {
    ErrorModel model;
    model.type = error_type;
    model.magnitude = error_magnitude;
    model.reference_value = 0.0;
    model.last_update_time = std::chrono::steady_clock::now();
    
    // Add to error models for this parameter
    error_models_[parameter].push_back(model);
}

void EnhancedInertialSensor::configureLatency(double latency_ms, double jitter_ms) {
    latency_ms_ = latency_ms;
    jitter_ms_ = jitter_ms;
}

void EnhancedInertialSensor::setEnvironmentalTemperature(double temperature_C) {
    environmental_temperature_C_ = temperature_C;
}

void EnhancedInertialSensor::resetErrorModels() {
    error_models_.clear();
    latency_ms_ = 0.0;
    jitter_ms_ = 0.0;
    g_sensitivity_deg_per_sec_per_g_ = 0.0;
    alignment_matrix_ = Eigen::Matrix3d::Identity();
    
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        data_queue_.clear();
    }
}

void EnhancedInertialSensor::configureGSensitivity(double sensitivity_deg_per_sec_per_g) {
    g_sensitivity_deg_per_sec_per_g_ = sensitivity_deg_per_sec_per_g;
}

void EnhancedInertialSensor::configureAlignmentError(double misalignment_deg) {
    // Create a rotation matrix for small misalignment angles
    double misalignment_rad = misalignment_deg * M_PI / 180.0;
    
    // Simple model: create a rotation matrix with small random rotations around each axis
    Eigen::AngleAxisd rotX(normal_dist_(gen_) * misalignment_rad, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd rotY(normal_dist_(gen_) * misalignment_rad, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd rotZ(normal_dist_(gen_) * misalignment_rad, Eigen::Vector3d::UnitZ());
    
    alignment_matrix_ = (rotZ * rotY * rotX).toRotationMatrix();
}

double EnhancedInertialSensor::applyErrorModels(const std::string& parameter, double value) {
    // Get error models for this parameter
    auto it = error_models_.find(parameter);
    if (it == error_models_.end()) {
        return value; // No error models for this parameter
    }
    
    double modified_value = value;
    
    // Apply each error model
    for (const auto& model : it->second) {
        switch (model.type) {
            case ErrorType::BIAS:
                // Add constant bias
                modified_value += model.magnitude;
                break;
                
            case ErrorType::SCALE_FACTOR:
                // Apply multiplicative error
                modified_value *= (1.0 + model.magnitude);
                break;
                
            case ErrorType::NOISE:
                // Add random noise
                modified_value += normal_dist_(gen_) * model.magnitude;
                break;
                
            case ErrorType::TEMPERATURE:
                // Temperature-dependent error
                modified_value += model.magnitude * (environmental_temperature_C_ - model.reference_value);
                break;
                
            default:
                // Other error types handled elsewhere
                break;
        }
    }
    
    return modified_value;
}

void EnhancedInertialSensor::applyAlignmentErrors(InertialData& data) {
    if (alignment_matrix_.isIdentity()) {
        return;
    }

    Eigen::Vector3d rates(data.roll_rate, data.pitch_rate, data.yaw_rate);
    Eigen::Vector3d aligned_rates = alignment_matrix_ * rates;

    data.roll_rate = aligned_rates(0);
    data.pitch_rate = aligned_rates(1);
    data.yaw_rate = aligned_rates(2);

    Eigen::Vector3d accels(data.x_acceleration, data.y_acceleration, data.z_acceleration);
    Eigen::Vector3d aligned_accels = alignment_matrix_ * accels;

    data.x_acceleration = aligned_accels(0);
    data.y_acceleration = aligned_accels(1);
    data.z_acceleration = aligned_accels(2);
}

void EnhancedInertialSensor::applyGSensitivityErrors(InertialData& data) {
    if (g_sensitivity_deg_per_sec_per_g_ == 0.0) {
        return;
    }

    double accel_x = data.x_acceleration;
    double accel_y = data.y_acceleration;
    double accel_z = data.z_acceleration + 9.81;

    double accel_magnitude = std::sqrt(accel_x*accel_x + accel_y*accel_y + accel_z*accel_z);

    double gyro_error = g_sensitivity_deg_per_sec_per_g_ * accel_magnitude;

    data.roll_rate += gyro_error * normal_dist_(gen_);
    data.pitch_rate += gyro_error * normal_dist_(gen_);
    data.yaw_rate += gyro_error * normal_dist_(gen_);
}

void EnhancedInertialSensor::applyRandomWalkErrors(double dt, InertialData& data) {
    for (auto& [parameter, errors] : error_models_) {
        for (const auto& model : errors) {
            if (model.type == ErrorType::ANGULAR_RANDOM_WALK) {
                double random_walk = model.magnitude * std::sqrt(dt) * normal_dist_(gen_);

                if (parameter == "roll") {
                    data.roll += random_walk;
                } else if (parameter == "pitch") {
                    data.pitch += random_walk;
                } else if (parameter == "yaw") {
                    data.yaw += random_walk;
                } else if (parameter == "latitude") {
                    data.latitude += random_walk;
                } else if (parameter == "longitude") {
                    data.longitude += random_walk;
                }
            }
        }
    }
}

} // namespace test
} // namespace ap