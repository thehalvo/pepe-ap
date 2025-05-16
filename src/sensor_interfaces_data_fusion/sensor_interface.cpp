#include "sensor_interface.h"
#include <algorithm>
#include <iostream>

namespace ap {

SensorInterface::SensorInterface() {
    // Initialize empty sensor data
    current_sensor_data_.airspeed_valid = false;
    current_sensor_data_.altitude_valid = false;
    current_sensor_data_.attitude_valid = false;
    current_sensor_data_.aoa_valid = false;
    current_sensor_data_.rates_valid = false;
}

SensorInterface::~SensorInterface() {
    // Clean up resources
    air_data_sensors_.clear();
    inertial_sensors_.clear();
}

StatusCode SensorInterface::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize all sensors
    bool all_initialized = true;
    
    for (auto& sensor : air_data_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize air data sensor: " << sensor->getName() << std::endl;
        }
    }
    
    for (auto& sensor : inertial_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize inertial sensor: " << sensor->getName() << std::endl;
        }
    }
    
    return all_initialized ? StatusCode::OK : StatusCode::ERROR_HARDWARE_FAILURE;
}

StatusCode SensorInterface::update() {
    // Read all sensors
    for (auto& sensor : air_data_sensors_) {
        sensor->read();
    }
    
    for (auto& sensor : inertial_sensors_) {
        sensor->read();
    }
    
    // Create new sensor data
    SensorData new_sensor_data;
    
    // Initialize validity flags
    new_sensor_data.airspeed_valid = false;
    new_sensor_data.altitude_valid = false;
    new_sensor_data.attitude_valid = false;
    new_sensor_data.aoa_valid = false;
    new_sensor_data.rates_valid = false;
    
    // Process air data sensors
    int valid_air_data_count = 0;
    double total_airspeed = 0.0;
    double total_altitude = 0.0;
    double total_aoa = 0.0;
    double total_sideslip = 0.0;
    
    for (const auto& sensor : air_data_sensors_) {
        if (sensor->isValid()) {
            valid_air_data_count++;
            total_airspeed += sensor->getAirspeed();
            total_altitude += sensor->getAltitude();
            total_aoa += sensor->getAngleOfAttack();
            total_sideslip += sensor->getSideslipAngle();
        }
    }
    
    // Process inertial sensors
    int valid_inertial_count = 0;
    Attitude total_attitude = {0.0, 0.0, 0.0};
    double total_pitch_rate = 0.0;
    double total_roll_rate = 0.0;
    double total_yaw_rate = 0.0;
    double total_nx = 0.0;
    double total_ny = 0.0;
    double total_nz = 0.0;
    
    for (const auto& sensor : inertial_sensors_) {
        if (sensor->isValid()) {
            valid_inertial_count++;
            
            Attitude attitude = sensor->getAttitude();
            total_attitude.pitch += attitude.pitch;
            total_attitude.roll += attitude.roll;
            total_attitude.yaw += attitude.yaw;
            
            DegreesPerSecond pitch_rate, roll_rate, yaw_rate;
            sensor->getAngularRates(pitch_rate, roll_rate, yaw_rate);
            total_pitch_rate += pitch_rate;
            total_roll_rate += roll_rate;
            total_yaw_rate += yaw_rate;
            
            double nx, ny, nz;
            sensor->getAccelerations(nx, ny, nz);
            total_nx += nx;
            total_ny += ny;
            total_nz += nz;
        }
    }
    
    // Calculate averages from valid sensors
    if (valid_air_data_count > 0) {
        new_sensor_data.state.airspeed = total_airspeed / valid_air_data_count;
        new_sensor_data.state.altitude = total_altitude / valid_air_data_count;
        new_sensor_data.state.angle_of_attack = total_aoa / valid_air_data_count;
        new_sensor_data.state.sideslip_angle = total_sideslip / valid_air_data_count;
        
        new_sensor_data.airspeed_valid = true;
        new_sensor_data.altitude_valid = true;
        new_sensor_data.aoa_valid = true;
    }
    
    if (valid_inertial_count > 0) {
        new_sensor_data.state.attitude.pitch = total_attitude.pitch / valid_inertial_count;
        new_sensor_data.state.attitude.roll = total_attitude.roll / valid_inertial_count;
        new_sensor_data.state.attitude.yaw = total_attitude.yaw / valid_inertial_count;
        
        new_sensor_data.state.pitch_rate = total_pitch_rate / valid_inertial_count;
        new_sensor_data.state.roll_rate = total_roll_rate / valid_inertial_count;
        new_sensor_data.state.yaw_rate = total_yaw_rate / valid_inertial_count;
        
        new_sensor_data.state.nx = total_nx / valid_inertial_count;
        new_sensor_data.state.ny = total_ny / valid_inertial_count;
        new_sensor_data.state.nz = total_nz / valid_inertial_count;
        
        new_sensor_data.attitude_valid = true;
        new_sensor_data.rates_valid = true;
    }
    
    // Validate the sensor data
    if (validateSensorData(new_sensor_data)) {
        // Update the current sensor data
        std::lock_guard<std::mutex> lock(mutex_);
        current_sensor_data_ = new_sensor_data;
        return StatusCode::OK;
    } else {
        // Invalid sensor data
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
}

SensorData SensorInterface::getSensorData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_sensor_data_;
}

StatusCode SensorInterface::addAirDataSensor(std::unique_ptr<AirDataSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    air_data_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addInertialSensor(std::unique_ptr<InertialSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    inertial_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

int SensorInterface::getValidAirDataSensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(air_data_sensors_.begin(), air_data_sensors_.end(),
                         [](const auto& sensor) { return sensor->isValid(); });
}

int SensorInterface::getValidInertialSensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(inertial_sensors_.begin(), inertial_sensors_.end(),
                        [](const auto& sensor) { return sensor->isValid(); });
}

bool SensorInterface::runBuiltInTests() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // In a real implementation, this would run built-in tests on all sensors
    
    // Check if we have at least one valid sensor of each type
    bool has_valid_air_data = std::any_of(air_data_sensors_.begin(), air_data_sensors_.end(),
                                         [](const auto& sensor) { return sensor->isValid(); });
    
    bool has_valid_inertial = std::any_of(inertial_sensors_.begin(), inertial_sensors_.end(),
                                        [](const auto& sensor) { return sensor->isValid(); });
    
    // Both types must have at least one valid sensor
    return has_valid_air_data && has_valid_inertial;
}

bool SensorInterface::validateSensorData(const SensorData& sensor_data) const {
    // Check for valid sensor data
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.aoa_valid || !sensor_data.rates_valid) {
        return false;
    }
    
    // Check for reasonable airspeed (40-500 knots)
    if (sensor_data.state.airspeed < 40.0 || sensor_data.state.airspeed > 500.0) {
        return false;
    }
    
    // Check for reasonable altitude (0-50000 feet)
    if (sensor_data.state.altitude < 0.0 || sensor_data.state.altitude > 50000.0) {
        return false;
    }
    
    // Check for reasonable attitude
    if (std::abs(sensor_data.state.attitude.pitch) > 60.0 || 
        std::abs(sensor_data.state.attitude.roll) > 90.0) {
        return false;
    }
    
    // Check for reasonable angle of attack (-20 to +30 degrees)
    if (sensor_data.state.angle_of_attack < -20.0 || sensor_data.state.angle_of_attack > 30.0) {
        return false;
    }
    
    // Check for reasonable sideslip (-30 to +30 degrees)
    if (sensor_data.state.sideslip_angle < -30.0 || sensor_data.state.sideslip_angle > 30.0) {
        return false;
    }
    
    // Check for reasonable angular rates (-50 to +50 degrees per second)
    if (std::abs(sensor_data.state.pitch_rate) > 50.0 || 
        std::abs(sensor_data.state.roll_rate) > 50.0 || 
        std::abs(sensor_data.state.yaw_rate) > 50.0) {
        return false;
    }
    
    // Check for reasonable accelerations (-3 to +6 g)
    if (sensor_data.state.nx < -3.0 || sensor_data.state.nx > 6.0 || 
        sensor_data.state.ny < -3.0 || sensor_data.state.ny > 3.0 || 
        sensor_data.state.nz < -3.0 || sensor_data.state.nz > 6.0) {
        return false;
    }
    
    // All checks passed
    return true;
}

} // namespace ap