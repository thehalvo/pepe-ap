#include "sensor_interface.h"
#include "circular_angle_math.h"
#include "logger.h"
#include "subsystem_errors.h"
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
    
    // Log the creation of the sensor interface
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor interface created");
}

SensorInterface::~SensorInterface() {
    // Clean up resources
    air_data_sensors_.clear();
    inertial_sensors_.clear();
    
    // Log the destruction of the sensor interface
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor interface destroyed");
}

StatusCode SensorInterface::initialize() {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Initializing sensor interface");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if we have at least one sensor of each type
    if (air_data_sensors_.empty()) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_INTERFACE_INIT_FAILED, 
                       "No air data sensors registered during initialization");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    if (inertial_sensors_.empty()) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_INTERFACE_INIT_FAILED,
                       "No inertial sensors registered during initialization");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Initialize all sensors
    bool all_initialized = true;
    
    for (auto& sensor : air_data_sensors_) {
        AP_LOG_DEBUG(Subsystem::SENSOR_INTERFACE, 
                     "Initializing air data sensor: " + sensor->getName());
        
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            AP_SENSOR_ERROR(SensorErrors::AIR_DATA_SENSOR_FAILURE,
                           "Failed to initialize air data sensor: " + sensor->getName());
        }
    }
    
    for (auto& sensor : inertial_sensors_) {
        AP_LOG_DEBUG(Subsystem::SENSOR_INTERFACE,
                     "Initializing inertial sensor: " + sensor->getName());
        
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            AP_SENSOR_ERROR(SensorErrors::INERTIAL_SENSOR_FAILURE,
                           "Failed to initialize inertial sensor: " + sensor->getName());
        }
    }
    
    if (!all_initialized) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_INTERFACE_INIT_FAILED,
                        "Not all sensors initialized successfully");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Sensor interface initialized successfully with " +
                std::to_string(air_data_sensors_.size()) + " air data sensors and " +
                std::to_string(inertial_sensors_.size()) + " inertial sensors");
    
    return StatusCode::OK;
}

StatusCode SensorInterface::update() {
    AP_LOG_TRACE(Subsystem::SENSOR_INTERFACE, "Updating sensor data");
    
    // Create update context for tracing sensor updates
    AP_LOG_WITH_CONTEXT("update_id", std::to_string(static_cast<int>(std::chrono::steady_clock::now().time_since_epoch().count())));
    
    // Read all air data sensors
    for (auto& sensor : air_data_sensors_) {
        try {
            sensor->read();
        } catch (const std::exception& e) {
            AP_SENSOR_ERROR(SensorErrors::SENSOR_TIMEOUT,
                           "Exception during air data sensor read: " + std::string(e.what()) +
                           " (sensor: " + sensor->getName() + ")");
        }
    }
    
    // Read all inertial sensors
    for (auto& sensor : inertial_sensors_) {
        try {
            sensor->read();
        } catch (const std::exception& e) {
            AP_SENSOR_ERROR(SensorErrors::SENSOR_TIMEOUT,
                           "Exception during inertial sensor read: " + std::string(e.what()) +
                           " (sensor: " + sensor->getName() + ")");
        }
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
        } else {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                          "Air data sensor invalid: " + sensor->getName());
        }
    }
    
    // Process inertial sensors
    int valid_inertial_count = 0;
    Attitude total_attitude = {0.0, 0.0, 0.0};
    CircularAngleMean yaw_mean;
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
            yaw_mean.add(attitude.yaw);
            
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
        } else {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                          "Inertial sensor invalid: " + sensor->getName());
        }
    }
    
    // Check if we have enough valid sensors
    if (valid_air_data_count == 0) {
        AP_SENSOR_CRITICAL(SensorErrors::AIR_DATA_SENSOR_FAILURE,
                          "No valid air data sensors available");
    }
    
    if (valid_inertial_count == 0) {
        AP_SENSOR_CRITICAL(SensorErrors::INERTIAL_SENSOR_FAILURE,
                          "No valid inertial sensors available");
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
        
        AP_LOG_TRACE(Subsystem::SENSOR_INTERFACE,
                    "Air data fusion complete: airspeed=" + 
                    std::to_string(new_sensor_data.state.airspeed) +
                    " knots, altitude=" + std::to_string(new_sensor_data.state.altitude) +
                    " feet, AoA=" + std::to_string(new_sensor_data.state.angle_of_attack) +
                    " degrees");
    }
    
    if (valid_inertial_count > 0) {
        new_sensor_data.state.attitude.pitch = total_attitude.pitch / valid_inertial_count;
        new_sensor_data.state.attitude.roll = total_attitude.roll / valid_inertial_count;
        new_sensor_data.state.attitude.yaw = yaw_mean.value();
        
        new_sensor_data.state.pitch_rate = total_pitch_rate / valid_inertial_count;
        new_sensor_data.state.roll_rate = total_roll_rate / valid_inertial_count;
        new_sensor_data.state.yaw_rate = total_yaw_rate / valid_inertial_count;
        
        new_sensor_data.state.nx = total_nx / valid_inertial_count;
        new_sensor_data.state.ny = total_ny / valid_inertial_count;
        new_sensor_data.state.nz = total_nz / valid_inertial_count;
        
        new_sensor_data.attitude_valid = true;
        new_sensor_data.rates_valid = true;
        
        AP_LOG_TRACE(Subsystem::SENSOR_INTERFACE,
                    "Inertial data fusion complete: pitch=" + 
                    std::to_string(new_sensor_data.state.attitude.pitch) +
                    " deg, roll=" + std::to_string(new_sensor_data.state.attitude.roll) +
                    " deg, yaw=" + std::to_string(new_sensor_data.state.attitude.yaw) +
                    " deg");
    }
    
    // Validate the sensor data
    if (validateSensorData(new_sensor_data)) {
        // Update the current sensor data
        std::lock_guard<std::mutex> lock(mutex_);
        current_sensor_data_ = new_sensor_data;
        
        AP_LOG_DEBUG(Subsystem::SENSOR_INTERFACE, "Sensor data updated successfully");
        return StatusCode::OK;
    } else {
        // Invalid sensor data
        AP_SENSOR_ERROR(SensorErrors::SENSOR_VALIDATION_FAILED,
                       "Sensor data validation failed");
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
}

SensorData SensorInterface::getSensorData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_sensor_data_;
}

StatusCode SensorInterface::addAirDataSensor(std::unique_ptr<AirDataSensor> sensor) {
    if (!sensor) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_INTERFACE_INIT_FAILED,
                       "Attempted to add null air data sensor");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
               "Adding air data sensor: " + sensor->getName());
    
    air_data_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addInertialSensor(std::unique_ptr<InertialSensor> sensor) {
    if (!sensor) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_INTERFACE_INIT_FAILED,
                       "Attempted to add null inertial sensor");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
               "Adding inertial sensor: " + sensor->getName());
    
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
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Running built-in tests on sensors");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Run built-in tests on all sensors
    bool all_tests_passed = true;
    
    // Check if we have at least one valid sensor of each type
    bool has_valid_air_data = std::any_of(air_data_sensors_.begin(), air_data_sensors_.end(),
                                         [](const auto& sensor) { 
                                             bool valid = sensor->isValid();
                                             if (!valid) {
                                                 AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                                                              "Air data sensor failed built-in test: " + 
                                                              sensor->getName());
                                             }
                                             return valid;
                                         });
    
    bool has_valid_inertial = std::any_of(inertial_sensors_.begin(), inertial_sensors_.end(),
                                        [](const auto& sensor) { 
                                            bool valid = sensor->isValid();
                                            if (!valid) {
                                                AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                                                             "Inertial sensor failed built-in test: " + 
                                                             sensor->getName());
                                            }
                                            return valid;
                                        });
    
    // Both types must have at least one valid sensor
    if (!has_valid_air_data) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_BUILT_IN_TEST_FAILED,
                       "All air data sensors failed built-in tests");
        all_tests_passed = false;
    }
    
    if (!has_valid_inertial) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_BUILT_IN_TEST_FAILED,
                       "All inertial sensors failed built-in tests");
        all_tests_passed = false;
    }
    
    if (all_tests_passed) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "All built-in tests passed");
    } else {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Some built-in tests failed");
    }
    
    return all_tests_passed;
}

bool SensorInterface::validateSensorData(const SensorData& sensor_data) const {
    // Create validation context for tracing validation steps
    AP_LOG_WITH_CONTEXT("validation_type", "sensor_data");
    
    // Check for valid sensor data
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.aoa_valid || !sensor_data.rates_valid) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                      "Missing valid sensor data flags: " +
                      std::string(!sensor_data.airspeed_valid ? "airspeed " : "") +
                      std::string(!sensor_data.altitude_valid ? "altitude " : "") +
                      std::string(!sensor_data.attitude_valid ? "attitude " : "") +
                      std::string(!sensor_data.aoa_valid ? "aoa " : "") +
                      std::string(!sensor_data.rates_valid ? "rates" : ""));
        return false;
    }
    
    // Check for reasonable airspeed (40-500 knots)
    if (sensor_data.state.airspeed < 40.0 || sensor_data.state.airspeed > 500.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Airspeed out of range: " + 
                       std::to_string(sensor_data.state.airspeed) + " knots");
        return false;
    }
    
    // Check for reasonable altitude (0-50000 feet)
    if (sensor_data.state.altitude < 0.0 || sensor_data.state.altitude > 50000.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Altitude out of range: " + 
                       std::to_string(sensor_data.state.altitude) + " feet");
        return false;
    }
    
    // Check for reasonable attitude
    if (std::abs(sensor_data.state.attitude.pitch) > 60.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Pitch out of range: " + 
                       std::to_string(sensor_data.state.attitude.pitch) + " degrees");
        return false;
    }
    
    if (std::abs(sensor_data.state.attitude.roll) > 90.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Roll out of range: " + 
                       std::to_string(sensor_data.state.attitude.roll) + " degrees");
        return false;
    }
    
    // Check for reasonable angle of attack (-20 to +30 degrees)
    if (sensor_data.state.angle_of_attack < -20.0 || sensor_data.state.angle_of_attack > 30.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Angle of attack out of range: " + 
                       std::to_string(sensor_data.state.angle_of_attack) + " degrees");
        return false;
    }
    
    // Check for reasonable sideslip (-30 to +30 degrees)
    if (sensor_data.state.sideslip_angle < -30.0 || sensor_data.state.sideslip_angle > 30.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Sideslip angle out of range: " + 
                       std::to_string(sensor_data.state.sideslip_angle) + " degrees");
        return false;
    }
    
    // Check for reasonable angular rates (-50 to +50 degrees per second)
    if (std::abs(sensor_data.state.pitch_rate) > 50.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Pitch rate out of range: " + 
                       std::to_string(sensor_data.state.pitch_rate) + " deg/s");
        return false;
    }
    
    if (std::abs(sensor_data.state.roll_rate) > 50.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Roll rate out of range: " + 
                       std::to_string(sensor_data.state.roll_rate) + " deg/s");
        return false;
    }
    
    if (std::abs(sensor_data.state.yaw_rate) > 50.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Yaw rate out of range: " + 
                       std::to_string(sensor_data.state.yaw_rate) + " deg/s");
        return false;
    }
    
    // Check for reasonable accelerations (-3 to +6 g)
    if (sensor_data.state.nx < -3.0 || sensor_data.state.nx > 6.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "X-axis acceleration out of range: " + 
                       std::to_string(sensor_data.state.nx) + " g");
        return false;
    }
    
    if (sensor_data.state.ny < -3.0 || sensor_data.state.ny > 3.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Y-axis acceleration out of range: " + 
                       std::to_string(sensor_data.state.ny) + " g");
        return false;
    }
    
    if (sensor_data.state.nz < -3.0 || sensor_data.state.nz > 6.0) {
        AP_SENSOR_ERROR(SensorErrors::SENSOR_DATA_RANGE_EXCEEDED,
                       "Z-axis acceleration out of range: " + 
                       std::to_string(sensor_data.state.nz) + " g");
        return false;
    }
    
    // Add specific checks for multiple sensor disagreement
    if (air_data_sensors_.size() > 1) {
        // Check for AoA sensor disagreement (important for stall protection)
        double max_aoa = -999.0;
        double min_aoa = 999.0;
        
        for (const auto& sensor : air_data_sensors_) {
            if (sensor->isValid()) {
                double aoa = sensor->getAngleOfAttack();
                max_aoa = std::max(max_aoa, aoa);
                min_aoa = std::min(min_aoa, aoa);
            }
        }
        
        // If the difference is more than 3 degrees, log a warning
        if (max_aoa - min_aoa > 3.0) {
            AP_SENSOR_WARNING(SensorErrors::AOA_SENSOR_DISAGREEMENT,
                             "AOA sensor disagreement detected: max=" + 
                             std::to_string(max_aoa) + ", min=" + 
                             std::to_string(min_aoa) + " degrees");
            
            // For critical disagreements, report an error
            if (max_aoa - min_aoa > 8.0) {
                AP_SENSOR_ERROR(SensorErrors::AOA_SENSOR_DISAGREEMENT,
                               "Critical AOA sensor disagreement: max=" + 
                               std::to_string(max_aoa) + ", min=" + 
                               std::to_string(min_aoa) + " degrees");
            }
        }
    }
    
    // All checks passed
    AP_LOG_TRACE(Subsystem::SENSOR_INTERFACE, "Sensor data validation successful");
    return true;
}

} // namespace ap
