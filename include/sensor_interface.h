#ifndef SENSOR_INTERFACE_H
#define SENSOR_INTERFACE_H

#include "ap_types.h"
#include "time_synchronization.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Interface for a generic sensor
 * 
 * DAL: B (hazardous failure condition)
 */
class Sensor {
public:
    virtual ~Sensor() = default;
    
    /**
     * @brief Initialize the sensor
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Read the sensor data
     * @return Status code indicating success or failure
     */
    virtual StatusCode read() = 0;
    
    /**
     * @brief Check if the sensor is valid
     * @return true if the sensor is valid, false otherwise
     */
    virtual bool isValid() const = 0;
    
    /**
     * @brief Get the sensor name
     * @return Sensor name
     */
    virtual std::string getName() const = 0;
    
    /**
     * @brief Get the time of the last update
     * @return Time of the last update
     */
    virtual std::chrono::steady_clock::time_point getLastUpdateTime() const = 0;
};

/**
 * @brief Interface for an air data sensor (airspeed, altitude, etc.)
 * 
 * DAL: B (hazardous failure condition)
 */
class AirDataSensor : public Sensor {
public:
    /**
     * @brief Get the airspeed
     * @return Airspeed in knots
     */
    virtual Knots getAirspeed() const = 0;
    
    /**
     * @brief Get the altitude
     * @return Altitude in feet
     */
    virtual Feet getAltitude() const = 0;
    
    /**
     * @brief Get the angle of attack
     * @return Angle of attack in degrees
     */
    virtual Degrees getAngleOfAttack() const = 0;
    
    /**
     * @brief Get the sideslip angle
     * @return Sideslip angle in degrees
     */
    virtual Degrees getSideslipAngle() const = 0;
};

/**
 * @brief Interface for an inertial sensor (attitude, rates, accelerations)
 * 
 * DAL: B (hazardous failure condition)
 */
class InertialSensor : public Sensor {
public:
    /**
     * @brief Get the attitude
     * @return Attitude (pitch, roll, yaw)
     */
    virtual Attitude getAttitude() const = 0;
    
    /**
     * @brief Get the angular rates
     * @return Angular rates in degrees per second
     */
    virtual void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const = 0;
    
    /**
     * @brief Get the accelerations
     * @return Accelerations in g
     */
    virtual void getAccelerations(double& nx, double& ny, double& nz) const = 0;
};

/**
 * @brief Sensor Interface manager
 * 
 * Manages multiple sensors and provides a unified interface
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorInterface {
public:
    SensorInterface();
    ~SensorInterface();
    
    /**
     * @brief Initialize the sensor interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update all sensors
     * @return Status code indicating success or failure
     */
    StatusCode update();
    
    /**
     * @brief Get the current sensor data
     * @return Sensor data structure
     */
    SensorData getSensorData() const;
    
    /**
     * @brief Add a new air data sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addAirDataSensor(std::unique_ptr<AirDataSensor> sensor);
    
    /**
     * @brief Add a new inertial sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addInertialSensor(std::unique_ptr<InertialSensor> sensor);
    
    /**
     * @brief Get the number of valid air data sensors
     * @return Number of valid air data sensors
     */
    int getValidAirDataSensorCount() const;
    
    /**
     * @brief Get the number of valid inertial sensors
     * @return Number of valid inertial sensors
     */
    int getValidInertialSensorCount() const;
    
    /**
     * @brief Run built-in tests on all sensors
     * @return true if all tests pass, false otherwise
     */
    bool runBuiltInTests();
    
    /**
     * @brief Get synchronized sensor data with time alignment
     * @return Synchronized sensor data from all active sensors
     */
    SynchronizedSensorData getSynchronizedSensorData();
    
    /**
     * @brief Enable time synchronization for asynchronous sensors
     * @param enable true to enable time synchronization, false to disable
     * @return Status code indicating success or failure
     */
    StatusCode enableTimeSynchronization(bool enable);
    
    /**
     * @brief Get time synchronization performance metrics
     * @return Performance metrics for certification compliance
     */
    TimeSynchronizationManager::SyncPerformanceMetrics getTimeSyncMetrics() const;

private:
    /**
     * @brief Validate sensor data
     * @param sensor_data Sensor data to validate
     * @return true if valid, false otherwise
     */
    bool validateSensorData(const SensorData& sensor_data) const;

    std::vector<std::unique_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::unique_ptr<InertialSensor>> inertial_sensors_;
    SensorData current_sensor_data_;
    
    // Time synchronization
    std::unique_ptr<TimeSynchronizationManager> time_sync_manager_;
    bool time_sync_enabled_;
    
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // SENSOR_INTERFACE_H