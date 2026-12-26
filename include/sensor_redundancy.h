#ifndef SENSOR_REDUNDANCY_H
#define SENSOR_REDUNDANCY_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>
#include <functional>

namespace ap {

/**
 * @brief Sensor health status enumeration
 */
enum class SensorHealth {
    HEALTHY,                // Sensor operating normally
    DEGRADED,              // Sensor operating with reduced accuracy
    FAILED,                // Sensor has failed and is not usable
    QUESTIONABLE,          // Sensor data is questionable/unreliable
    NOT_AVAILABLE,         // Sensor is not available or not responding
    MAINTENANCE_REQUIRED   // Sensor requires maintenance
};

/**
 * @brief Sensor redundancy configuration levels
 */
enum class RedundancyLevel {
    SIMPLEX,               // Single sensor (no redundancy)
    DUPLEX,                // Dual redundant sensors
    TRIPLEX,               // Triple redundant sensors (voting possible)
    QUADRUPLEX            // Quad redundant sensors (maximum safety)
};

/**
 * @brief Voting algorithm types for redundant sensors
 */
enum class VotingAlgorithm {
    SIMPLE_AVERAGE,        // Simple average of all valid sensors
    WEIGHTED_AVERAGE,      // Weighted average based on sensor health/quality
    MEDIAN_SELECT,         // Select median value (requires 3+ sensors)
    MAJORITY_VOTE,         // Majority voting with fault isolation
    ANALYTICAL_REDUNDANCY  // Use analytical models for validation
};

/**
 * @brief Fault detection method types
 */
enum class FaultDetectionMethod {
    RANGE_CHECK,           // Check if value is within expected range
    RATE_CHECK,            // Check if rate of change is reasonable
    CROSS_CHANNEL,         // Compare between redundant sensors
    ANALYTICAL_CHECK,      // Compare with analytical model
    BUILT_IN_TEST,         // Sensor built-in self test
    SIGNAL_VALIDATION     // Signal quality and validity checks
};

/**
 * @brief Individual sensor fault information
 */
struct SensorFault {
    std::string sensor_id;                    // Unique sensor identifier
    FaultDetectionMethod detection_method;    // How the fault was detected
    SensorHealth fault_type;                  // Type of fault detected
    std::chrono::steady_clock::time_point fault_time; // When fault was detected
    double fault_magnitude;                   // Magnitude of fault (if applicable)
    std::string description;                  // Human-readable fault description
    bool is_intermittent;                    // Whether fault is intermittent
};

/**
 * @brief Sensor measurement with quality metrics
 */
struct SensorMeasurement {
    std::string sensor_id;                    // Unique sensor identifier
    double value;                            // Measured value
    double uncertainty;                      // Measurement uncertainty/error bound
    SensorHealth health;                     // Current sensor health status
    std::chrono::steady_clock::time_point timestamp; // Measurement timestamp
    double quality_factor;                   // Quality factor (0.0-1.0)
    bool is_valid;                          // Whether measurement is valid
};

/**
 * @brief Redundant sensor group configuration
 */
struct SensorGroupConfig {
    std::string group_name;                  // Name of the sensor group
    std::vector<std::string> sensor_ids;    // List of sensor IDs in this group
    RedundancyLevel redundancy_level;       // Required redundancy level
    VotingAlgorithm voting_algorithm;       // Voting algorithm to use
    double fault_detection_threshold;       // Threshold for fault detection
    double disagreement_threshold;          // Threshold for sensor disagreement
    std::chrono::milliseconds max_fault_detection_time; // Max time to detect faults
    bool requires_analytical_redundancy;    // Whether analytical redundancy is required
};

/**
 * @brief Fused sensor data with confidence metrics
 */
struct FusedSensorData {
    SensorData data;                         // Fused sensor data
    double confidence;                       // Confidence in fused data (0.0-1.0)
    std::vector<std::string> contributing_sensors; // Sensors that contributed to fusion
    std::vector<SensorFault> active_faults;  // Active faults detected
    RedundancyLevel effective_redundancy;    // Effective redundancy level achieved
    std::chrono::steady_clock::time_point fusion_time; // When fusion was performed
};

/**
 * @brief Sensor redundancy manager class
 * 
 * Manages redundant sensors, performs fault detection, and provides
 * fused sensor data with high integrity for safety-critical applications.
 * 
 * DAL: A (catastrophic failure condition)
 */
class SensorRedundancyManager {
public:
    /**
     * @brief Constructor
     */
    SensorRedundancyManager();
    
    /**
     * @brief Destructor
     */
    ~SensorRedundancyManager();
    
    /**
     * @brief Initialize the redundancy manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Configure a redundant sensor group
     * @param config Configuration for the sensor group
     * @return Status code indicating success or failure
     */
    StatusCode configureSensorGroup(const SensorGroupConfig& config);
    
    /**
     * @brief Add a sensor measurement to a group
     * @param group_name Name of the sensor group
     * @param measurement Sensor measurement data
     * @return Status code indicating success or failure
     */
    StatusCode addMeasurement(const std::string& group_name, const SensorMeasurement& measurement);
    
    /**
     * @brief Get fused sensor data for a group
     * @param group_name Name of the sensor group
     * @return Fused sensor data with confidence metrics
     */
    FusedSensorData getFusedData(const std::string& group_name);
    
    /**
     * @brief Perform comprehensive fault detection and isolation
     * @return Status code indicating success or failure
     */
    StatusCode performFaultDetection();
    
    /**
     * @brief Get active faults for a sensor group
     * @param group_name Name of the sensor group
     * @return Vector of active faults
     */
    std::vector<SensorFault> getActiveFaults(const std::string& group_name) const;
    
    /**
     * @brief Get sensor health status
     * @param sensor_id Sensor identifier
     * @return Current health status of the sensor
     */
    SensorHealth getSensorHealth(const std::string& sensor_id) const;
    
    /**
     * @brief Perform built-in tests on all sensors
     * @return Status code indicating success or failure
     */
    StatusCode runBuiltInTests();
    
    /**
     * @brief Enable or disable analytical redundancy
     * @param enable True to enable, false to disable
     */
    void setAnalyticalRedundancyEnabled(bool enable);
    
    /**
     * @brief Check if minimum redundancy requirements are met
     * @param group_name Name of the sensor group
     * @return True if minimum redundancy is available
     */
    bool isMinimumRedundancyAvailable(const std::string& group_name) const;
    
    /**
     * @brief Get fault detection performance metrics
     * @return Map of performance metrics for certification
     */
    std::unordered_map<std::string, double> getFaultDetectionMetrics() const;
    
    /**
     * @brief Set fault detection callback for real-time notifications
     * @param callback Function to call when faults are detected
     */
    void setFaultDetectionCallback(std::function<void(const SensorFault&)> callback);

private:
    std::vector<SensorMeasurement> eligibleMeasurements(
        const std::vector<SensorMeasurement>& measurements, TimePoint now) const;

    /**
     * @brief Perform voting algorithm on sensor measurements
     * @param group_name Name of the sensor group
     * @param measurements Vector of sensor measurements
     * @return Voted/fused sensor value
     */
    SensorMeasurement performVoting(const std::string& group_name, 
                                  const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Detect faults using cross-channel comparison
     * @param group_name Name of the sensor group
     * @param measurements Vector of sensor measurements
     * @return Vector of detected faults
     */
    std::vector<SensorFault> detectCrossChannelFaults(const std::string& group_name,
                                                     const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Detect faults using range and rate checks
     * @param measurement Sensor measurement to check
     * @return Vector of detected faults
     */
    std::vector<SensorFault> detectRangeRateFaults(const SensorMeasurement& measurement);
    
    /**
     * @brief Perform analytical redundancy check
     * @param group_name Name of the sensor group
     * @param measurement Sensor measurement to validate
     * @return Vector of detected faults
     */
    std::vector<SensorFault> performAnalyticalRedundancyCheck(const std::string& group_name,
                                                            const SensorMeasurement& measurement);
    
    /**
     * @brief Update sensor health based on fault history
     * @param sensor_id Sensor identifier
     */
    void updateSensorHealth(const std::string& sensor_id);
    
    /**
     * @brief Calculate measurement confidence based on redundancy and health
     * @param group_name Name of the sensor group
     * @param measurements Vector of sensor measurements
     * @return Confidence value (0.0-1.0)
     */
    double calculateConfidence(const std::string& group_name,
                             const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Check if fault detection timing requirements are met
     * @param detection_start_time Start time of fault detection
     * @return True if timing requirements are met
     */
    bool checkFaultDetectionTiming(std::chrono::steady_clock::time_point detection_start_time);

    // Configuration and state
    std::unordered_map<std::string, SensorGroupConfig> sensor_groups_;
    std::unordered_map<std::string, std::vector<SensorMeasurement>> sensor_measurements_;
    std::unordered_map<std::string, SensorHealth> sensor_health_;
    std::unordered_map<std::string, std::vector<SensorFault>> active_faults_;
    
    // Previous measurements for rate checking
    std::unordered_map<std::string, SensorMeasurement> previous_measurements_;
    
    // Analytical redundancy models
    bool analytical_redundancy_enabled_;
    std::unordered_map<std::string, std::function<double(const AircraftState&)>> analytical_models_;
    
    // Performance metrics
    std::unordered_map<std::string, double> performance_metrics_;
    std::chrono::steady_clock::time_point last_fault_detection_time_;
    
    // Callbacks
    std::function<void(const SensorFault&)> fault_detection_callback_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Enhanced sensor interface with redundancy management
 * 
 * Extends the basic sensor interface to include redundancy management
 * and fault detection capabilities for safety-critical applications.
 * 
 * DAL: B (hazardous failure condition)
 */
class EnhancedSensorInterface {
public:
    /**
     * @brief Constructor
     */
    EnhancedSensorInterface();
    
    /**
     * @brief Destructor
     */
    ~EnhancedSensorInterface();
    
    /**
     * @brief Initialize the enhanced sensor interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update all sensors and perform fault detection
     * @return Status code indicating success or failure
     */
    StatusCode update();
    
    /**
     * @brief Get fused sensor data with redundancy validation
     * @return Fused sensor data with confidence metrics
     */
    FusedSensorData getFusedSensorData() const;
    
    /**
     * @brief Get sensor data (legacy interface for compatibility)
     * @return Traditional sensor data structure
     */
    SensorData getSensorData() const;
    
    /**
     * @brief Configure redundancy for specific sensor types
     * @param sensor_type Type of sensor (e.g., "airspeed", "altitude", "attitude")
     * @param config Redundancy configuration
     * @return Status code indicating success or failure
     */
    StatusCode configureSensorRedundancy(const std::string& sensor_type, 
                                       const SensorGroupConfig& config);
    
    /**
     * @brief Check if sensor system meets minimum redundancy requirements
     * @return True if minimum redundancy is met for all critical sensors
     */
    bool meetsMinimumRedundancyRequirements() const;
    
    /**
     * @brief Get comprehensive fault detection report
     * @return Vector of all active faults across all sensor types
     */
    std::vector<SensorFault> getComprehensiveFaultReport() const;
    
    /**
     * @brief Get fault detection performance for certification
     * @return Performance metrics for DO-178C compliance
     */
    std::unordered_map<std::string, double> getCertificationMetrics() const;

private:
    /**
     * @brief Initialize default redundancy configurations
     */
    void initializeDefaultRedundancyConfigs();
    
    /**
     * @brief Convert fused sensor measurements to legacy SensorData format
     * @param fused_data Fused sensor data from redundancy manager
     * @return Traditional SensorData structure
     */
    SensorData convertToLegacyFormat(const FusedSensorData& fused_data) const;

    std::unique_ptr<SensorRedundancyManager> redundancy_manager_;
    std::vector<std::unique_ptr<class Sensor>> sensors_;
    
    // Critical sensor types that require redundancy
    std::vector<std::string> critical_sensor_types_;
    
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // SENSOR_REDUNDANCY_H