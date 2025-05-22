#ifndef FAULT_DETECTOR_H
#define FAULT_DETECTOR_H

#include "ap_types.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Fault severity levels
 */
enum class FaultSeverity {
    NONE,       // No fault
    WARNING,    // Warning only
    CAUTION,    // Caution, minor impact
    MAJOR,      // Major fault, degraded operation
    CRITICAL    // Critical fault, system failure
};

/**
 * @brief Fault status structure
 */
struct FaultStatus {
    bool active = false;
    FaultSeverity severity = FaultSeverity::NONE;
    std::string description;
    std::chrono::steady_clock::time_point detection_time;
};

/**
 * @brief Comprehensive fault detection and isolation system for the FCC
 * 
 * Implements fault detection capabilities as per DO-178C requirements including:
 * - Sensor data validation and reasonableness checks
 * - Control loop health monitoring and anomaly detection  
 * - Timing constraint violation detection
 * - Cross-channel comparison for redundant systems
 * - Input data discrepancy detection within 100ms
 * - Continuous monitoring of flight envelope parameters
 * 
 * DAL: A (catastrophic failure condition)
 */
class FaultDetector {
public:
    FaultDetector();
    ~FaultDetector() = default;
    
    /**
     * @brief Initialize the fault detector
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Run all fault detection tests
     * @param sensor_data Current sensor data
     * @param commands Current control commands
     * @return true if any faults were detected, false otherwise
     */
    bool detectFaults(const SensorData& sensor_data, const ControlCommands& commands);
    
    /**
     * @brief Run comprehensive fault detection with cross-channel data
     * @param sensor_data_list Vector of sensor data from multiple channels/sources
     * @param commands_list Vector of control commands from multiple channels
     * @param cycle_time Current cycle execution time in milliseconds
     * @param cpu_utilization Current CPU utilization percentage
     * @return true if any faults were detected, false otherwise
     */
    bool detectFaultsComprehensive(const std::vector<SensorData>& sensor_data_list,
                                 const std::vector<ControlCommands>& commands_list,
                                 Milliseconds cycle_time,
                                 double cpu_utilization);
    
    /**
     * @brief Get all active faults
     * @return Vector of active fault descriptors
     */
    std::vector<FaultStatus> getActiveFaults() const;
    
    /**
     * @brief Check if a specific fault is active
     * @param fault_id Fault ID
     * @return true if the fault is active, false otherwise
     */
    bool isFaultActive(int fault_id) const;
    
    /**
     * @brief Get the severity of the most severe active fault
     * @return Severity level
     */
    FaultSeverity getHighestSeverity() const;
    
    /**
     * @brief Clear all fault status
     */
    void clearFaults();
    
    /**
     * @brief Update sensor data history for trend analysis
     * @param sensor_data Current sensor data to add to history
     */
    void updateSensorHistory(const SensorData& sensor_data);
    
    /**
     * @brief Get fault detection statistics for performance monitoring
     * @return Statistics structure with fault counts and timing info
     */
    struct FaultStatistics {
        uint32_t total_faults_detected = 0;
        uint32_t critical_faults = 0;
        uint32_t major_faults = 0;
        uint32_t sensor_faults = 0;
        uint32_t timing_faults = 0;
        uint32_t control_faults = 0;
        Milliseconds max_detection_time = 0.0;
        Milliseconds avg_detection_time = 0.0;
    };
    
    FaultStatistics getStatistics() const;

private:
    /**
     * @brief Detect sensor faults
     * @param sensor_data Sensor data to check
     * @return true if any sensor faults were detected, false otherwise
     */
    bool detectSensorFaults(const SensorData& sensor_data);
    
    /**
     * @brief Detect control surface faults
     * @param commands Control commands to check
     * @return true if any control surface faults were detected, false otherwise
     */
    bool detectControlSurfaceFaults(const ControlCommands& commands);
    
    /**
     * @brief Detect timing faults
     * @return true if any timing faults were detected, false otherwise
     */
    bool detectTimingFaults();
    
    /**
     * @brief Detect timing constraint violations
     * @param cycle_time Current cycle execution time
     * @param cpu_utilization Current CPU utilization
     * @return true if timing violations detected, false otherwise
     */
    bool detectTimingViolations(Milliseconds cycle_time, double cpu_utilization);
    
    /**
     * @brief Detect sensor data discrepancies across multiple channels
     * @param sensor_data_list Vector of sensor data from different channels
     * @return true if discrepancies detected, false otherwise
     */
    bool detectSensorDiscrepancies(const std::vector<SensorData>& sensor_data_list);
    
    /**
     * @brief Detect control command discrepancies across multiple channels
     * @param commands_list Vector of commands from different channels
     * @return true if discrepancies detected, false otherwise
     */
    bool detectControlDiscrepancies(const std::vector<ControlCommands>& commands_list);
    
    /**
     * @brief Detect sensor data trend anomalies
     * @param sensor_data Current sensor data
     * @return true if anomalies detected, false otherwise
     */
    bool detectSensorTrends(const SensorData& sensor_data);
    
    /**
     * @brief Detect flight envelope protection violations
     * @param sensor_data Current sensor data to check against envelope limits
     * @return true if envelope violations detected, false otherwise
     */
    bool detectEnvelopeViolations(const SensorData& sensor_data);
    
    /**
     * @brief Detect control loop health issues
     * @param sensor_data Current sensor data
     * @param commands Current control commands
     * @return true if control loop issues detected, false otherwise
     */
    bool detectControlLoopHealth(const SensorData& sensor_data, const ControlCommands& commands);
    
    /**
     * @brief Calculate sensor data statistics for anomaly detection
     * @param values Vector of values to analyze
     * @return Pair of (mean, standard_deviation)
     */
    std::pair<double, double> calculateStatistics(const std::vector<double>& values) const;
    
    /**
     * @brief Check if sensor data is within reasonable bounds
     * @param sensor_data Sensor data to validate
     * @return true if within bounds, false otherwise
     */
    bool isSensorDataReasonable(const SensorData& sensor_data) const;
    
    /**
     * @brief Update fault detection statistics
     * @param detection_time Time taken for fault detection
     * @param fault_detected Whether a fault was detected
     * @param severity Severity of detected fault (if any)
     */
    void updateStatistics(Milliseconds detection_time, bool fault_detected, FaultSeverity severity);
    
    /**
     * @brief Set a fault as active
     * @param fault_id Fault ID
     * @param severity Fault severity
     * @param description Description of the fault
     */
    void setFault(int fault_id, FaultSeverity severity, const std::string& description);
    
    /**
     * @brief Clear a specific fault
     * @param fault_id Fault ID
     */
    void clearFault(int fault_id);
    
    /**
     * @brief Update highest severity level
     */
    void updateHighestSeverity();
    
    /**
     * @brief Convert severity to string representation
     * @param severity Fault severity to convert
     * @return String representation
     */
    std::string severityToString(FaultSeverity severity) const;

    // Core fault tracking
    mutable std::mutex mutex_;
    std::unordered_map<int, FaultStatus> faults_;
    std::atomic<FaultSeverity> highest_severity_;
    std::chrono::steady_clock::time_point last_check_time_;
    
    // Sensor data history for trend analysis (circular buffer)
    static constexpr size_t HISTORY_SIZE = 100;
    struct SensorHistory {
        std::array<SensorData, HISTORY_SIZE> data;
        size_t index = 0;
        size_t count = 0;
        
        void add(const SensorData& sensor_data) {
            data[index] = sensor_data;
            index = (index + 1) % HISTORY_SIZE;
            if (count < HISTORY_SIZE) count++;
        }
        
        std::vector<double> getValues(std::function<double(const SensorData&)> extractor) const {
            std::vector<double> values;
            values.reserve(count);
            for (size_t i = 0; i < count; ++i) {
                size_t idx = (index + HISTORY_SIZE - count + i) % HISTORY_SIZE;
                values.push_back(extractor(data[idx]));
            }
            return values;
        }
    } sensor_history_;
    
    // Performance and timing thresholds (DO-178C requirements)
    static constexpr Milliseconds MAX_CYCLE_TIME = 20.0;          // 20ms max cycle time
    static constexpr Milliseconds MAX_TOTAL_LATENCY = 40.0;       // 40ms max end-to-end latency
    static constexpr double MAX_CPU_UTILIZATION = 70.0;          // 70% max CPU utilization
    static constexpr Milliseconds FAULT_DETECTION_TIMEOUT = 100.0; // 100ms fault detection requirement
    
    // Flight envelope limits for protection
    static constexpr Knots MIN_AIRSPEED = 50.0;                  // Minimum safe airspeed
    static constexpr Knots MAX_AIRSPEED = 500.0;                 // Maximum operating airspeed
    static constexpr Feet MIN_ALTITUDE = -1000.0;                // Minimum altitude (below sea level)
    static constexpr Feet MAX_ALTITUDE = 45000.0;                // Maximum operating altitude
    static constexpr Degrees MAX_PITCH_ANGLE = 30.0;             // Normal pitch limits
    static constexpr Degrees MAX_ROLL_ANGLE = 35.0;              // Normal roll limits
    static constexpr Degrees CRITICAL_PITCH_ANGLE = 50.0;        // Critical pitch angle
    static constexpr Degrees CRITICAL_ROLL_ANGLE = 60.0;         // Critical roll angle
    static constexpr Degrees MAX_AOA = 15.0;                     // Maximum angle of attack
    static constexpr Degrees CRITICAL_AOA = 20.0;                // Critical angle of attack
    
    // Cross-channel comparison tolerances
    static constexpr double SENSOR_TOLERANCE_AIRSPEED = 5.0;     // ±5 knots
    static constexpr double SENSOR_TOLERANCE_ALTITUDE = 100.0;   // ±100 feet
    static constexpr double SENSOR_TOLERANCE_ATTITUDE = 2.0;     // ±2 degrees
    static constexpr double COMMAND_TOLERANCE = 0.1;             // ±0.1 for control commands
    
    // Fault detection statistics
    mutable FaultStatistics statistics_;
};

} // namespace ap

#endif // FAULT_DETECTOR_H