#ifndef FAULT_DETECTOR_H
#define FAULT_DETECTOR_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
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
 * @brief Fault detection and isolation system for the FCC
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

    mutable std::mutex mutex_;
    std::unordered_map<int, FaultStatus> faults_;
    std::atomic<FaultSeverity> highest_severity_;
    std::chrono::steady_clock::time_point last_check_time_;
};

} // namespace ap

#endif // FAULT_DETECTOR_H