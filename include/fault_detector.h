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
#include <set>
#include <Eigen/Dense>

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
 * Implements sophisticated fault detection capabilities as per DO-178C DAL B requirements:
 * - Advanced sensor fault detection and isolation (200ms requirement)
 * - Multiple detection algorithms (statistical, model-based, signal-based)
 * - Sensor data validation and reasonableness checks
 * - Control loop health monitoring and anomaly detection  
 * - Timing constraint violation detection
 * - Cross-channel comparison for redundant systems
 * - Input data discrepancy detection within 100 ms
 * - Continuous monitoring of flight envelope parameters
 * - Built-in self-tests and sensor redundancy management
 * - Innovation-based fault detection using Kalman filter residuals
 * - Cross-sensor validation and consistency monitoring
 * 
 * DAL: B (hazardous failure condition)
 */
class FaultDetector {
public:
    static constexpr double SENSOR_TOLERANCE_AIRSPEED = 5.0;
    static constexpr double SENSOR_TOLERANCE_ALTITUDE = 100.0;
    static constexpr double SENSOR_TOLERANCE_ATTITUDE = 2.0;
    static constexpr Milliseconds MAX_SENSOR_DISCREPANCY_DETECTION_TIME_MS = 100.0;

    struct RealtimeFaultReport {
        uint64_t fault_flags = 0;
        FaultSeverity highest_severity = FaultSeverity::NONE;
        // Detection latency is recorded only on the first observation of a discrepancy.
        Milliseconds detection_time_ms = 0.0;
        Milliseconds evaluation_time_ms = 0.0;
        bool detection_time_valid = true;
        bool critical_control_fault = false;

        bool hasFaults() const noexcept {
            return fault_flags != 0;
        }
    };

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

    bool detectFaultsComprehensive(const SensorData& sensor_data,
                                   const ControlCommands& commands,
                                   Milliseconds cycle_time,
                                   double cpu_utilization);

    RealtimeFaultReport evaluateRealtime(const SensorData& sensor_data,
                                         const ControlCommands& commands,
                                         Milliseconds cycle_time,
                                         double cpu_utilization,
                                         TimePoint detection_time = TimePoint{}) noexcept;

    RealtimeFaultReport recordInputDiscrepancy(
        TimePoint source_time,
        TimePoint detection_time = TimePoint{}) noexcept;
    void clearInputDiscrepancy() noexcept;
    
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
        uint32_t drift_faults = 0;
        uint32_t spike_faults = 0;
        uint32_t frozen_faults = 0;
        uint32_t isolation_events = 0;
        Milliseconds max_detection_time = 0.0;
        Milliseconds avg_detection_time = 0.0;
        uint64_t timed_discrepancies = 0;
        uint64_t untimed_discrepancies = 0;
        Milliseconds max_evaluation_time = 0.0;
        Milliseconds avg_evaluation_time = 0.0;
        bool meets_200ms_requirement = true;
        bool meets_100ms_requirement = true;
    };
    
    FaultStatistics getStatistics() const;
    
    /**
     * @brief Run sophisticated sensor fault detection and isolation
     * @param sensor_data Current sensor data from all channels
     * @param kalman_innovations Innovation vectors from Kalman filters (optional)
     * @return true if any sensor faults were detected or isolated, false otherwise
     * 
     * This method implements sophisticated sensor FDI algorithms:
     * - Statistical Process Control (SPC) for drift detection
     * - Innovation-based detection using Kalman filter residuals
     * - Signal analysis for frozen values and spikes
     * - Cross-sensor comparison for consistency checks
     * - Model-based detection using aircraft dynamics
     * 
     * Must complete within 200ms per DO-178C DAL B requirements
     */
    bool detectSensorFaultsAdvanced(const std::vector<SensorData>& sensor_data, 
                                   const std::vector<Eigen::VectorXd>& kalman_innovations = {});
    
    /**
     * @brief Isolate a faulty sensor from the system
     * @param sensor_id Identifier of the sensor to isolate
     * @param fault_type Type of fault detected
     * @return Status code indicating success or failure
     */
    StatusCode isolateSensor(const std::string& sensor_id, FaultSeverity fault_type);
    
    /**
     * @brief Get isolated sensors list
     * @return Vector of isolated sensor identifiers
     */
    std::vector<std::string> getIsolatedSensors() const;
    
    /**
     * @brief Check if sensor redundancy is available
     * @param sensor_type Type of sensor (airspeed, altitude, attitude, etc.)
     * @return true if redundancy is available, false otherwise
     */
    bool hasRedundancy(const std::string& sensor_type) const;
    
    /**
     * @brief Validate sensor data using multiple algorithms
     * @param sensor_data Sensor data to validate
     * @param sensor_id Sensor identifier
     * @return Validation result with confidence level
     */
    struct ValidationResult {
        bool is_valid;
        double confidence;
        std::string failure_reason;
        FaultSeverity severity;
    };
    
    ValidationResult validateSensorAdvanced(const SensorData& sensor_data, const std::string& sensor_id);
    
    /**
     * @brief Run built-in self-tests on all sensors
     * @return Status code indicating overall test result
     */
    StatusCode runBuiltInTests();

private:
    void recordDetectionLatency(RealtimeFaultReport& report,
                                TimePoint source_time,
                                TimePoint detection_time) noexcept;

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
    
    // Advanced sensor fault detection methods
    
    /**
     * @brief Detect frozen sensor values using statistical analysis
     * @param sensor_id Sensor identifier
     * @param current_value Current sensor value
     * @return true if frozen value detected, false otherwise
     */
    bool detectFrozenValue(const std::string& sensor_id, double current_value);
    
    /**
     * @brief Detect sensor drift using Statistical Process Control
     * @param sensor_id Sensor identifier
     * @param current_value Current sensor value
     * @return true if drift detected, false otherwise
     */
    bool detectSensorDrift(const std::string& sensor_id, double current_value);
    
    /**
     * @brief Detect sensor spikes using outlier detection
     * @param sensor_id Sensor identifier
     * @param current_value Current sensor value
     * @return true if spike detected, false otherwise
     */
    bool detectSensorSpike(const std::string& sensor_id, double current_value);
    
    /**
     * @brief Detect faults using Kalman filter innovations
     * @param innovations Innovation vectors from Kalman filters
     * @return true if innovation-based faults detected, false otherwise
     */
    bool detectInnovationFaults(const std::vector<Eigen::VectorXd>& innovations);
    
    /**
     * @brief Perform cross-sensor validation
     * @param sensor_data Vector of sensor data from multiple sources
     * @return true if cross-sensor faults detected, false otherwise
     */
    bool detectCrossSensorFaults(const std::vector<SensorData>& sensor_data);
    
    /**
     * @brief Update running statistics for a sensor
     * @param sensor_id Sensor identifier
     * @param value New sensor value
     */
    void updateRunningStatistics(const std::string& sensor_id, double value);
    
    /**
     * @brief Get sensor identifier from sensor data and type
     * @param sensor_type Type of sensor (airspeed, altitude, etc.)
     * @param channel_id Channel identifier
     * @return Sensor identifier string
     */
    std::string getSensorId(const std::string& sensor_type, int channel_id) const;
    
    /**
     * @brief Initialize sensor redundancy mapping
     */
    void initializeSensorRedundancy();
    
    /**
     * @brief Check if sensor type has sufficient redundancy after isolation
     * @param sensor_type Type of sensor
     * @param sensor_id Sensor being isolated
     * @return true if sufficient redundancy remains, false otherwise
     */
    bool checkRedundancyAfterIsolation(const std::string& sensor_type, const std::string& sensor_id) const;

    // Core fault tracking
    mutable std::mutex mutex_;
    std::unordered_map<int, FaultStatus> faults_;
    std::atomic<FaultSeverity> highest_severity_;
    std::atomic<FaultSeverity> realtime_highest_severity_{FaultSeverity::NONE};
    std::atomic<uint64_t> realtime_fault_cycles_{0};
    std::atomic<uint64_t> realtime_critical_cycles_{0};
    std::atomic<uint64_t> realtime_major_cycles_{0};
    std::atomic<uint64_t> realtime_detection_samples_{0};
    std::atomic<uint64_t> realtime_detection_time_sum_ns_{0};
    std::atomic<uint64_t> realtime_max_detection_time_ns_{0};
    std::atomic<uint64_t> realtime_invalid_detection_samples_{0};
    std::atomic<uint64_t> realtime_evaluation_samples_{0};
    std::atomic<uint64_t> realtime_evaluation_time_sum_ns_{0};
    std::atomic<uint64_t> realtime_max_evaluation_time_ns_{0};
    std::atomic<uint64_t> realtime_active_sensor_fault_flags_{0};
    std::atomic<bool> realtime_input_discrepancy_latched_{false};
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

    struct RealtimeSensorHistory {
        static constexpr size_t CAPACITY = 20;
        std::array<double, CAPACITY> airspeed{};
        std::array<double, CAPACITY> altitude{};
        size_t next = 0;
        size_t count = 0;
    } realtime_sensor_history_;
    
    // Performance and timing thresholds (DO-178C requirements)
    static constexpr Milliseconds MAX_CYCLE_TIME = 20.0;          // 20ms max cycle time
    static constexpr Milliseconds MAX_TOTAL_LATENCY = 40.0;       // 40ms max end-to-end latency
    static constexpr double MAX_CPU_UTILIZATION = 70.0;          // 70% max CPU utilization
    static constexpr Milliseconds FAULT_DETECTION_TIMEOUT = 200.0; // 200ms fault detection requirement (updated)
    
    // Advanced fault detection parameters
    static constexpr double DRIFT_DETECTION_THRESHOLD = 3.0;      // 3-sigma threshold for drift detection
    static constexpr double SPIKE_DETECTION_THRESHOLD = 5.0;      // 5-sigma threshold for spike detection
    static constexpr double INNOVATION_THRESHOLD = 3.0;           // Innovation-based fault threshold
    static constexpr size_t MIN_SAMPLES_FOR_DETECTION = 10;       // Minimum samples for statistical analysis
    static constexpr size_t DETECTION_WINDOW_SIZE = 20;           // Window size for trend analysis
    static constexpr double FROZEN_VALUE_THRESHOLD = 0.001;       // Threshold for detecting frozen values
    static constexpr int MAX_FROZEN_SAMPLES = 5;                  // Max consecutive frozen samples
    
    // Sensor isolation and redundancy
    std::set<std::string> isolated_sensors_;
    std::unordered_map<std::string, std::vector<std::string>> sensor_redundancy_map_;
    std::unordered_map<std::string, std::vector<double>> sensor_value_history_;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_sensor_update_;
    std::unordered_map<std::string, int> frozen_value_count_;
    std::unordered_map<std::string, int> drift_value_count_;
    
    // Advanced detection algorithm data
    std::unordered_map<std::string, double> sensor_running_mean_;
    std::unordered_map<std::string, double> sensor_running_variance_;
    std::unordered_map<std::string, size_t> sensor_sample_count_;
    
    // Flight envelope limits for protection
    static constexpr Knots MIN_AIRSPEED = 50.0;                  // Minimum safe airspeed
    static constexpr Knots MAX_AIRSPEED = 600.0;                 // Maximum operating airspeed
    static constexpr Feet MIN_ALTITUDE = -1000.0;                // Minimum altitude (below sea level)
    static constexpr Feet MAX_ALTITUDE = 45000.0;                // Maximum operating altitude
    static constexpr Degrees MAX_PITCH_ANGLE = 30.0;             // Normal pitch limits
    static constexpr Degrees MAX_ROLL_ANGLE = 35.0;              // Normal roll limits
    static constexpr Degrees CRITICAL_PITCH_ANGLE = 50.0;        // Critical pitch angle
    static constexpr Degrees CRITICAL_ROLL_ANGLE = 60.0;         // Critical roll angle
    static constexpr Degrees MAX_AOA = 15.0;                     // Maximum angle of attack
    static constexpr Degrees CRITICAL_AOA = 20.0;                // Critical angle of attack
    
    // Cross-channel comparison tolerances
    static constexpr double COMMAND_TOLERANCE = 0.1;             // ±0.1 for control commands
    
    // Fault detection statistics
    mutable FaultStatistics statistics_;
};

} // namespace ap

#endif // FAULT_DETECTOR_H
