#ifndef SENSOR_HARDWARE_FAULT_DETECTION_H
#define SENSOR_HARDWARE_FAULT_DETECTION_H

#include "ap_types.h"
#include <chrono>
#include <vector>
#include <map>
#include <mutex>
#include <bitset>

namespace ap {

/**
 * @brief Hardware fault detection for sensor line/board faults
 * 
 * Detects hardware-level faults including:
 * - Open circuit conditions
 * - Short circuit conditions
 * - Power supply faults
 * - Communication line faults
 * - Board-level component failures
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorHardwareFaultDetection {
public:
    /**
     * @brief Hardware fault types
     */
    enum class HardwareFaultType {
        NO_FAULT = 0,
        OPEN_CIRCUIT = 1,           // Open circuit on sensor line
        SHORT_CIRCUIT = 2,          // Short circuit condition
        POWER_FAULT = 3,            // Power supply fault
        COMM_LINE_FAULT = 4,        // Communication line fault
        BOARD_FAILURE = 5,          // Board-level component failure
        OVERVOLTAGE = 6,            // Overvoltage condition
        UNDERVOLTAGE = 7,           // Undervoltage condition
        OVERCURRENT = 8,            // Overcurrent condition
        OVERTEMPERATURE = 9,        // Overtemperature condition
        CHECKSUM_ERROR = 10,        // Persistent checksum errors
        TIMING_VIOLATION = 11,      // Hardware timing violations
        SIGNAL_INTEGRITY = 12,      // Signal integrity issues
        EMI_INTERFERENCE = 13,      // Electromagnetic interference
        CONNECTOR_FAULT = 14,       // Connector/pin fault
        GROUND_FAULT = 15          // Ground fault condition
    };
    
    /**
     * @brief Hardware fault severity levels
     */
    enum class FaultSeverity {
        NONE = 0,
        MINOR = 1,      // Degraded performance but operational
        MAJOR = 2,      // Significant degradation, backup required
        CRITICAL = 3    // Complete failure, immediate action required
    };
    
    /**
     * @brief Hardware fault detection result
     */
    struct HardwareFaultStatus {
        bool fault_detected;
        HardwareFaultType primary_fault;
        std::vector<HardwareFaultType> secondary_faults;
        FaultSeverity severity;
        std::string fault_description;
        std::chrono::steady_clock::time_point detection_time;
        double fault_confidence;  // 0.0 to 1.0
        
        // Diagnostic measurements
        double voltage_reading;
        double current_reading;
        double temperature_reading;
        double resistance_reading;
        int communication_errors;
        int checksum_failures;
        
        HardwareFaultStatus() : fault_detected(false), 
                               primary_fault(HardwareFaultType::NO_FAULT),
                               severity(FaultSeverity::NONE),
                               fault_confidence(0.0),
                               voltage_reading(0.0),
                               current_reading(0.0),
                               temperature_reading(0.0),
                               resistance_reading(0.0),
                               communication_errors(0),
                               checksum_failures(0) {}
    };
    
    /**
     * @brief Hardware monitoring configuration
     */
    struct HardwareMonitoringConfig {
        // Voltage thresholds
        double nominal_voltage = 5.0;
        double voltage_tolerance = 0.25;  // ±0.25V
        double overvoltage_threshold = 5.5;
        double undervoltage_threshold = 4.5;
        
        // Current thresholds
        double max_current_ma = 500.0;
        double quiescent_current_ma = 50.0;
        double overcurrent_threshold_ma = 600.0;
        
        // Temperature thresholds
        double max_temperature_c = 85.0;
        double warning_temperature_c = 70.0;
        
        // Communication thresholds
        int max_comm_errors_per_minute = 5;
        int max_checksum_failures_per_minute = 3;
        
        // Detection parameters
        double fault_detection_time_ms = 100.0;
        int consecutive_faults_for_confirmation = 3;
        bool enable_predictive_diagnostics = true;
        bool enable_intermittent_fault_detection = true;
    };
    
    SensorHardwareFaultDetection();
    ~SensorHardwareFaultDetection() = default;
    
    /**
     * @brief Set hardware monitoring configuration
     * @param config Monitoring configuration parameters
     */
    void setConfiguration(const HardwareMonitoringConfig& config);
    
    /**
     * @brief Perform comprehensive hardware fault detection
     * @param sensor_id Unique sensor identifier
     * @return Hardware fault status
     */
    HardwareFaultStatus detectHardwareFaults(const std::string& sensor_id);
    
    /**
     * @brief Check for open circuit condition
     * @param sensor_id Sensor identifier
     * @param line_resistance Measured line resistance in ohms
     * @return true if open circuit detected
     */
    bool detectOpenCircuit(const std::string& sensor_id, double line_resistance);
    
    /**
     * @brief Check for short circuit condition
     * @param sensor_id Sensor identifier
     * @param line_current Measured line current in mA
     * @param line_voltage Measured line voltage
     * @return true if short circuit detected
     */
    bool detectShortCircuit(const std::string& sensor_id, double line_current, double line_voltage);
    
    /**
     * @brief Check power supply health
     * @param sensor_id Sensor identifier
     * @param supply_voltage Measured supply voltage
     * @param supply_current Measured supply current in mA
     * @return Power fault type if detected
     */
    HardwareFaultType checkPowerSupply(const std::string& sensor_id, 
                                      double supply_voltage, 
                                      double supply_current);
    
    /**
     * @brief Detect communication line faults
     * @param sensor_id Sensor identifier
     * @param error_count Communication error count
     * @param signal_quality Signal quality metric (0-100)
     * @return true if communication fault detected
     */
    bool detectCommunicationFault(const std::string& sensor_id, 
                                 int error_count, 
                                 double signal_quality);
    
    /**
     * @brief Perform board-level diagnostics
     * @param sensor_id Sensor identifier
     * @param diagnostic_code Board diagnostic code
     * @return Board fault status
     */
    HardwareFaultStatus performBoardDiagnostics(const std::string& sensor_id, 
                                               uint32_t diagnostic_code);
    
    /**
     * @brief Detect intermittent faults using pattern analysis
     * @param sensor_id Sensor identifier
     * @return true if intermittent fault pattern detected
     */
    bool detectIntermittentFault(const std::string& sensor_id);
    
    /**
     * @brief Predict impending hardware failures
     * @param sensor_id Sensor identifier
     * @return Predicted time to failure in hours (0 if no prediction)
     */
    double predictTimeToFailure(const std::string& sensor_id);
    
    /**
     * @brief Get fault history for a sensor
     * @param sensor_id Sensor identifier
     * @param max_entries Maximum number of history entries
     * @return Vector of historical fault statuses
     */
    std::vector<HardwareFaultStatus> getFaultHistory(const std::string& sensor_id, 
                                                    size_t max_entries = 100) const;
    
    /**
     * @brief Clear fault history for a sensor
     * @param sensor_id Sensor identifier
     */
    void clearFaultHistory(const std::string& sensor_id);
    
    /**
     * @brief Get current fault status for all sensors
     * @return Map of sensor IDs to fault statuses
     */
    std::map<std::string, HardwareFaultStatus> getAllFaultStatuses() const;
    
    /**
     * @brief Enable/disable specific fault detection
     * @param fault_type Type of fault detection to enable/disable
     * @param enable true to enable, false to disable
     */
    void setFaultDetectionEnabled(HardwareFaultType fault_type, bool enable);
    
    /**
     * @brief Perform built-in hardware test
     * @param sensor_id Sensor identifier
     * @return Test result status
     */
    StatusCode performBuiltInHardwareTest(const std::string& sensor_id);
    
private:
    /**
     * @brief Analyze voltage measurements for faults
     * @param voltage Current voltage reading
     * @param history Historical voltage readings
     * @return Detected voltage fault type
     */
    HardwareFaultType analyzeVoltageFault(double voltage, 
                                         const std::vector<double>& history);
    
    /**
     * @brief Analyze current measurements for faults
     * @param current Current reading in mA
     * @param history Historical current readings
     * @return Detected current fault type
     */
    HardwareFaultType analyzeCurrentFault(double current, 
                                        const std::vector<double>& history);
    
    /**
     * @brief Detect signal integrity issues
     * @param signal_samples Signal sample data
     * @return true if signal integrity issue detected
     */
    bool detectSignalIntegrityIssue(const std::vector<double>& signal_samples);
    
    /**
     * @brief Calculate fault confidence based on multiple indicators
     * @param fault_indicators Various fault indicator values
     * @return Confidence level (0.0 to 1.0)
     */
    double calculateFaultConfidence(const std::map<std::string, double>& fault_indicators);
    
    /**
     * @brief Update fault statistics for trend analysis
     * @param sensor_id Sensor identifier
     * @param fault_status Current fault status
     */
    void updateFaultStatistics(const std::string& sensor_id, 
                              const HardwareFaultStatus& fault_status);
    
    // Configuration
    HardwareMonitoringConfig config_;
    
    // Fault detection state for each sensor
    struct SensorFaultState {
        HardwareFaultStatus current_status;
        std::vector<HardwareFaultStatus> fault_history;
        std::vector<double> voltage_history;
        std::vector<double> current_history;
        std::vector<double> temperature_history;
        int consecutive_fault_count;
        std::chrono::steady_clock::time_point last_fault_time;
        std::chrono::steady_clock::time_point monitoring_start_time;
        
        // Intermittent fault detection
        std::vector<std::chrono::steady_clock::time_point> fault_timestamps;
        int intermittent_fault_count;
        
        // Predictive diagnostics
        double degradation_rate;
        double estimated_time_to_failure_hours;
    };
    
    std::map<std::string, SensorFaultState> sensor_states_;
    
    // Fault detection enable flags
    std::bitset<16> fault_detection_enabled_;  // One bit per HardwareFaultType
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Constants
    static constexpr double OPEN_CIRCUIT_RESISTANCE_OHMS = 1000000.0;  // 1 MOhm
    static constexpr double SHORT_CIRCUIT_RESISTANCE_OHMS = 10.0;      // 10 Ohms
    static constexpr int HISTORY_SIZE = 100;
    static constexpr double SIGNAL_QUALITY_THRESHOLD = 70.0;  // 70% minimum
};

} // namespace ap

#endif // SENSOR_HARDWARE_FAULT_DETECTION_H