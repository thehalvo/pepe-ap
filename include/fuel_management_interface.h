#ifndef FUEL_MANAGEMENT_INTERFACE_H
#define FUEL_MANAGEMENT_INTERFACE_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <map>
#include <functional>

namespace ap {

/**
 * @brief Fuel tank identification and types
 */
enum class FuelTankType : uint8_t {
    MAIN_LEFT = 0,      // Main left wing tank
    MAIN_RIGHT = 1,     // Main right wing tank
    CENTER = 2,         // Center tank
    AUXILIARY = 3,      // Auxiliary tank
    TIP_LEFT = 4,       // Left tip tank
    TIP_RIGHT = 5,      // Right tip tank
    RESERVE = 6,        // Reserve tank
    UNKNOWN = 7         // Unknown or invalid tank
};

/**
 * @brief Fuel sensor status and health
 */
enum class FuelSensorStatus : uint8_t {
    OPERATIONAL = 0,    // Sensor operating normally
    DEGRADED = 1,       // Sensor functioning but with reduced accuracy
    FAILED = 2,         // Sensor has failed
    MAINTENANCE = 3,    // Sensor requires maintenance
    UNKNOWN = 4         // Sensor status unknown
};

/**
 * @brief Fuel system operating modes
 */
enum class FuelSystemMode : uint8_t {
    NORMAL = 0,         // Normal fuel system operation
    MANUAL_OVERRIDE = 1, // Manual fuel system control
    EMERGENCY = 2,      // Emergency fuel system configuration
    MAINTENANCE = 3,    // Maintenance mode
    TRANSFER = 4,       // Fuel transfer mode
    JETTISON = 5        // Fuel jettison mode
};

/**
 * @brief Fuel quantity sensor data
 */
struct FuelQuantityData {
    double fuel_quantity_lbs = 0.0;        // Fuel quantity in pounds
    double fuel_quantity_gallons = 0.0;    // Fuel quantity in gallons (for display)
    double fuel_density_lbs_per_gal = 6.0; // Fuel density (typically 6.0 lbs/gal for Jet A)
    double sensor_accuracy_percent = 0.0;  // Sensor accuracy percentage
    FuelSensorStatus sensor_status = FuelSensorStatus::UNKNOWN;
    std::chrono::steady_clock::time_point last_update_time;
    bool data_valid = false;               // True if data is valid and current
    uint32_t consecutive_invalid_readings = 0; // Count of consecutive invalid readings
};

/**
 * @brief Fuel flow sensor data
 */
struct FuelFlowData {
    double fuel_flow_lbs_per_hour = 0.0;   // Fuel flow in pounds per hour
    double fuel_flow_gph = 0.0;            // Fuel flow in gallons per hour
    double instantaneous_flow = 0.0;       // Instantaneous fuel flow
    double average_flow_5min = 0.0;        // 5-minute average flow
    double average_flow_15min = 0.0;       // 15-minute average flow
    FuelSensorStatus sensor_status = FuelSensorStatus::UNKNOWN;
    std::chrono::steady_clock::time_point last_update_time;
    bool data_valid = false;               // True if data is valid and current
    uint32_t consecutive_invalid_readings = 0; // Count of consecutive invalid readings
};

/**
 * @brief Individual fuel tank data
 */
struct FuelTankData {
    FuelTankType tank_type;                // Type of fuel tank
    std::string tank_identifier;          // Tank identifier string
    FuelQuantityData quantity_data;        // Fuel quantity information
    FuelFlowData flow_data;               // Fuel flow information
    double max_capacity_lbs = 0.0;        // Maximum tank capacity in pounds
    double usable_capacity_lbs = 0.0;     // Usable fuel capacity in pounds
    double center_of_gravity_x = 0.0;     // Tank CG X-coordinate (for W&B)
    double center_of_gravity_y = 0.0;     // Tank CG Y-coordinate (for W&B)
    double center_of_gravity_z = 0.0;     // Tank CG Z-coordinate (for W&B)
    bool low_fuel_warning = false;        // Low fuel warning active
    bool critical_fuel_warning = false;   // Critical fuel warning active
    bool tank_pump_active = false;        // Tank fuel pump status
    bool tank_valve_open = false;         // Tank valve status
    std::chrono::steady_clock::time_point last_update_time;
};

/**
 * @brief Comprehensive fuel system data
 */
struct FuelSystemData {
    std::vector<FuelTankData> tank_data;   // Individual tank data
    double total_fuel_quantity_lbs = 0.0;  // Total fuel quantity in pounds
    double total_fuel_quantity_gallons = 0.0; // Total fuel quantity in gallons
    double total_fuel_flow_lbs_per_hour = 0.0; // Total fuel flow in lbs/hr
    double total_fuel_flow_gph = 0.0;      // Total fuel flow in gallons per hour
    double fuel_used_lbs = 0.0;            // Total fuel used since start
    double fuel_remaining_lbs = 0.0;       // Calculated remaining fuel
    double fuel_center_of_gravity_x = 0.0; // Current fuel CG X-coordinate
    double fuel_center_of_gravity_y = 0.0; // Current fuel CG Y-coordinate
    double fuel_center_of_gravity_z = 0.0; // Current fuel CG Z-coordinate
    std::chrono::milliseconds time_to_fuel_exhaustion; // Estimated time to fuel exhaustion
    FuelSystemMode operating_mode = FuelSystemMode::NORMAL;
    bool low_fuel_warning = false;         // System-wide low fuel warning
    bool critical_fuel_warning = false;    // System-wide critical fuel warning
    bool fuel_imbalance_warning = false;   // Fuel imbalance warning
    bool fuel_system_fault = false;        // General fuel system fault
    std::chrono::steady_clock::time_point last_update_time;
    bool data_valid = false;               // True if overall data is valid
};

/**
 * @brief Fuel management performance metrics for certification
 */
struct FuelPerformanceMetrics {
    double current_update_rate_hz = 0.0;   // Current data update rate
    double avg_update_rate_hz = 0.0;       // Average update rate
    double min_update_rate_hz = 0.0;       // Minimum achieved update rate
    double max_data_latency_ms = 0.0;      // Maximum data latency
    double avg_data_latency_ms = 0.0;      // Average data latency
    double sensor_accuracy_percent = 0.0;  // Overall sensor accuracy
    uint32_t total_updates = 0;            // Total data updates processed
    uint32_t sensor_faults = 0;            // Number of sensor faults detected
    uint32_t data_validation_failures = 0; // Data validation failures
    uint32_t timing_violations = 0;        // Timing constraint violations
    bool timing_compliance = true;         // True if timing requirements met
    bool accuracy_compliance = true;       // True if accuracy requirements met
    std::chrono::steady_clock::time_point last_update_time;
    std::chrono::steady_clock::time_point monitoring_start_time;
};

/**
 * @brief Fuel management validation criteria per DO-178C requirements
 */
struct FuelValidationCriteria {
    static constexpr double MIN_UPDATE_RATE_HZ = 10.0;          // Minimum 10Hz update rate
    static constexpr double MAX_DATA_LATENCY_MS = 100.0;        // Maximum 100ms data latency
    static constexpr double MAX_SENSOR_ACCURACY_ERROR = 2.0;    // Maximum 2% sensor accuracy error
    static constexpr double FUEL_QUANTITY_TOLERANCE_LBS = 50.0; // ±50 lbs fuel quantity tolerance
    static constexpr double FUEL_FLOW_TOLERANCE_GPH = 5.0;      // ±5 GPH fuel flow tolerance
    static constexpr double LOW_FUEL_WARNING_THRESHOLD = 0.15;  // 15% of capacity for low fuel warning
    static constexpr double CRITICAL_FUEL_WARNING_THRESHOLD = 0.05; // 5% of capacity for critical warning
    static constexpr double FUEL_IMBALANCE_THRESHOLD_LBS = 200.0; // 200 lbs imbalance threshold
    static constexpr auto MAX_DATA_AGE = std::chrono::milliseconds(2000); // Maximum age of fuel data
    static constexpr uint32_t MAX_CONSECUTIVE_INVALID_READINGS = 5; // Max consecutive invalid readings
};

/**
 * @brief Base class for fuel sensors
 * 
 * DAL: B (hazardous failure condition - fuel system failures can impact flight safety)
 */
class FuelSensor {
public:
    virtual ~FuelSensor() = default;
    
    /**
     * @brief Initialize the fuel sensor
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Read sensor data
     * @return Status code indicating success or failure
     */
    virtual StatusCode read() = 0;
    
    /**
     * @brief Check if sensor is operating normally
     * @return True if sensor is valid and operational
     */
    virtual bool isValid() const = 0;
    
    /**
     * @brief Get sensor identifier
     * @return Sensor identifier string
     */
    virtual std::string getSensorId() const = 0;
    
    /**
     * @brief Get sensor status
     * @return Current sensor status
     */
    virtual FuelSensorStatus getSensorStatus() const = 0;
    
    /**
     * @brief Get time of last sensor update
     * @return Time of last successful sensor reading
     */
    virtual std::chrono::steady_clock::time_point getLastUpdateTime() const = 0;
    
    /**
     * @brief Run built-in test on sensor
     * @return Status code indicating test result
     */
    virtual StatusCode runBuiltInTest() = 0;
};

/**
 * @brief Fuel quantity sensor interface
 * 
 * DAL: B (hazardous failure condition)
 */
class FuelQuantitySensor : public FuelSensor {
public:
    /**
     * @brief Get fuel quantity data
     * @return Current fuel quantity data
     */
    virtual FuelQuantityData getFuelQuantityData() const = 0;
    
    /**
     * @brief Get fuel tank type this sensor monitors
     * @return Fuel tank type
     */
    virtual FuelTankType getTankType() const = 0;
    
    /**
     * @brief Calibrate sensor with known fuel quantity
     * @param known_quantity_lbs Known fuel quantity for calibration
     * @return Status code indicating calibration result
     */
    virtual StatusCode calibrate(double known_quantity_lbs) = 0;
};

/**
 * @brief Fuel flow sensor interface
 * 
 * DAL: B (hazardous failure condition)
 */
class FuelFlowSensor : public FuelSensor {
public:
    /**
     * @brief Get fuel flow data
     * @return Current fuel flow data
     */
    virtual FuelFlowData getFuelFlowData() const = 0;
    
    /**
     * @brief Get fuel tank type this sensor monitors
     * @return Fuel tank type
     */
    virtual FuelTankType getTankType() const = 0;
    
    /**
     * @brief Reset fuel flow integrator
     * @return Status code indicating reset result
     */
    virtual StatusCode resetFlowIntegrator() = 0;
};

/**
 * @brief Fuel Management Interface for comprehensive fuel system integration
 * 
 * Provides comprehensive fuel system monitoring and management capabilities including:
 * - Multiple fuel tank monitoring and management
 * - Fuel quantity and flow measurement with redundancy
 * - Fuel system health monitoring and fault detection
 * - Integration with flight management system for fuel planning
 * - Weight and balance calculations for fuel distribution
 * - Fuel system alerts and warnings
 * - Emergency fuel management procedures
 * 
 * DO-178C DAL B Compliance Features:
 * - Real-time fuel data validation with timing constraints
 * - Sensor redundancy and cross-checking for critical measurements
 * - Comprehensive fault detection and isolation
 * - Built-in test capabilities for all fuel sensors
 * - Thread-safe operations with mutex protection
 * - Comprehensive logging for certification evidence
 * - Integration with existing avionics bus systems
 * 
 * Safety Features:
 * - Low fuel and critical fuel warnings
 * - Fuel imbalance detection and alerts
 * - Fuel system fault detection and isolation
 * - Emergency fuel management procedures
 * - Integration with flight envelope protection for fuel-limited operations
 * - Fuel center of gravity calculations for weight and balance
 * 
 * DAL: B (hazardous failure condition - fuel system failures can impact flight safety)
 */
class FuelManagementInterface {
public:
    // DO-178C DAL B performance constraints
    static constexpr double MIN_UPDATE_RATE_HZ = 10.0;         // Minimum 10Hz update rate
    static constexpr double MAX_DATA_LATENCY_MS = 100.0;       // Maximum 100ms data latency
    static constexpr double MAX_SENSOR_ACCURACY_ERROR = 2.0;   // Maximum 2% sensor accuracy error
    static constexpr double MAX_FAULT_DETECTION_TIME_MS = 500.0; // Maximum 500ms fault detection time
    
    // Fuel system operational limits
    static constexpr double LOW_FUEL_WARNING_THRESHOLD = 0.15; // 15% of capacity
    static constexpr double CRITICAL_FUEL_WARNING_THRESHOLD = 0.05; // 5% of capacity
    static constexpr double FUEL_IMBALANCE_THRESHOLD_LBS = 200.0; // 200 lbs imbalance threshold
    static constexpr uint32_t MAX_FUEL_TANKS = 8;              // Maximum number of fuel tanks
    
    /**
     * @brief Constructor
     * @param config System configuration parameters
     */
    explicit FuelManagementInterface(const std::map<std::string, double>& config = {});
    
    ~FuelManagementInterface();
    
    /**
     * @brief Initialize fuel management system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Shutdown fuel management system
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();
    
    /**
     * @brief Add fuel quantity sensor to system
     * @param sensor Unique pointer to fuel quantity sensor
     * @return Status code indicating success or failure
     */
    StatusCode addFuelQuantitySensor(std::unique_ptr<FuelQuantitySensor> sensor);
    
    /**
     * @brief Add fuel flow sensor to system
     * @param sensor Unique pointer to fuel flow sensor
     * @return Status code indicating success or failure
     */
    StatusCode addFuelFlowSensor(std::unique_ptr<FuelFlowSensor> sensor);
    
    /**
     * @brief Update fuel system data from all sensors
     * @return Status code indicating success or failure
     */
    StatusCode updateFuelData();
    
    /**
     * @brief Get comprehensive fuel system data
     * @return Current fuel system data structure
     */
    FuelSystemData getFuelSystemData() const;
    
    /**
     * @brief Get fuel data for specific tank
     * @param tank_type Type of fuel tank to query
     * @return Fuel tank data, empty if tank not found
     */
    FuelTankData getFuelTankData(FuelTankType tank_type) const;
    
    /**
     * @brief Get total fuel quantity across all tanks
     * @return Total fuel quantity in pounds
     */
    double getTotalFuelQuantity() const;
    
    /**
     * @brief Get total fuel flow across all tanks
     * @return Total fuel flow in gallons per hour
     */
    double getTotalFuelFlow() const;
    
    /**
     * @brief Get current fuel center of gravity
     * @param cg_x Reference to store X-coordinate of fuel CG
     * @param cg_y Reference to store Y-coordinate of fuel CG
     * @param cg_z Reference to store Z-coordinate of fuel CG
     * @return Status code indicating success or failure
     */
    StatusCode getFuelCenterOfGravity(double& cg_x, double& cg_y, double& cg_z) const;
    
    /**
     * @brief Calculate estimated time to fuel exhaustion
     * @param current_fuel_flow_gph Current fuel flow in gallons per hour
     * @return Estimated time to fuel exhaustion in milliseconds
     */
    std::chrono::milliseconds getTimeToFuelExhaustion(double current_fuel_flow_gph) const;
    
    /**
     * @brief Check for fuel system warnings and alerts
     * @return Vector of active fuel system warnings
     */
    std::vector<std::string> getFuelSystemWarnings() const;
    
    /**
     * @brief Validate fuel system data against requirements
     * @param fuel_data Fuel system data to validate
     * @return Status code indicating validation result
     */
    StatusCode validateFuelSystemData(const FuelSystemData& fuel_data) const;
    
    /**
     * @brief Run built-in tests on all fuel sensors
     * @return Status code indicating overall test result
     */
    StatusCode runBuiltInTests();
    
    /**
     * @brief Get fuel management performance metrics
     * @return Performance metrics for certification compliance
     */
    FuelPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Set fuel system operating mode
     * @param mode Desired fuel system operating mode
     * @return Status code indicating success or failure
     */
    StatusCode setFuelSystemMode(FuelSystemMode mode);
    
    /**
     * @brief Get current fuel system operating mode
     * @return Current fuel system operating mode
     */
    FuelSystemMode getFuelSystemMode() const;
    
    /**
     * @brief Enable or disable fuel system component
     * @param component_name Name of fuel system component
     * @param enable True to enable, false to disable
     * @return Status code indicating success or failure
     */
    StatusCode enableFuelSystemComponent(const std::string& component_name, bool enable);
    
    /**
     * @brief Get fuel system component status
     * @param component_name Name of fuel system component
     * @return True if component is enabled and operational
     */
    bool getFuelSystemComponentStatus(const std::string& component_name) const;
    
    /**
     * @brief Check if fuel system is operational
     * @return True if fuel system is operational, false otherwise
     */
    bool isFuelSystemOperational() const;
    
    /**
     * @brief Get count of operational fuel quantity sensors
     * @return Number of operational fuel quantity sensors
     */
    uint32_t getOperationalQuantitySensorCount() const;
    
    /**
     * @brief Get count of operational fuel flow sensors
     * @return Number of operational fuel flow sensors
     */
    uint32_t getOperationalFlowSensorCount() const;
    
    /**
     * @brief Generate fuel system compliance report for certification
     * @return Map of compliance metrics and status
     */
    std::map<std::string, std::string> generateComplianceReport() const;
    
    /**
     * @brief Handle fuel system emergency procedures
     * @param emergency_type Type of fuel system emergency
     * @return Status code indicating emergency response result
     */
    StatusCode handleFuelSystemEmergency(const std::string& emergency_type);
    
    /**
     * @brief Set fuel system configuration parameters
     * @param config_name Configuration parameter name
     * @param config_value Configuration parameter value
     * @return Status code indicating success or failure
     */
    StatusCode setFuelSystemConfig(const std::string& config_name, double config_value);
    
    /**
     * @brief Get fuel system configuration parameter
     * @param config_name Configuration parameter name
     * @return Configuration parameter value, or 0.0 if not found
     */
    double getFuelSystemConfig(const std::string& config_name) const;
    
    /**
     * @brief Process fuel system data for integration with other systems
     * @param aircraft_state Current aircraft state
     * @return Status code indicating processing result
     */
    StatusCode processSystemIntegration(const AircraftState& aircraft_state);

private:
    /**
     * @brief Validate individual fuel sensor data
     * @param sensor_data Sensor data to validate
     * @return True if data is valid, false otherwise
     */
    bool validateSensorData(const FuelQuantityData& sensor_data) const;
    bool validateSensorData(const FuelFlowData& sensor_data) const;
    
    /**
     * @brief Update fuel system performance metrics
     * @param latency_ms Current data latency in milliseconds
     * @param update_rate_hz Current update rate in Hz
     */
    void updatePerformanceMetrics(double latency_ms, double update_rate_hz);
    
    /**
     * @brief Detect fuel system faults and anomalies
     * @return Status code indicating fault detection result
     */
    StatusCode detectFuelSystemFaults();
    
    /**
     * @brief Calculate fuel center of gravity from tank data
     * @param tank_data Vector of fuel tank data
     * @param cg_x Reference to store calculated X-coordinate
     * @param cg_y Reference to store calculated Y-coordinate
     * @param cg_z Reference to store calculated Z-coordinate
     * @return Status code indicating calculation result
     */
    StatusCode calculateFuelCenterOfGravity(const std::vector<FuelTankData>& tank_data,
                                           double& cg_x, double& cg_y, double& cg_z) const;
    
    /**
     * @brief Check for fuel system warnings
     * @param fuel_data Current fuel system data
     * @return Vector of detected warnings
     */
    std::vector<std::string> checkFuelSystemWarnings(const FuelSystemData& fuel_data) const;
    
    /**
     * @brief Validate fuel system timing requirements
     * @param current_time Current system time
     * @return True if timing requirements are met
     */
    bool validateTimingRequirements(std::chrono::steady_clock::time_point current_time) const;
    
    /**
     * @brief Log fuel system operation for certification audit
     * @param operation Operation description
     * @param result Operation result
     * @param additional_data Additional audit data
     */
    void logFuelSystemOperation(const std::string& operation, 
                               StatusCode result, 
                               const std::string& additional_data = "") const;
    
    /**
     * @brief Cross-validate fuel data between redundant sensors
     * @return Status code indicating cross-validation result
     */
    StatusCode crossValidateFuelData();
    
    /**
     * @brief Handle fuel sensor failure and fallback procedures
     * @param failed_sensor_id ID of failed sensor
     * @return Status code indicating failure handling result
     */
    StatusCode handleSensorFailure(const std::string& failed_sensor_id);

    // Fuel sensors
    std::vector<std::unique_ptr<FuelQuantitySensor>> fuel_quantity_sensors_;
    std::vector<std::unique_ptr<FuelFlowSensor>> fuel_flow_sensors_;
    
    // Current fuel system state
    FuelSystemData current_fuel_data_;
    FuelSystemMode current_operating_mode_;
    
    // Performance monitoring
    FuelPerformanceMetrics performance_metrics_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point system_start_time_;
    
    // Configuration parameters
    std::map<std::string, double> system_config_;
    
    // System status and health
    std::atomic<bool> system_initialized_;
    std::atomic<bool> system_operational_;
    std::vector<std::string> system_faults_;
    std::vector<std::string> active_warnings_;
    
    // Component status tracking
    std::map<std::string, bool> component_status_;
    
    // Thread safety
    mutable std::mutex data_mutex_;
    mutable std::mutex sensor_mutex_;
    mutable std::mutex config_mutex_;
    mutable std::mutex fault_mutex_;
    
    // Certification and audit logging
    mutable std::vector<std::string> certification_log_;
    
    // Fuel system fault detection
    std::chrono::steady_clock::time_point last_fault_check_;
    uint32_t consecutive_fault_checks_;
    
    // Emergency procedures state
    bool emergency_procedures_active_;
    std::string active_emergency_type_;
    
    // Integration with other systems
    std::function<void(const FuelSystemData&)> fms_integration_callback_;
    std::function<void(const FuelSystemData&)> fcc_integration_callback_;
};

/**
 * @brief Fuel System Manager for coordinating multiple fuel management interfaces
 * 
 * Manages multiple fuel management interfaces and provides system-level coordination.
 * Handles fuel system integration with flight management and control systems.
 * 
 * DAL: B (hazardous failure condition)
 */
class FuelSystemManager {
public:
    /**
     * @brief Constructor
     * @param primary_interface Primary fuel management interface
     */
    explicit FuelSystemManager(std::shared_ptr<FuelManagementInterface> primary_interface);
    
    ~FuelSystemManager() = default;
    
    /**
     * @brief Initialize fuel system manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Add backup fuel management interface
     * @param backup_interface Backup fuel management interface
     * @return Status code indicating success or failure
     */
    StatusCode addBackupInterface(std::shared_ptr<FuelManagementInterface> backup_interface);
    
    /**
     * @brief Process fuel system management
     * @param aircraft_state Current aircraft state
     * @return Status code indicating processing result
     */
    StatusCode processFuelSystemManagement(const AircraftState& aircraft_state);
    
    /**
     * @brief Get consolidated fuel system data
     * @return Consolidated fuel system data from all interfaces
     */
    FuelSystemData getConsolidatedFuelData() const;
    
    /**
     * @brief Check fuel system redundancy status
     * @return True if redundancy requirements are met
     */
    bool checkFuelSystemRedundancy() const;

private:
    std::shared_ptr<FuelManagementInterface> primary_interface_;
    std::vector<std::shared_ptr<FuelManagementInterface>> backup_interfaces_;
    mutable std::mutex manager_mutex_;
};

} // namespace ap

#endif // FUEL_MANAGEMENT_INTERFACE_H