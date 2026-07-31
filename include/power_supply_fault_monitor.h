#ifndef POWER_SUPPLY_FAULT_MONITOR_H
#define POWER_SUPPLY_FAULT_MONITOR_H

#include "ap_types.h"
#include "hal/board_support_package.h"
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <deque>
#include <unordered_map>

namespace ap {

/**
 * @brief Power supply types for monitoring
 */
enum class PowerSupplyType {
    MAIN_28V_BUS_1,
    MAIN_28V_BUS_2,
    ESSENTIAL_28V_BUS,
    EMERGENCY_28V_BUS,
    AVIONICS_5V_RAIL,
    AVIONICS_3V3_RAIL,
    PROCESSOR_1V8_RAIL,
    PROCESSOR_1V2_RAIL,
    ACTUATOR_POWER_1,
    ACTUATOR_POWER_2,
    SENSOR_POWER_5V,
    SENSOR_POWER_12V
};

/**
 * @brief Power quality metrics
 */
struct PowerQualityMetrics {
    double voltage_rms;             // RMS voltage
    double current_rms;             // RMS current
    double power_factor;            // Power factor (0-1)
    double thd_voltage;             // Total harmonic distortion - voltage (%)
    double thd_current;             // Total harmonic distortion - current (%)
    double ripple_voltage;          // Voltage ripple (mV p-p)
    double noise_floor;             // Noise floor (mV RMS)
    double transient_count;         // Number of transients detected
    double frequency;               // Power frequency (Hz) for AC
};

/**
 * @brief Power supply health metrics
 */
struct PowerSupplyMetrics {
    PowerSupplyType type;
    
    // Basic measurements
    double voltage;                 // Instantaneous voltage (V)
    double current;                 // Instantaneous current (A)
    double power;                   // Power consumption (W)
    double temperature;             // Power supply temperature (°C)
    
    // Quality metrics
    PowerQualityMetrics quality;
    
    // Protection status
    bool overcurrent_protection_active;
    bool overvoltage_protection_active;
    bool undervoltage_lockout_active;
    bool thermal_shutdown_active;
    
    // Redundancy status
    bool primary_active;
    bool backup_active;
    bool load_sharing_active;
    
    TimePoint timestamp;
};

/**
 * @brief Power fault types
 */
enum class PowerFault {
    NONE,
    UNDERVOLTAGE,                   // Voltage below minimum
    OVERVOLTAGE,                    // Voltage above maximum
    OVERCURRENT,                    // Current exceeds limit
    OVERPOWER,                      // Power exceeds rating
    RIPPLE_EXCESSIVE,               // Excessive voltage ripple
    NOISE_EXCESSIVE,                // Excessive electrical noise
    HARMONIC_DISTORTION,            // High THD detected
    TRANSIENT_FAULT,                // Voltage/current transient
    PHASE_IMBALANCE,                // Three-phase imbalance
    FREQUENCY_DEVIATION,            // AC frequency out of range
    GROUND_FAULT,                   // Ground fault detected
    ISOLATION_FAULT,                // Isolation resistance low
    THERMAL_OVERLOAD,               // Temperature exceeded
    REDUNDANCY_LOSS,                // Lost redundant supply
    LOAD_SHARING_FAULT              // Load sharing imbalance
};

/**
 * @brief Power supply degradation indicators
 */
struct PowerDegradationIndicators {
    double capacitor_esr;           // Equivalent series resistance (mΩ)
    double capacitor_health;        // Capacitor health (0-1)
    double efficiency;              // Power conversion efficiency (%)
    double thermal_resistance;      // Thermal resistance (°C/W)
    uint32_t power_cycle_count;     // Number of power cycles
    double total_on_hours;          // Total operating hours
    double mtbf_remaining;          // Estimated MTBF remaining (hours)
};

/**
 * @brief Power supply health status
 */
struct PowerSupplyHealth {
    PowerSupplyType type;
    PowerFault primary_fault;
    double health_score;            // 0.0 (failed) to 1.0 (healthy)
    PowerDegradationIndicators degradation;
    
    // Fault history
    uint32_t fault_count;
    TimePoint last_fault_time;
    std::deque<std::pair<TimePoint, PowerFault>> fault_history;
    
    // Predictive maintenance
    bool requires_maintenance;
    std::string maintenance_reason;
    double estimated_time_to_failure_hours;
};

/**
 * @brief Power monitoring configuration
 * 
 * DAL: A (catastrophic failure condition)
 */
struct PowerMonitorConfig {
    // Voltage limits by rail type (can be customized per type)
    struct VoltageLimits {
        double nominal;             // Nominal voltage
        double min_operating;       // Minimum operating voltage
        double max_operating;       // Maximum operating voltage
        double undervoltage_fault;  // Undervoltage fault threshold
        double overvoltage_fault;   // Overvoltage fault threshold
    };
    
    // Default voltage limits
    VoltageLimits limits_28v = {28.0, 24.0, 32.0, 22.0, 34.0};
    VoltageLimits limits_5v = {5.0, 4.75, 5.25, 4.5, 5.5};
    VoltageLimits limits_3v3 = {3.3, 3.135, 3.465, 3.0, 3.6};
    VoltageLimits limits_1v8 = {1.8, 1.71, 1.89, 1.62, 1.98};
    VoltageLimits limits_1v2 = {1.2, 1.14, 1.26, 1.08, 1.32};
    VoltageLimits limits_12v = {12.0, 11.4, 12.6, 10.8, 13.2};
    
    // Current limits
    std::unordered_map<PowerSupplyType, double> current_limits = {
        {PowerSupplyType::MAIN_28V_BUS_1, 100.0},
        {PowerSupplyType::MAIN_28V_BUS_2, 100.0},
        {PowerSupplyType::ESSENTIAL_28V_BUS, 50.0},
        {PowerSupplyType::EMERGENCY_28V_BUS, 25.0},
        {PowerSupplyType::AVIONICS_5V_RAIL, 20.0},
        {PowerSupplyType::AVIONICS_3V3_RAIL, 15.0},
        {PowerSupplyType::PROCESSOR_1V8_RAIL, 10.0},
        {PowerSupplyType::PROCESSOR_1V2_RAIL, 15.0},
        {PowerSupplyType::ACTUATOR_POWER_1, 50.0},
        {PowerSupplyType::ACTUATOR_POWER_2, 50.0},
        {PowerSupplyType::SENSOR_POWER_5V, 5.0},
        {PowerSupplyType::SENSOR_POWER_12V, 3.0}
    };
    
    // Quality thresholds
    double max_ripple_mv = 50.0;            // Maximum ripple (mV p-p)
    double max_noise_mv = 10.0;             // Maximum noise (mV RMS)
    double max_thd_percent = 5.0;           // Maximum THD (%)
    double min_power_factor = 0.85;         // Minimum power factor
    
    // Temperature limits
    double temperature_warning = 70.0;       // Warning temperature (°C)
    double temperature_fault = 85.0;         // Fault temperature (°C)
    
    // Monitoring parameters
    Hertz monitor_frequency_hz = 1000.0;     // Power monitoring rate
    Hertz quality_check_frequency_hz = 10.0; // Quality analysis rate
    uint32_t transient_window_ms = 10;       // Transient detection window
    uint32_t trend_window_samples = 10000;   // Samples for trend analysis
    
    // Redundancy parameters
    double load_sharing_tolerance = 0.1;     // ±10% load sharing tolerance
    Milliseconds switchover_time_ms = 50.0;  // Max redundancy switchover time
};

/**
 * @brief Advanced power supply fault monitoring system
 * 
 * Enhanced monitoring of power supplies with predictive maintenance,
 * power quality analysis, and redundancy management. Complies with
 * DO-178C DAL A requirements for critical power monitoring.
 * 
 * @note Interfaces with HAL power monitoring
 * @note Provides early warning for power degradation
 * 
 * DAL: A (catastrophic failure condition)
 */
class PowerSupplyFaultMonitor {
public:
    /**
     * @brief Constructor
     * @param config Monitor configuration
     */
    explicit PowerSupplyFaultMonitor(const PowerMonitorConfig& config);
    
    /**
     * @brief Destructor
     */
    ~PowerSupplyFaultMonitor() = default;
    
    /**
     * @brief Update power supply metrics
     * @param metrics Current power metrics
     * @param dt Time since last update
     */
    void update(const std::vector<PowerSupplyMetrics>& metrics, double dt);
    
    /**
     * @brief Get health status for specific power supply
     * @param type Power supply type
     * @return Health status
     */
    PowerSupplyHealth getPowerSupplyHealth(PowerSupplyType type) const;
    
    /**
     * @brief Get all power supply health statuses
     * @return Vector of all power health statuses
     */
    std::vector<PowerSupplyHealth> getAllPowerHealth() const;
    
    /**
     * @brief Check if any critical power fault is active
     * @return true if critical fault detected
     */
    bool hasCriticalFault() const;
    
    /**
     * @brief Get power quality report
     * @param type Power supply type
     * @return Power quality metrics
     */
    PowerQualityMetrics getPowerQuality(PowerSupplyType type) const;
    
    /**
     * @brief Check redundancy status
     * @param primary Primary supply type
     * @param backup Backup supply type
     * @return true if redundancy is healthy
     */
    bool checkRedundancy(PowerSupplyType primary, PowerSupplyType backup) const;
    
    /**
     * @brief Predict time to failure
     * @param type Power supply type
     * @return Estimated hours to failure (infinity if healthy)
     */
    double predictTimeToFailure(PowerSupplyType type) const;
    
    /**
     * @brief Reset fault history
     * @param type Power supply type
     */
    void resetFaultHistory(PowerSupplyType type);
    
    /**
     * @brief Set HAL board support package
     * @param bsp Board support package instance
     */
    void setBoardSupportPackage(std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp);
    
    /**
     * @brief Get power consumption trend
     * @param type Power supply type
     * @return Power trend data (time, power) pairs
     */
    std::vector<std::pair<TimePoint, double>> getPowerTrend(PowerSupplyType type) const;
    
    /**
     * @brief Perform power supply built-in test
     * @return true if BIT passed
     */
    bool performBuiltInTest();
    
    /**
     * @brief Get monitor configuration
     * @return Current configuration
     */
    const PowerMonitorConfig& getConfig() const { return config_; }
    
    /**
     * @brief Force redundancy switchover test
     * @param primary Primary supply to switch from
     * @param backup Backup supply to switch to
     * @return true if switchover successful
     */
    bool testRedundancySwitchover(PowerSupplyType primary, PowerSupplyType backup);

private:
    /**
     * @brief Power monitor state
     */
    struct PowerMonitorState {
        PowerSupplyMetrics current_metrics;
        PowerSupplyHealth health;
        
        // Trend analysis
        std::deque<PowerSupplyMetrics> metrics_history;
        std::deque<std::pair<TimePoint, double>> power_trend;
        
        // Quality analysis
        PowerQualityMetrics quality_metrics;
        std::deque<double> voltage_samples;
        std::deque<double> current_samples;
        
        // Filtering
        double filtered_voltage = 0.0;
        double filtered_current = 0.0;
        double filtered_temperature = 0.0;
        
        // Fault detection
        TimePoint undervoltage_start;
        TimePoint overvoltage_start;
        TimePoint overcurrent_start;
        uint32_t transient_count = 0;
        
        // Degradation tracking
        double initial_efficiency = 0.95;
        double degradation_rate = 0.0;
        TimePoint last_maintenance;
    };
    
    /**
     * @brief Check voltage health
     * @param state Power monitor state
     * @param metrics Current metrics
     * @param limits Voltage limits
     * @return Detected fault type
     */
    PowerFault checkVoltageHealth(PowerMonitorState& state,
                                  const PowerSupplyMetrics& metrics,
                                  const PowerMonitorConfig::VoltageLimits& limits);
    
    /**
     * @brief Check current health
     * @param state Power monitor state
     * @param metrics Current metrics
     * @param type Power supply type
     * @return Detected fault type
     */
    PowerFault checkCurrentHealth(PowerMonitorState& state,
                                  const PowerSupplyMetrics& metrics,
                                  PowerSupplyType type);
    
    /**
     * @brief Analyze power quality
     * @param state Power monitor state
     * @param metrics Current metrics
     * @return Detected fault type
     */
    PowerFault analyzePowerQuality(PowerMonitorState& state,
                                   const PowerSupplyMetrics& metrics);
    
    /**
     * @brief Update degradation analysis
     * @param state Power monitor state
     * @param dt Time delta
     */
    void updateDegradationAnalysis(PowerMonitorState& state, double dt);
    
    /**
     * @brief Calculate health score
     * @param state Power monitor state
     * @return Health score (0.0 to 1.0)
     */
    double calculateHealthScore(const PowerMonitorState& state) const;
    
    /**
     * @brief Detect voltage transients
     * @param state Power monitor state
     * @param voltage Current voltage
     * @return true if transient detected
     */
    bool detectTransient(PowerMonitorState& state, double voltage);
    
    /**
     * @brief Calculate power quality metrics
     * @param state Power monitor state
     */
    void calculatePowerQuality(PowerMonitorState& state);
    
    /**
     * @brief Get voltage limits for supply type
     * @param type Power supply type
     * @return Voltage limits
     */
    PowerMonitorConfig::VoltageLimits getVoltageLimits(PowerSupplyType type) const;
    
    /**
     * @brief Log power event
     * @param type Power supply type
     * @param event Event description
     * @param severity Event severity
     */
    void logPowerEvent(PowerSupplyType type, const std::string& event,
                       const std::string& severity);

    // Configuration
    PowerMonitorConfig config_;
    
    // Monitor states for each power supply
    std::array<PowerMonitorState, 12> power_states_;
    
    // External interfaces
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp_;
    
    // Timing
    TimePoint last_update_time_;
    TimePoint last_quality_check_time_;
    TimePoint system_start_time_;
    
    // Statistics
    uint32_t total_fault_count_ = 0;
    uint32_t transient_count_ = 0;
    uint32_t switchover_count_ = 0;
    uint32_t bit_pass_count_ = 0;
    uint32_t bit_fail_count_ = 0;
    
    // Filter coefficients
    static constexpr double VOLTAGE_FILTER_ALPHA = 0.2;
    static constexpr double CURRENT_FILTER_ALPHA = 0.1;
    static constexpr double TEMP_FILTER_ALPHA = 0.05;
};

} // namespace ap

#endif // POWER_SUPPLY_FAULT_MONITOR_H