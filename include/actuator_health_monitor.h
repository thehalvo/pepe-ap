#ifndef ACTUATOR_HEALTH_MONITOR_H
#define ACTUATOR_HEALTH_MONITOR_H

#include "ap_types.h"
#include "hal/hal_types.h"
#include "control_surface_feedback_monitor.h"
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <deque>

namespace ap {

/**
 * @brief Actuator types for health monitoring
 */
enum class ActuatorType {
    ELEVATOR_PRIMARY,
    ELEVATOR_BACKUP,
    AILERON_LEFT_PRIMARY,
    AILERON_LEFT_BACKUP,
    AILERON_RIGHT_PRIMARY,
    AILERON_RIGHT_BACKUP,
    RUDDER_PRIMARY,
    RUDDER_BACKUP,
    TRIM_ELEVATOR,
    TRIM_RUDDER,
    SPOILER_LEFT,
    SPOILER_RIGHT
};

/**
 * @brief Actuator health metrics
 */
struct ActuatorHealthMetrics {
    ActuatorType type;
    
    // Electrical parameters
    double voltage;                 // Supply voltage (V)
    double current;                 // Current draw (A)
    double power;                   // Power consumption (W)
    bool voltage_in_range;          // Voltage within limits
    bool current_in_range;          // Current within limits
    
    // Mechanical parameters
    double position_feedback;       // Actuator position (normalized)
    double force_feedback;          // Load force (N)
    double temperature;             // Actuator temperature (°C)
    double vibration_level;         // Vibration amplitude (g)
    
    // Performance metrics
    double response_time_ms;        // Command to movement time
    double position_accuracy;       // Position tracking accuracy
    double bandwidth_hz;            // Actuator bandwidth
    uint32_t cycle_count;          // Total actuation cycles
    
    // Hydraulic parameters (if applicable)
    double hydraulic_pressure;      // Hydraulic pressure (PSI)
    double hydraulic_temperature;   // Hydraulic fluid temp (°C)
    bool hydraulic_filter_status;   // Filter condition
    
    TimePoint timestamp;
};

/**
 * @brief Actuator fault types
 */
enum class ActuatorFault {
    NONE,
    ELECTRICAL_OVERCURRENT,         // Excessive current draw
    ELECTRICAL_UNDERVOLTAGE,        // Low supply voltage
    ELECTRICAL_OVERVOLTAGE,         // High supply voltage
    MECHANICAL_JAM,                 // Mechanical jamming detected
    MECHANICAL_WEAR,                // Excessive wear detected
    OVERTEMPERATURE,                // Temperature exceeded
    RESPONSE_DEGRADATION,           // Slow response time
    POSITION_SENSOR_FAULT,          // Position feedback error
    FORCE_OVERLOAD,                 // Excessive force detected
    HYDRAULIC_PRESSURE_LOSS,        // Low hydraulic pressure
    HYDRAULIC_LEAK,                 // Hydraulic leak detected
    VIBRATION_EXCESSIVE,            // High vibration levels
    COMMUNICATION_LOSS,             // Lost communication with actuator
    INTERNAL_FAULT                  // Actuator internal error
};

/**
 * @brief Actuator degradation state
 */
enum class ActuatorDegradationLevel {
    NORMAL,         // No degradation
    MINOR,          // Minor performance degradation
    MODERATE,       // Moderate degradation, maintenance needed
    SEVERE,         // Severe degradation, replacement needed
    FAILED          // Actuator failed
};

/**
 * @brief Actuator health status
 */
struct ActuatorHealthStatus {
    ActuatorType type;
    ActuatorFault primary_fault;
    ActuatorDegradationLevel degradation_level;
    double health_score;                // 0.0 (failed) to 1.0 (healthy)
    double remaining_life_hours;        // Estimated remaining life
    uint32_t fault_count;              // Cumulative fault count
    TimePoint last_fault_time;
    TimePoint last_maintenance;
    bool requires_maintenance;
    std::string maintenance_reason;
};

/**
 * @brief Actuator monitoring configuration
 * 
 * DAL: A (catastrophic failure condition)
 */
struct ActuatorMonitorConfig {
    // Electrical limits
    double voltage_nominal = 28.0;          // Nominal voltage (V)
    double voltage_tolerance = 0.1;         // ±10% tolerance
    double current_limit = 20.0;            // Maximum current (A)
    double current_warning = 15.0;          // Warning current (A)
    
    // Temperature limits
    double temperature_warning = 80.0;      // Warning temperature (°C)
    double temperature_limit = 100.0;       // Maximum temperature (°C)
    
    // Mechanical limits
    double force_limit = 1000.0;            // Maximum force (N)
    double vibration_warning = 2.0;         // Warning vibration (g)
    double vibration_limit = 5.0;           // Maximum vibration (g)
    
    // Performance thresholds
    double response_time_nominal_ms = 50.0; // Nominal response time
    double response_time_limit_ms = 200.0;  // Maximum response time
    double position_accuracy_limit = 0.02;  // Position error limit (2%)
    
    // Hydraulic limits
    double hydraulic_pressure_min = 2800.0; // Minimum pressure (PSI)
    double hydraulic_pressure_max = 3200.0; // Maximum pressure (PSI)
    double hydraulic_temp_limit = 120.0;    // Maximum temperature (°C)
    
    // Monitoring parameters
    Hertz monitor_frequency_hz = 100.0;     // Health monitoring rate
    uint32_t trend_window_size = 1000;      // Samples for trend analysis
    double degradation_threshold = 0.8;     // Health score for degradation
};

/**
 * @brief Actuator health monitoring system
 * 
 * Monitors actuator health parameters including electrical, mechanical,
 * and hydraulic systems. Provides predictive maintenance capabilities
 * and fault detection compliant with DO-178C DAL A requirements.
 * 
 * @note Integrates with control surface feedback monitor
 * @note Provides trend analysis for predictive maintenance
 * 
 * DAL: A (catastrophic failure condition)
 */
class ActuatorHealthMonitor {
public:
    /**
     * @brief Constructor
     * @param config Monitor configuration
     */
    explicit ActuatorHealthMonitor(const ActuatorMonitorConfig& config);
    
    /**
     * @brief Destructor
     */
    ~ActuatorHealthMonitor() = default;
    
    /**
     * @brief Update actuator health metrics
     * @param metrics Vector of current actuator metrics
     * @param dt Time since last update
     */
    void update(const std::vector<ActuatorHealthMetrics>& metrics, double dt);
    
    /**
     * @brief Get health status for specific actuator
     * @param type Actuator type
     * @return Health status
     */
    ActuatorHealthStatus getActuatorHealth(ActuatorType type) const;
    
    /**
     * @brief Get all actuator health statuses
     * @return Vector of all actuator health statuses
     */
    std::vector<ActuatorHealthStatus> getAllActuatorHealth() const;
    
    /**
     * @brief Check if any critical fault is active
     * @return true if critical fault detected
     */
    bool hasCriticalFault() const;
    
    /**
     * @brief Get list of actuators requiring maintenance
     * @return Vector of actuators needing maintenance
     */
    std::vector<ActuatorType> getMaintenanceRequired() const;
    
    /**
     * @brief Get remaining life estimate for actuator
     * @param type Actuator type
     * @return Estimated remaining life in hours
     */
    double getRemainingLife(ActuatorType type) const;
    
    /**
     * @brief Reset fault counters for specific actuator
     * @param type Actuator type
     */
    void resetFaults(ActuatorType type);
    
    /**
     * @brief Record maintenance performed
     * @param type Actuator type
     * @param maintenance_type Type of maintenance performed
     */
    void recordMaintenance(ActuatorType type, const std::string& maintenance_type);
    
    /**
     * @brief Set control surface feedback monitor
     * @param surface_monitor Control surface monitor instance
     */
    void setSurfaceMonitor(std::shared_ptr<ControlSurfaceFeedbackMonitor> surface_monitor);
    
    /**
     * @brief Get actuator performance trend
     * @param type Actuator type
     * @return Performance trend data (time, health_score) pairs
     */
    std::vector<std::pair<TimePoint, double>> getPerformanceTrend(ActuatorType type) const;
    
    /**
     * @brief Perform built-in test
     * @return true if BIT passed
     */
    bool performBuiltInTest();
    
    /**
     * @brief Get monitor configuration
     * @return Current configuration
     */
    const ActuatorMonitorConfig& getConfig() const { return config_; }

private:
    /**
     * @brief Actuator monitoring state
     */
    struct ActuatorMonitorState {
        ActuatorHealthMetrics current_metrics;
        ActuatorHealthStatus health_status;
        
        // Trend analysis
        std::deque<ActuatorHealthMetrics> metrics_history;
        std::deque<std::pair<TimePoint, double>> health_trend;
        
        // Degradation tracking
        double degradation_rate = 0.0;      // Health degradation per hour
        TimePoint degradation_start_time;
        
        // Cycle counting
        uint32_t total_cycles = 0;
        double last_position = 0.0;
        bool movement_in_progress = false;
        
        // Filtering
        double filtered_current = 0.0;
        double filtered_temperature = 0.0;
        double filtered_vibration = 0.0;
        
        // Fault detection state
        TimePoint overcurrent_start_time;
        TimePoint overtemp_start_time;
        uint32_t response_degradation_count = 0;
    };
    
    /**
     * @brief Check electrical health
     * @param state Actuator monitor state
     * @param metrics Current metrics
     * @return Detected fault type
     */
    ActuatorFault checkElectricalHealth(ActuatorMonitorState& state,
                                        const ActuatorHealthMetrics& metrics);
    
    /**
     * @brief Check mechanical health
     * @param state Actuator monitor state
     * @param metrics Current metrics
     * @return Detected fault type
     */
    ActuatorFault checkMechanicalHealth(ActuatorMonitorState& state,
                                        const ActuatorHealthMetrics& metrics);
    
    /**
     * @brief Check thermal health
     * @param state Actuator monitor state
     * @param metrics Current metrics
     * @return Detected fault type
     */
    ActuatorFault checkThermalHealth(ActuatorMonitorState& state,
                                     const ActuatorHealthMetrics& metrics);
    
    /**
     * @brief Check hydraulic health
     * @param state Actuator monitor state
     * @param metrics Current metrics
     * @return Detected fault type
     */
    ActuatorFault checkHydraulicHealth(ActuatorMonitorState& state,
                                       const ActuatorHealthMetrics& metrics);
    
    /**
     * @brief Update degradation analysis
     * @param state Actuator monitor state
     * @param dt Time delta
     */
    void updateDegradationAnalysis(ActuatorMonitorState& state, double dt);
    
    /**
     * @brief Update cycle counting
     * @param state Actuator monitor state
     * @param current_position Current position
     */
    void updateCycleCount(ActuatorMonitorState& state, double current_position);
    
    /**
     * @brief Calculate health score
     * @param state Actuator monitor state
     * @return Health score (0.0 to 1.0)
     */
    double calculateHealthScore(const ActuatorMonitorState& state) const;
    
    /**
     * @brief Estimate remaining life
     * @param state Actuator monitor state
     * @return Remaining life in hours
     */
    double estimateRemainingLife(const ActuatorMonitorState& state) const;
    
    /**
     * @brief Apply signal filtering
     * @param current_value Current signal value
     * @param filtered_value Previous filtered value
     * @param alpha Filter coefficient
     * @return Filtered value
     */
    double applyLowPassFilter(double current_value, double filtered_value, double alpha);
    
    /**
     * @brief Log health event
     * @param type Actuator type
     * @param event Event description
     * @param severity Event severity
     */
    void logHealthEvent(ActuatorType type, const std::string& event,
                        const std::string& severity);
    
    /**
     * @brief Check for actuator pairing faults
     * @param primary Primary actuator type
     * @param backup Backup actuator type
     * @return true if pairing fault detected
     */
    bool checkActuatorPairing(ActuatorType primary, ActuatorType backup);

    // Configuration
    ActuatorMonitorConfig config_;
    
    // Monitor states for each actuator
    std::array<ActuatorMonitorState, 12> actuator_states_;
    
    // External monitors
    std::shared_ptr<ControlSurfaceFeedbackMonitor> surface_monitor_;
    
    // Timing
    TimePoint last_update_time_;
    TimePoint system_start_time_;
    
    // Statistics
    uint32_t total_fault_count_ = 0;
    uint32_t maintenance_count_ = 0;
    uint32_t bit_pass_count_ = 0;
    uint32_t bit_fail_count_ = 0;
    
    // Filter coefficients
    static constexpr double CURRENT_FILTER_ALPHA = 0.1;
    static constexpr double TEMP_FILTER_ALPHA = 0.05;
    static constexpr double VIBRATION_FILTER_ALPHA = 0.2;
};

} // namespace ap

#endif // ACTUATOR_HEALTH_MONITOR_H