#ifndef SAFETY_MONITOR_COORDINATOR_H
#define SAFETY_MONITOR_COORDINATOR_H

#include "ap_types.h"
#include "control_surface_feedback_monitor.h"
#include "actuator_health_monitor.h"
#include "power_supply_fault_monitor.h"
#include "environmental_conditions_monitor.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"
#include <memory>
#include <vector>
#include <chrono>
#include <functional>
#include <optional>

namespace ap {

/**
 * @brief System-wide safety status
 */
enum class SystemSafetyStatus {
    NORMAL,             // All systems operating normally
    DEGRADED,           // One or more systems degraded
    WARNING,            // Safety margins reduced
    CRITICAL,           // Critical fault(s) active
    EMERGENCY           // Emergency condition
};

/**
 * @brief Safety alert types
 */
enum class SafetyAlertType {
    CONTROL_SURFACE_FAULT,
    ACTUATOR_FAULT,
    POWER_FAULT,
    ENVIRONMENTAL_HAZARD,
    REDUNDANCY_LOSS,
    MAINTENANCE_REQUIRED,
    SYSTEM_DEGRADATION,
    EMERGENCY_CONDITION
};

/**
 * @brief Safety alert priority levels
 */
enum class SafetyAlertPriority {
    INFO,               // Informational only
    CAUTION,            // Caution advisory
    WARNING,            // Warning condition
    CRITICAL,           // Critical alert
    EMERGENCY           // Emergency alert
};

/**
 * @brief Safety alert structure
 */
struct SafetyAlert {
    SafetyAlertType type;
    SafetyAlertPriority priority;
    std::string source;                 // Monitor that generated alert
    std::string description;            // Alert description
    std::string recommended_action;     // Recommended crew action
    TimePoint timestamp;
    bool acknowledged = false;
    uint32_t alert_id;
};

/**
 * @brief Integrated system health report
 */
struct SystemHealthReport {
    SystemSafetyStatus overall_status;
    
    // Individual monitor statuses
    struct {
        bool available;
        uint32_t active_faults;
        double health_score;
    } control_surfaces;
    
    struct {
        bool available;
        uint32_t active_faults;
        double health_score;
    } actuators;
    
    struct {
        bool available;
        uint32_t active_faults;
        double health_score;
    } power_supplies;
    
    struct {
        bool available;
        uint32_t active_conditions;
        double health_score;
    } environmental;
    
    // System metrics
    uint32_t total_active_alerts;
    uint32_t unacknowledged_alerts;
    double system_availability;         // Percentage of systems operational
    double safety_margin;               // Overall safety margin (0-1)
    
    // Maintenance status
    std::vector<std::string> maintenance_items;
    TimePoint next_scheduled_maintenance;
    
    TimePoint report_timestamp;
};

/**
 * @brief Safety monitor coordinator configuration
 * 
 * DAL: A (catastrophic failure condition)
 */
struct SafetyCoordinatorConfig {
    // Alert thresholds
    uint32_t max_active_alerts = 100;           // Maximum alerts to track
    uint32_t alert_history_size = 1000;         // Historical alerts to retain
    
    // Health score weights for overall system health
    double control_surface_weight = 0.3;
    double actuator_weight = 0.3;
    double power_weight = 0.2;
    double environmental_weight = 0.2;
    
    // Safety margin calculation
    double critical_fault_penalty = 0.5;        // Health penalty per critical fault
    double warning_fault_penalty = 0.1;         // Health penalty per warning
    
    // Monitoring rates
    Hertz coordination_frequency_hz = 10.0;     // Coordinator update rate
    Hertz health_report_frequency_hz = 1.0;     // Health report generation
    
    // Integration parameters
    bool enable_fdr_logging = true;             // Log to flight data recorder
    bool enable_maintenance_interface = true;   // Send to maintenance computer
    bool enable_crew_alerting = true;           // Generate crew alerts
};

/**
 * @brief Safety alert callback function type
 */
using SafetyAlertCallback = std::function<void(const SafetyAlert&)>;

/**
 * @brief Integrated safety monitoring coordinator
 * 
 * Coordinates all safety monitors, correlates faults across systems,
 * generates integrated health reports, and manages crew alerting.
 * Provides a single interface for system-wide safety status.
 * 
 * @note Central coordination point for all safety monitors
 * @note Implements alert prioritization and deduplication
 * @note Complies with DO-178C DAL A requirements
 * 
 * DAL: A (catastrophic failure condition)
 */
class SafetyMonitorCoordinator {
public:
    /**
     * @brief Constructor
     * @param config Coordinator configuration
     */
    explicit SafetyMonitorCoordinator(const SafetyCoordinatorConfig& config);
    
    /**
     * @brief Destructor
     */
    ~SafetyMonitorCoordinator() = default;
    
    /**
     * @brief Set control surface feedback monitor
     * @param monitor Control surface monitor instance
     */
    void setControlSurfaceMonitor(
        std::shared_ptr<ControlSurfaceFeedbackMonitor> monitor);
    
    /**
     * @brief Set actuator health monitor
     * @param monitor Actuator monitor instance
     */
    void setActuatorMonitor(
        std::shared_ptr<ActuatorHealthMonitor> monitor);
    
    /**
     * @brief Set power supply fault monitor
     * @param monitor Power monitor instance
     */
    void setPowerMonitor(
        std::shared_ptr<PowerSupplyFaultMonitor> monitor);
    
    /**
     * @brief Set environmental conditions monitor
     * @param monitor Environmental monitor instance
     */
    void setEnvironmentalMonitor(
        std::shared_ptr<EnvironmentalConditionsMonitor> monitor);
    
    /**
     * @brief Set flight data recorder interface
     * @param fdr Flight data recorder instance
     */
    void setFlightDataRecorder(
        std::shared_ptr<FlightDataRecorderInterface> fdr);
    
    /**
     * @brief Set maintenance computer interface
     * @param maint Maintenance computer instance
     */
    void setMaintenanceComputer(
        std::shared_ptr<MaintenanceComputerInterface> maint);
    
    /**
     * @brief Update coordinator and check all monitors
     * @param dt Time since last update
     */
    void update(double dt);
    
    /**
     * @brief Get current system safety status
     * @return Overall safety status
     */
    SystemSafetyStatus getSystemStatus() const;
    
    /**
     * @brief Get comprehensive health report
     * @return System health report
     */
    SystemHealthReport getHealthReport() const;
    
    /**
     * @brief Get active safety alerts
     * @return Vector of active alerts
     */
    std::vector<SafetyAlert> getActiveAlerts() const;
    
    /**
     * @brief Get alert history
     * @param duration Time duration to retrieve
     * @return Vector of historical alerts
     */
    std::vector<SafetyAlert> getAlertHistory(Duration duration) const;
    
    /**
     * @brief Acknowledge safety alert
     * @param alert_id Alert identifier
     * @return true if alert acknowledged
     */
    bool acknowledgeAlert(uint32_t alert_id);
    
    /**
     * @brief Register alert callback
     * @param callback Function to call on new alerts
     */
    void registerAlertCallback(SafetyAlertCallback callback);
    
    /**
     * @brief Force system-wide safety check
     * @return true if all systems pass safety check
     */
    bool performSafetyCheck();
    
    /**
     * @brief Get safety margin
     * @return Current safety margin (0-1)
     */
    double getSafetyMargin() const;
    
    /**
     * @brief Check if maintenance is required
     * @return true if any system requires maintenance
     */
    bool isMaintenanceRequired() const;
    
    /**
     * @brief Get maintenance requirements
     * @return List of maintenance items
     */
    std::vector<std::string> getMaintenanceRequirements() const;
    
    /**
     * @brief Reset all monitor faults
     * @note Requires appropriate authorization
     */
    void resetAllFaults();
    
    /**
     * @brief Get coordinator configuration
     * @return Current configuration
     */
    const SafetyCoordinatorConfig& getConfig() const { return config_; }

private:
    /**
     * @brief Internal alert structure with metadata
     */
    struct AlertData {
        SafetyAlert alert;
        bool active = true;
        TimePoint last_updated;
        uint32_t occurrence_count = 1;
    };
    
    /**
     * @brief Check control surface monitor
     */
    void checkControlSurfaceMonitor();
    
    /**
     * @brief Check actuator monitor
     */
    void checkActuatorMonitor();
    
    /**
     * @brief Check power monitor
     */
    void checkPowerMonitor();
    
    /**
     * @brief Check environmental monitor
     */
    void checkEnvironmentalMonitor();
    
    /**
     * @brief Correlate faults across monitors
     */
    void correlateFaults();
    
    /**
     * @brief Generate safety alert
     * @param type Alert type
     * @param priority Alert priority
     * @param source Source monitor
     * @param description Alert description
     * @param action Recommended action
     */
    void generateAlert(SafetyAlertType type, SafetyAlertPriority priority,
                      const std::string& source, const std::string& description,
                      const std::string& action);
    
    /**
     * @brief Update system safety status
     */
    void updateSystemStatus();
    
    /**
     * @brief Calculate overall health score
     * @return System health score (0-1)
     */
    double calculateSystemHealth() const;
    
    /**
     * @brief Calculate safety margin
     * @return Safety margin (0-1)
     */
    double calculateSafetyMargin() const;
    
    /**
     * @brief Deduplicate similar alerts
     */
    void deduplicateAlerts();
    
    /**
     * @brief Log safety event
     * @param event Event description
     * @param severity Event severity
     */
    void logSafetyEvent(const std::string& event, const std::string& severity);
    
    /**
     * @brief Send alert to crew alerting system
     * @param alert Safety alert
     */
    void sendCrewAlert(const SafetyAlert& alert);
    
    /**
     * @brief Record alert in flight data recorder
     * @param alert Safety alert
     */
    void recordAlert(const SafetyAlert& alert);

    // Configuration
    SafetyCoordinatorConfig config_;
    
    // Monitor instances
    std::shared_ptr<ControlSurfaceFeedbackMonitor> control_surface_monitor_;
    std::shared_ptr<ActuatorHealthMonitor> actuator_monitor_;
    std::shared_ptr<PowerSupplyFaultMonitor> power_monitor_;
    std::shared_ptr<EnvironmentalConditionsMonitor> environmental_monitor_;
    
    // External interfaces
    std::shared_ptr<FlightDataRecorderInterface> fdr_;
    std::shared_ptr<MaintenanceComputerInterface> maintenance_computer_;
    
    // Alert management
    std::vector<AlertData> active_alerts_;
    std::deque<SafetyAlert> alert_history_;
    uint32_t next_alert_id_ = 1;
    
    // Alert callbacks
    std::vector<SafetyAlertCallback> alert_callbacks_;
    
    // System status
    SystemSafetyStatus current_status_ = SystemSafetyStatus::NORMAL;
    SystemHealthReport latest_health_report_;
    
    // Timing
    TimePoint last_update_time_;
    TimePoint last_health_report_time_;
    TimePoint system_start_time_;
    
    // Statistics
    uint32_t total_alerts_generated_ = 0;
    uint32_t critical_alerts_count_ = 0;
    uint32_t safety_checks_performed_ = 0;
    
    // Correlation state
    struct CorrelationState {
        bool power_affecting_actuators = false;
        bool environmental_affecting_systems = false;
        bool cascading_failures = false;
        TimePoint correlation_start;
    } correlation_state_;
};

} // namespace ap

#endif // SAFETY_MONITOR_COORDINATOR_H