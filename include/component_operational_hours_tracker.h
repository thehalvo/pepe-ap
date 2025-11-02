#ifndef COMPONENT_OPERATIONAL_HOURS_TRACKER_H
#define COMPONENT_OPERATIONAL_HOURS_TRACKER_H

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include <optional>
#include <functional>
#include "ap_types.h"

// Component Operational Hours Tracker
// DO-178C Level: DAL A (Critical for long-term reliability and certification)
// Requirements Traceability: General Acceptance & Certification - Long-term reliability data
// Purpose: Track accumulated operational hours and failure rates for individual autopilot components
// Standards: DO-178C (DAL A), ARP4754A, DO-160G

namespace ap {

// Component categories for tracking
enum class ComponentCategory {
    FLIGHT_CONTROL_COMPUTER,
    SENSOR,
    ACTUATOR,
    POWER_SUPPLY,
    DATA_BUS,
    SERVO,
    INTERFACE_MODULE,
    PROCESSOR,
    MEMORY,
    THERMAL_MANAGEMENT,
    ENVELOPE_PROTECTION,
    MODE_MANAGER,
    UNKNOWN
};

// Component operational status
enum class ComponentStatus {
    OPERATIONAL,       // Normal operation
    DEGRADED,          // Operating with reduced capability
    FAILED,            // Complete failure
    MAINTENANCE,       // Under maintenance
    DEACTIVATED,       // Intentionally deactivated
    STANDBY            // Redundant standby mode
};

// Failure severity classification per ARP4754A
enum class FailureSeverity {
    NO_SAFETY_EFFECT,     // No impact on safety
    MINOR,                 // Slight reduction in safety margins
    MAJOR,                 // Significant reduction in safety margins
    HAZARDOUS,             // Large reduction in safety margins or crew workload
    CATASTROPHIC           // Multiple fatalities or hull loss
};

// Component operational hours record
struct ComponentHoursRecord {
    std::string component_id;              // Unique identifier (e.g., "FCC_PRIMARY", "PITOT_STATIC_1")
    std::string serial_number;             // Component serial number for individual tracking
    ComponentCategory category;

    // Time tracking
    uint64_t total_operational_hours_ms;   // Total milliseconds of operation
    uint64_t flight_hours_ms;              // Flight hours (wheels-up to wheels-down)
    uint64_t ground_hours_ms;              // Ground operation hours (power-on, not flying)
    uint64_t power_cycles;                 // Number of power-on cycles

    // Installation tracking
    std::chrono::system_clock::time_point installation_date;
    std::chrono::system_clock::time_point last_maintenance_date;
    uint64_t hours_since_last_maintenance_ms;

    // Status
    ComponentStatus current_status;
    double health_score;                   // 0.0 to 1.0 (integrates with sensor health system)

    // Scheduled maintenance
    uint64_t next_maintenance_hours_ms;    // Hours until next scheduled maintenance
    std::vector<std::string> maintenance_actions_required;

    // Regulatory compliance
    bool within_service_limits;            // True if within manufacturer/regulatory limits
    std::optional<uint64_t> regulatory_limit_hours_ms;  // Maximum allowed hours before mandatory action

    // Constructor
    ComponentHoursRecord()
        : category(ComponentCategory::UNKNOWN),
          total_operational_hours_ms(0),
          flight_hours_ms(0),
          ground_hours_ms(0),
          power_cycles(0),
          hours_since_last_maintenance_ms(0),
          current_status(ComponentStatus::OPERATIONAL),
          health_score(1.0),
          next_maintenance_hours_ms(0),
          within_service_limits(true) {}
};

// Failure event record for rate validation
struct FailureEvent {
    std::string component_id;
    std::string serial_number;
    std::chrono::system_clock::time_point failure_time;
    uint64_t operational_hours_at_failure_ms;  // Component hours when failure occurred
    FailureSeverity severity;
    std::string failure_mode;                   // Description of failure mode
    std::string root_cause;                     // Root cause analysis result
    bool design_related;                        // True if design issue vs. wear-out
    bool corrective_action_implemented;         // True if fix applied to fleet
    std::string corrective_action_description;
};

// Reliability statistics for a component type
struct ReliabilityStatistics {
    std::string component_type;                 // E.g., "FCC", "Pitot Probe"

    // Fleet-wide statistics
    uint64_t total_fleet_hours_ms;              // Sum of all component hours of this type
    uint32_t total_components_tracked;          // Number of components tracked
    uint32_t total_failures;                    // Total failure count

    // Failure rates
    double observed_failure_rate;               // Failures per million hours (actual data)
    double predicted_failure_rate;              // Design prediction (from FMEA/MTBF analysis)
    double failure_rate_confidence_interval;    // Statistical confidence (e.g., 95% CI)

    // MTBF metrics
    double mean_time_between_failures_hours;    // MTBF in hours
    double mtbf_lower_bound;                    // Lower confidence bound
    double mtbf_upper_bound;                    // Upper confidence bound

    // Weibull reliability model parameters (if applicable)
    std::optional<double> weibull_shape;        // Beta parameter (failure rate trend)
    std::optional<double> weibull_scale;        // Eta parameter (characteristic life)

    // Compliance validation
    bool meets_certification_requirements;      // True if observed <= predicted
    double reliability_margin;                  // Ratio of predicted to observed (>1.0 is good)

    // Trend analysis
    std::vector<double> failure_rate_history;   // Historical failure rates (monthly/quarterly)
    bool failure_rate_increasing;               // True if trend shows degradation

    // Constructor
    ReliabilityStatistics()
        : total_fleet_hours_ms(0),
          total_components_tracked(0),
          total_failures(0),
          observed_failure_rate(0.0),
          predicted_failure_rate(0.0),
          failure_rate_confidence_interval(0.0),
          mean_time_between_failures_hours(0.0),
          mtbf_lower_bound(0.0),
          mtbf_upper_bound(0.0),
          meets_certification_requirements(true),
          reliability_margin(1.0),
          failure_rate_increasing(false) {}
};

// Certification compliance report
struct CertificationComplianceReport {
    std::chrono::system_clock::time_point report_date;

    // Operational hours summary
    uint64_t total_autopilot_system_hours_ms;
    uint64_t total_flight_hours_ms;
    std::map<ComponentCategory, uint64_t> hours_by_category_ms;

    // Reliability validation results
    std::vector<ReliabilityStatistics> component_reliability_stats;

    // Compliance status
    bool all_components_within_limits;
    std::vector<std::string> components_requiring_action;
    std::vector<std::string> components_approaching_limits;  // Within 10% of limit

    // Certification evidence
    bool sufficient_operational_hours;          // True if enough hours for certification confidence
    uint64_t minimum_required_hours_ms;         // Regulatory minimum hours requirement
    double system_reliability;                  // Overall system reliability (0.0 to 1.0)
    double system_availability;                 // Availability metric

    // ARP4754A safety assessment
    std::map<FailureSeverity, uint32_t> failures_by_severity;
    bool catastrophic_failure_rate_acceptable;  // Must be <1e-9 per flight hour
    bool hazardous_failure_rate_acceptable;     // Must be <1e-7 per flight hour

    // DO-178C traceability
    std::vector<std::string> requirements_validated;
    std::vector<std::string> requirements_pending_data;

    // Recommendations
    std::vector<std::string> maintenance_recommendations;
    std::vector<std::string> design_improvements_recommended;
};

// Main Component Operational Hours Tracker class
class ComponentOperationalHoursTracker {
public:
    // Constructor
    ComponentOperationalHoursTracker();

    // Component registration and management
    StatusCode registerComponent(
        const std::string& component_id,
        const std::string& serial_number,
        ComponentCategory category,
        uint64_t regulatory_limit_hours_ms = 0
    );

    StatusCode unregisterComponent(const std::string& component_id);

    StatusCode updateComponentSerialNumber(
        const std::string& component_id,
        const std::string& new_serial_number
    );

    // Operational hours tracking
    StatusCode recordOperationalTime(
        const std::string& component_id,
        uint64_t elapsed_time_ms,
        bool is_flight_time
    );

    StatusCode recordPowerCycle(const std::string& component_id);

    StatusCode setComponentStatus(
        const std::string& component_id,
        ComponentStatus status
    );

    // Maintenance tracking
    StatusCode recordMaintenancePerformed(
        const std::string& component_id,
        const std::vector<std::string>& actions_performed
    );

    StatusCode scheduleNextMaintenance(
        const std::string& component_id,
        uint64_t hours_until_maintenance_ms
    );

    StatusCode recordComponentReplacement(
        const std::string& component_id,
        const std::string& new_serial_number,
        const std::string& removal_reason
    );

    // Failure tracking and validation
    StatusCode recordFailureEvent(const FailureEvent& failure);

    StatusCode updateFailureRootCause(
        const std::string& component_id,
        std::chrono::system_clock::time_point failure_time,
        const std::string& root_cause,
        const std::string& corrective_action
    );

    // Reliability calculations
    ReliabilityStatistics calculateReliabilityStatistics(
        const std::string& component_type
    ) const;

    double calculateObservedFailureRate(
        const std::string& component_type
    ) const;  // Returns failures per million hours

    double calculateMTBF(
        const std::string& component_type
    ) const;  // Returns mean time between failures in hours

    bool validateFailureRateCompliance(
        const std::string& component_type,
        double predicted_failure_rate_per_million_hours
    ) const;

    // Weibull analysis for reliability prediction
    std::pair<double, double> fitWeibullModel(
        const std::string& component_type
    ) const;  // Returns (shape, scale)

    double predictReliability(
        const std::string& component_type,
        uint64_t future_hours_ms
    ) const;  // Returns probability of survival

    // Query and reporting
    std::optional<ComponentHoursRecord> getComponentRecord(
        const std::string& component_id
    ) const;

    std::vector<ComponentHoursRecord> getAllComponentRecords() const;

    std::vector<ComponentHoursRecord> getComponentsByCategory(
        ComponentCategory category
    ) const;

    std::vector<ComponentHoursRecord> getComponentsRequiringMaintenance() const;

    std::vector<ComponentHoursRecord> getComponentsApproachingLimits(
        double threshold_percentage = 0.9  // Default: 90% of limit
    ) const;

    std::vector<FailureEvent> getFailureHistory(
        const std::string& component_type = ""
    ) const;

    std::vector<FailureEvent> getFailuresByseverity(
        FailureSeverity severity
    ) const;

    // Certification and compliance
    CertificationComplianceReport generateComplianceReport() const;

    bool verifyMinimumOperationalHours(
        uint64_t minimum_required_hours_ms
    ) const;

    double calculateSystemReliability() const;

    double calculateSystemAvailability() const;

    StatusCode exportReliabilityData(
        const std::string& output_file_path
    ) const;

    StatusCode importReliabilityData(
        const std::string& input_file_path
    );

    // Integration with existing maintenance systems
    StatusCode syncWithMaintenanceComputer();

    StatusCode exportToFlightDataRecorder() const;

    // Health score integration
    StatusCode updateComponentHealthScore(
        const std::string& component_id,
        double health_score  // 0.0 to 1.0
    );

    // Callbacks for alerts
    using MaintenanceAlertCallback = std::function<void(const ComponentHoursRecord&)>;
    using FailureRateAlertCallback = std::function<void(const std::string&, const ReliabilityStatistics&)>;

    void setMaintenanceAlertCallback(MaintenanceAlertCallback callback);
    void setFailureRateAlertCallback(FailureRateAlertCallback callback);

    // Periodic update (call at regular intervals, e.g., 1 Hz)
    StatusCode update();

    // Reset and initialization
    StatusCode reset();
    StatusCode initialize();

private:
    // Component tracking
    std::map<std::string, ComponentHoursRecord> component_records_;
    std::map<std::string, std::vector<FailureEvent>> failure_history_;

    // Tracking state
    std::chrono::system_clock::time_point last_update_time_;
    bool initialized_;

    // Callbacks
    std::optional<MaintenanceAlertCallback> maintenance_alert_callback_;
    std::optional<FailureRateAlertCallback> failure_rate_alert_callback_;

    // Predicted failure rates from design (loaded from configuration)
    std::map<std::string, double> predicted_failure_rates_;

    // Helper methods
    std::string getComponentType(const std::string& component_id) const;

    double calculateConfidenceInterval(
        uint32_t failures,
        uint64_t total_hours_ms,
        double confidence_level = 0.95
    ) const;

    std::vector<double> getFailureTimesForType(
        const std::string& component_type
    ) const;

    void checkMaintenanceRequirements(const std::string& component_id);
    void checkFailureRateTrends(const std::string& component_type);

    StatusCode persistToStorage() const;
    StatusCode loadFromStorage();
};

// Utility functions
std::string componentCategoryToString(ComponentCategory category);
ComponentCategory stringToComponentCategory(const std::string& category_str);

std::string componentStatusToString(ComponentStatus status);
ComponentStatus stringToComponentStatus(const std::string& status_str);

std::string failureSeverityToString(FailureSeverity severity);
FailureSeverity stringToFailureSeverity(const std::string& severity_str);

// Convert milliseconds to hours for human-readable output
double millisecondsToHours(uint64_t milliseconds);
uint64_t hoursToMilliseconds(double hours);

}  // namespace ap

#endif  // COMPONENT_OPERATIONAL_HOURS_TRACKER_H
