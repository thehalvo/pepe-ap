#ifndef FLEET_RELIABILITY_DATABASE_H
#define FLEET_RELIABILITY_DATABASE_H

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include <optional>
#include <mutex>
#include "ap_types.h"
#include "component_operational_hours_tracker.h"

// Fleet Reliability Database
// DO-178C Level: DAL A (Critical for certification evidence)
// Requirements Traceability: General Acceptance & Certification - Long-term reliability data
// Purpose: Maintain fleet-wide operational hours and failure rate data for certification compliance
// Standards: DO-178C (DAL A), ARP4754A, DO-160G

namespace ap {

// Fleet-wide component instance record
struct FleetComponentInstance {
    std::string aircraft_registration;      // Aircraft tail number (e.g., "N12345")
    std::string component_id;                // Component identifier
    std::string serial_number;               // Unique serial number
    ComponentCategory category;

    // Installation and removal tracking
    std::chrono::system_clock::time_point installation_date;
    std::optional<std::chrono::system_clock::time_point> removal_date;
    std::string removal_reason;              // "SCHEDULED", "FAILURE", "UPGRADE", etc.

    // Accumulated hours at removal
    uint64_t total_hours_at_removal_ms;
    uint64_t flight_hours_at_removal_ms;
    uint64_t power_cycles_at_removal;

    // Failure information (if applicable)
    bool failed;
    std::optional<FailureEvent> failure_details;

    // Constructor
    FleetComponentInstance()
        : category(ComponentCategory::UNKNOWN),
          total_hours_at_removal_ms(0),
          flight_hours_at_removal_ms(0),
          power_cycles_at_removal(0),
          failed(false) {}
};

// Fleet-wide reliability trend data
struct FleetReliabilityTrend {
    std::string component_type;
    std::chrono::system_clock::time_point data_period_start;
    std::chrono::system_clock::time_point data_period_end;

    // Aggregated statistics for this period
    uint64_t total_fleet_hours_ms;
    uint32_t active_components;
    uint32_t failures_in_period;
    double failure_rate_per_million_hours;
    double mtbf_hours;

    // Trend indicators
    bool failure_rate_increasing;            // Compared to previous period
    double failure_rate_change_percent;      // Percentage change
    std::string trend_assessment;            // "IMPROVING", "STABLE", "DEGRADING"

    // Constructor
    FleetReliabilityTrend()
        : total_fleet_hours_ms(0),
          active_components(0),
          failures_in_period(0),
          failure_rate_per_million_hours(0.0),
          mtbf_hours(0.0),
          failure_rate_increasing(false),
          failure_rate_change_percent(0.0),
          trend_assessment("STABLE") {}
};

// Fleet-wide maintenance statistics
struct FleetMaintenanceStatistics {
    std::string component_type;

    // Maintenance event counts
    uint32_t total_scheduled_maintenance_events;
    uint32_t total_unscheduled_maintenance_events;
    uint32_t total_replacements;

    // Average intervals
    double average_time_between_maintenance_hours;
    double average_time_to_failure_hours;       // For failed components only
    double average_component_lifetime_hours;     // All removals

    // Cost indicators (if available)
    std::optional<double> total_maintenance_cost;
    std::optional<double> average_maintenance_cost_per_hour;

    // Constructor
    FleetMaintenanceStatistics()
        : total_scheduled_maintenance_events(0),
          total_unscheduled_maintenance_events(0),
          total_replacements(0),
          average_time_between_maintenance_hours(0.0),
          average_time_to_failure_hours(0.0),
          average_component_lifetime_hours(0.0) {}
};

// Fleet-wide reliability certification status
struct FleetCertificationStatus {
    std::chrono::system_clock::time_point assessment_date;

    // Overall fleet hours
    uint64_t total_fleet_flight_hours_ms;
    uint32_t total_aircraft_in_fleet;

    // Compliance status by component type
    std::map<std::string, bool> component_type_compliance;

    // Failure rate compliance
    std::map<std::string, double> observed_vs_predicted_ratio;  // Should be ≤ 1.0

    // ARP4754A severity-based compliance
    bool catastrophic_rate_compliant;       // <1e-9 per flight hour
    bool hazardous_rate_compliant;          // <1e-7 per flight hour
    bool major_rate_compliant;              // <1e-5 per flight hour

    // Certification readiness
    bool sufficient_operational_data;        // Enough hours for statistical confidence
    bool all_types_within_predicted_rates;
    bool ready_for_certification_submission;

    // Issues requiring attention
    std::vector<std::string> components_exceeding_rates;
    std::vector<std::string> components_insufficient_data;

    // Constructor
    FleetCertificationStatus()
        : total_fleet_flight_hours_ms(0),
          total_aircraft_in_fleet(0),
          catastrophic_rate_compliant(true),
          hazardous_rate_compliant(true),
          major_rate_compliant(true),
          sufficient_operational_data(false),
          all_types_within_predicted_rates(true),
          ready_for_certification_submission(false) {}
};

// Fleet reliability database query filters
struct FleetQueryFilter {
    std::optional<std::string> aircraft_registration;
    std::optional<std::string> component_type;
    std::optional<ComponentCategory> category;
    std::optional<std::chrono::system_clock::time_point> date_from;
    std::optional<std::chrono::system_clock::time_point> date_to;
    std::optional<bool> failures_only;

    FleetQueryFilter() : failures_only(false) {}
};

// Main Fleet Reliability Database class
class FleetReliabilityDatabase {
public:
    // Constructor
    FleetReliabilityDatabase();
    ~FleetReliabilityDatabase();

    // Initialization
    StatusCode initialize(const std::string& database_path = "");
    StatusCode shutdown();

    // Component instance management
    StatusCode addComponentInstance(const FleetComponentInstance& instance);

    StatusCode updateComponentRemoval(
        const std::string& aircraft_registration,
        const std::string& component_id,
        const std::string& serial_number,
        std::chrono::system_clock::time_point removal_date,
        uint64_t total_hours_ms,
        uint64_t flight_hours_ms,
        uint64_t power_cycles,
        const std::string& removal_reason
    );

    StatusCode recordFleetFailure(
        const std::string& aircraft_registration,
        const FailureEvent& failure
    );

    // Query operations
    std::vector<FleetComponentInstance> queryInstances(
        const FleetQueryFilter& filter
    ) const;

    std::vector<FleetComponentInstance> getActiveComponents(
        const std::string& aircraft_registration = ""
    ) const;

    std::vector<FleetComponentInstance> getRemovedComponents(
        const std::string& component_type = ""
    ) const;

    std::vector<FailureEvent> getAllFleetFailures(
        const std::string& component_type = ""
    ) const;

    // Fleet-wide statistics calculation
    ReliabilityStatistics calculateFleetReliabilityStatistics(
        const std::string& component_type
    ) const;

    FleetMaintenanceStatistics calculateFleetMaintenanceStatistics(
        const std::string& component_type
    ) const;

    FleetCertificationStatus assessFleetCertificationStatus(
        const std::map<std::string, double>& predicted_failure_rates
    ) const;

    // Trend analysis
    std::vector<FleetReliabilityTrend> calculateReliabilityTrends(
        const std::string& component_type,
        uint32_t periods = 12,  // Default: 12 monthly periods
        uint64_t period_duration_ms = 30ULL * 24 * 60 * 60 * 1000  // Default: 30 days
    ) const;

    bool detectDegradingTrend(
        const std::string& component_type,
        uint32_t periods_to_analyze = 6
    ) const;

    // Fleet-wide reliability predictions
    double predictFleetMTBF(
        const std::string& component_type
    ) const;

    double predictFleetFailureRate(
        const std::string& component_type
    ) const;  // Returns failures per million hours

    std::pair<double, double> calculateFailureRateConfidenceBounds(
        const std::string& component_type,
        double confidence_level = 0.95
    ) const;  // Returns (lower, upper)

    // Weibull fleet analysis
    std::pair<double, double> fitFleetWeibullModel(
        const std::string& component_type
    ) const;  // Returns (shape, scale)

    // Compliance validation
    bool validateFleetCompliance(
        const std::string& component_type,
        double predicted_failure_rate_per_million_hours
    ) const;

    std::map<std::string, bool> validateAllComponentTypes(
        const std::map<std::string, double>& predicted_failure_rates
    ) const;

    // Reporting and export
    StatusCode exportFleetReport(
        const std::string& output_file_path,
        const std::map<std::string, double>& predicted_failure_rates
    ) const;

    StatusCode exportTrendAnalysis(
        const std::string& output_file_path,
        const std::string& component_type
    ) const;

    StatusCode generateCertificationPackage(
        const std::string& output_directory,
        const std::map<std::string, double>& predicted_failure_rates
    ) const;

    // Data import/export for fleet sharing
    StatusCode exportFleetData(
        const std::string& output_file_path
    ) const;

    StatusCode importFleetData(
        const std::string& input_file_path
    );

    StatusCode mergeFleetData(
        const FleetReliabilityDatabase& other_fleet_db
    );

    // Aircraft management
    StatusCode registerAircraft(
        const std::string& aircraft_registration,
        const std::string& aircraft_type
    );

    StatusCode unregisterAircraft(
        const std::string& aircraft_registration
    );

    std::vector<std::string> getRegisteredAircraft() const;

    uint32_t getFleetSize() const;

    // Database maintenance
    StatusCode optimizeDatabase();
    StatusCode backupDatabase(const std::string& backup_path);
    StatusCode restoreDatabase(const std::string& backup_path);

    // Synchronization with individual aircraft
    StatusCode syncFromComponentTracker(
        const std::string& aircraft_registration,
        const ComponentOperationalHoursTracker& tracker
    );

    StatusCode pushUpdatesToAircraft(
        const std::string& aircraft_registration,
        ComponentOperationalHoursTracker& tracker
    ) const;

    // Statistics summary
    struct FleetSummary {
        uint32_t total_aircraft;
        uint32_t total_active_components;
        uint32_t total_retired_components;
        uint32_t total_failures;
        uint64_t total_fleet_hours_ms;
        uint64_t total_flight_hours_ms;
        std::map<ComponentCategory, uint32_t> components_by_category;
        std::map<std::string, uint32_t> failures_by_type;
    };

    FleetSummary getFleetSummary() const;

    // Thread safety
    void lock();
    void unlock();

private:
    // Database storage
    std::vector<FleetComponentInstance> component_instances_;
    std::map<std::string, std::string> aircraft_registry_;  // registration -> aircraft type

    // Indices for fast lookup
    std::map<std::string, std::vector<size_t>> aircraft_index_;      // aircraft -> instance indices
    std::map<std::string, std::vector<size_t>> component_type_index_; // type -> instance indices
    std::map<std::string, std::vector<size_t>> serial_number_index_;  // serial -> instance indices

    // Database configuration
    std::string database_path_;
    bool initialized_;

    // Thread safety
    mutable std::mutex db_mutex_;

    // Helper methods
    std::string extractComponentType(const std::string& component_id) const;

    void rebuildIndices();

    std::vector<double> getFailureTimesForFleetType(
        const std::string& component_type
    ) const;

    double calculateFleetHoursForType(
        const std::string& component_type
    ) const;

    uint32_t countFailuresForType(
        const std::string& component_type
    ) const;

    std::vector<FleetComponentInstance> filterInstances(
        const FleetQueryFilter& filter
    ) const;

    // Persistence
    StatusCode saveToFile() const;
    StatusCode loadFromFile();

    // Statistics helpers
    double calculatePercentileLifetime(
        const std::string& component_type,
        double percentile
    ) const;

    std::vector<uint64_t> getComponentLifetimes(
        const std::string& component_type
    ) const;
};

}  // namespace ap

#endif  // FLEET_RELIABILITY_DATABASE_H
