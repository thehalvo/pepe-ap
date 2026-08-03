#ifndef FEP_PERFORMANCE_METRICS_H
#define FEP_PERFORMANCE_METRICS_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "fep_safety_allocation.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <map>
#include <deque>
#include <functional>

namespace ap {

enum class FEPEngagementType {
    AIRSPEED_PROTECTION,
    AOA_PROTECTION,
    BANK_ANGLE_PROTECTION,
    PITCH_ANGLE_PROTECTION,
    LOAD_FACTOR_PROTECTION,
    OVERSPEED_PREVENTION,
    STALL_PREVENTION
};

enum class EngagementPhase {
    DETECTION,
    WARNING,
    OVERRIDE,
    RECOVERY
};

struct EngagementTimingMetrics {
    std::chrono::steady_clock::time_point detection_time;
    std::chrono::steady_clock::time_point warning_time;
    std::chrono::steady_clock::time_point override_time;
    std::chrono::steady_clock::time_point recovery_time;
    
    uint32_t detection_to_warning_ms;
    uint32_t warning_to_override_ms;
    uint32_t override_to_recovery_ms;
    uint32_t total_engagement_time_ms;
    
    bool meets_200ms_requirement;
    bool meets_timing_specifications;
};

struct EnvelopeLimitViolationMetrics {
    LimitType limit_type;
    double violation_magnitude;
    double violation_percentage;
    std::chrono::duration<double> violation_duration;
    std::chrono::steady_clock::time_point violation_start;
    std::chrono::steady_clock::time_point violation_end;
    
    bool limit_exceeded;
    bool recovery_successful;
    double recovery_time_seconds;
    double max_violation_value;
    double safety_margin_remaining;
};

struct ControlAuthorityOverrideMetrics {
    double original_elevator_command;
    double protected_elevator_command;
    double original_aileron_command;
    double protected_aileron_command;
    double original_rudder_command;
    double protected_rudder_command;
    
    double elevator_override_magnitude;
    double aileron_override_magnitude;
    double rudder_override_magnitude;
    double total_override_authority;
    
    bool override_active;
    std::chrono::duration<double> override_duration;
    double override_effectiveness;
    double control_accuracy_error;
};

struct AccuracyTrackingMetrics {
    double aoa_accuracy_error_degrees;
    double airspeed_accuracy_error_knots;
    double bank_angle_accuracy_error_degrees;
    double pitch_angle_accuracy_error_degrees;
    double load_factor_accuracy_error_g;
    
    double max_aoa_error;
    double max_airspeed_error;
    double max_bank_error;
    double max_pitch_error;
    double max_load_factor_error;
    
    bool meets_accuracy_requirements;
    uint32_t accuracy_violations_count;
};

struct SafetyComplianceMetrics {
    bool dal_a_compliance;
    bool timing_compliance;
    bool functional_compliance;
    bool redundancy_compliance;
    bool test_coverage_compliance;
    
    double false_positive_rate;
    double false_negative_rate;
    uint32_t total_engagements;
    uint32_t false_positives;
    uint32_t false_negatives;
    uint32_t missed_protections;
    
    std::chrono::steady_clock::time_point last_compliance_check;
    ComplianceStatus overall_compliance_status;
};

struct FEPEngagementEvent {
    uint64_t event_id;
    FEPEngagementType engagement_type;
    EngagementPhase phase;
    std::chrono::steady_clock::time_point timestamp;
    
    AircraftState aircraft_state_at_engagement;
    ControlCommands original_commands;
    ControlCommands protected_commands;
    
    EngagementTimingMetrics timing_metrics;
    EnvelopeLimitViolationMetrics violation_metrics;
    ControlAuthorityOverrideMetrics override_metrics;
    AccuracyTrackingMetrics accuracy_metrics;
    
    bool engagement_successful;
    std::string engagement_description;
    StatusCode engagement_result;
};

struct PerformanceStatistics {
    uint32_t total_engagements;
    uint32_t successful_engagements;
    uint32_t failed_engagements;
    
    double average_detection_time_ms;
    double average_override_time_ms;
    double average_recovery_time_ms;
    double max_detection_time_ms;
    double max_override_time_ms;
    double max_recovery_time_ms;
    
    double engagement_success_rate;
    double timing_compliance_rate;
    double accuracy_compliance_rate;
    
    std::map<FEPEngagementType, uint32_t> engagements_by_type;
    std::map<LimitType, uint32_t> violations_by_limit;
};

class FEPPerformanceMetricsCollector {
public:
    FEPPerformanceMetricsCollector();
    ~FEPPerformanceMetricsCollector() = default;
    
    StatusCode initialize();
    
    uint64_t startEngagementTracking(
        FEPEngagementType engagement_type,
        const AircraftState& state,
        const ControlCommands& original_commands
    );
    
    StatusCode updateEngagementPhase(
        uint64_t event_id,
        EngagementPhase phase,
        const AircraftState& current_state
    );
    
    StatusCode recordLimitViolation(
        uint64_t event_id,
        LimitType limit_type,
        double violation_value,
        double limit_value
    );
    
    StatusCode recordControlOverride(
        uint64_t event_id,
        const ControlCommands& protected_commands
    );
    
    StatusCode recordAccuracyMetrics(
        uint64_t event_id,
        const AccuracyTrackingMetrics& accuracy_metrics
    );
    
    StatusCode completeEngagement(
        uint64_t event_id,
        bool successful,
        const std::string& description = ""
    );
    
    StatusCode updateSafetyCompliance(const SafetyComplianceMetrics& compliance_metrics);
    
    FEPEngagementEvent getEngagementEvent(uint64_t event_id) const;
    std::vector<FEPEngagementEvent> getRecentEngagements(uint32_t count = 100) const;
    std::vector<FEPEngagementEvent> getEngagementsByType(FEPEngagementType type) const;
    
    PerformanceStatistics getPerformanceStatistics() const;
    SafetyComplianceMetrics getCurrentSafetyCompliance() const;
    
    bool meetsPerformanceRequirements() const;
    bool meets200msRequirement() const;
    bool meetsAccuracyRequirements() const;
    bool meetsSafetyRequirements() const;
    
    std::string generatePerformanceReport() const;
    std::string generateCertificationReport() const;
    
    void clearMetrics();
    void exportMetricsToCSV(const std::string& filename) const;

private:
    StatusCode updateEngagementPhaseUnlocked(
        uint64_t event_id,
        EngagementPhase phase,
        const AircraftState& current_state
    );
    bool meets200msRequirementUnlocked() const;
    bool meetsAccuracyRequirementsUnlocked() const;
    bool meetsSafetyRequirementsUnlocked() const;
    StatusCode validateEngagementEvent(const FEPEngagementEvent& event) const;
    uint64_t generateEventId();
    void updateStatistics();
    void pruneOldEvents();
    
    std::map<uint64_t, FEPEngagementEvent> engagement_events_;
    std::deque<uint64_t> event_order_;
    SafetyComplianceMetrics current_compliance_;
    PerformanceStatistics current_statistics_;
    
    mutable std::mutex metrics_mutex_;
    uint64_t next_event_id_;
    static constexpr size_t MAX_STORED_EVENTS = 10000;
    static constexpr uint32_t MAX_RESPONSE_TIME_MS = 200;
    static constexpr double MAX_AOA_ACCURACY_ERROR = 0.5;
    static constexpr double MAX_AIRSPEED_ACCURACY_ERROR = 3.0;
    static constexpr double MAX_BANK_ACCURACY_ERROR = 2.0;
    static constexpr double MAX_PITCH_ACCURACY_ERROR = 2.0;
    static constexpr double MAX_LOAD_FACTOR_ACCURACY_ERROR = 0.1;
};

class FEPPerformanceMonitor {
public:
    explicit FEPPerformanceMonitor(std::shared_ptr<FEPPerformanceMetricsCollector> collector);
    ~FEPPerformanceMonitor() = default;
    
    StatusCode initialize();
    
    void beginProtectionMonitoring(
        FEPEngagementType type,
        const AircraftState& state,
        const ControlCommands& commands
    );
    
    void recordLimitApproach(LimitType limit_type, double current_value, double limit_value);
    void recordLimitViolation(LimitType limit_type, double violation_value, double limit_value);
    void recordControlProtection(const ControlCommands& original, const ControlCommands& protected_cmds);
    void recordProtectionRecovery(bool successful);
    
    void endProtectionMonitoring();
    
    bool isMonitoringActive() const;
    uint64_t getCurrentEventId() const;
    
    PerformanceStatistics getLatestStatistics() const;
    bool checkComplianceStatus() const;

private:
    std::shared_ptr<FEPPerformanceMetricsCollector> metrics_collector_;
    uint64_t current_event_id_;
    bool monitoring_active_;
    std::chrono::steady_clock::time_point monitoring_start_time_;
    FEPEngagementType current_engagement_type_;
    AircraftState initial_state_;
    ControlCommands initial_commands_;
    
    mutable std::mutex monitor_mutex_;
};

std::shared_ptr<FEPPerformanceMetricsCollector> createFEPPerformanceCollector();
std::unique_ptr<FEPPerformanceMonitor> createFEPPerformanceMonitor(
    std::shared_ptr<FEPPerformanceMetricsCollector> collector
);

} // namespace ap

#endif // FEP_PERFORMANCE_METRICS_H
