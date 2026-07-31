#ifndef HAZARD_ANALYSIS_MAPPER_H
#define HAZARD_ANALYSIS_MAPPER_H

#include <map>
#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <functional>
#include <thread>
#include <mutex>
#include <atomic>
#include "system_safety_assessment.h"
#include "issue_anomaly_tracker.h"
#include "certification_integration.h"
#include "fault_tree_analysis_generator.h"

namespace autopilot {
namespace safety {

class HazardDefectMapping {
public:
    std::string hazard_id;
    std::string defect_id;
    std::string mapping_rationale;
    std::string mitigation_strategy;
    std::chrono::system_clock::time_point created_at;
    std::chrono::system_clock::time_point updated_at;
    bool is_active;
    
    HazardDefectMapping(const std::string& hid, const std::string& did, 
                       const std::string& rationale, const std::string& strategy)
        : hazard_id(hid), defect_id(did), 
          mapping_rationale(rationale), mitigation_strategy(strategy),
          created_at(std::chrono::system_clock::now()),
          updated_at(std::chrono::system_clock::now()),
          is_active(true) {}
};

class HazardTrackingStatus {
public:
    enum TrackingState {
        UNTRACKED,
        TRACKED,
        MITIGATED,
        VERIFIED,
        CLOSED
    };
    
    std::string hazard_id;
    TrackingState state;
    std::vector<std::string> associated_defect_ids;
    std::vector<std::string> mitigation_requirement_ids;
    double coverage_percentage;
    std::chrono::system_clock::time_point last_reviewed;
    
    HazardTrackingStatus()
        : hazard_id(""), state(UNTRACKED), coverage_percentage(0.0),
          last_reviewed(std::chrono::system_clock::now()) {}

    HazardTrackingStatus(const std::string& id)
        : hazard_id(id), state(UNTRACKED), coverage_percentage(0.0),
          last_reviewed(std::chrono::system_clock::now()) {}
};

class HazardAnalysisMapper {
public:
    HazardAnalysisMapper(std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa,
                        std::shared_ptr<ap::certification::IssueAnomalyTracker> tracker,
                        std::shared_ptr<ap::certification::CertificationIntegration> cert_integration);
    
    bool mapHazardToDefect(const std::string& hazard_id, 
                          const std::string& defect_id,
                          const std::string& rationale,
                          const std::string& mitigation_strategy);
    
    bool mapHazardToRequirement(const std::string& hazard_id,
                               const std::string& requirement_id,
                               const std::string& coverage_rationale);
    
    std::vector<std::string> getDefectsForHazard(const std::string& hazard_id) const;
    
    std::vector<std::string> getHazardsForDefect(const std::string& defect_id) const;
    
    HazardTrackingStatus getHazardTrackingStatus(const std::string& hazard_id) const;
    
    std::vector<HazardTrackingStatus> getUnmitigatedHazards() const;
    
    std::vector<HazardTrackingStatus> getCatastrophicHazards() const;
    
    std::vector<HazardTrackingStatus> getHazardousLevelHazards() const;
    
    bool performAutomatedGapAnalysis();
    
    struct GapAnalysisResult {
        std::vector<std::string> unmapped_hazards;
        std::vector<std::string> hazards_without_requirements;
        std::vector<std::string> hazards_without_defect_tracking;
        std::vector<std::string> incomplete_mitigation_chains;
        double overall_coverage_percentage;
        std::chrono::system_clock::time_point analysis_timestamp;
    };
    
    GapAnalysisResult getLastGapAnalysis() const { return last_gap_analysis_; }
    
    bool generateHazardMappingReport(const std::string& output_path) const;
    
    bool generateCatastrophicHazardReport(const std::string& output_path) const;
    
    void setAutoMappingCallback(std::function<void(const std::string&, const std::string&)> callback);
    
    bool enableAutomaticHazardDetection(bool enable);
    
    bool syncWithSSA();
    
    bool syncWithDefectTracker();
    
    struct ValidationResult {
        bool is_valid;
        std::vector<std::string> errors;
        std::vector<std::string> warnings;
    };
    
    ValidationResult validateMappingCompleteness() const;
    
    ValidationResult validateCriticalHazardCoverage() const;
    
    bool updateHazardMitigation(const std::string& hazard_id, 
                               const std::string& mitigation_update);
    
    std::map<std::string, double> calculateHazardRiskScores() const;
    
    bool prioritizeDefectsByHazardSeverity();

private:
    std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa_;
    std::shared_ptr<ap::certification::IssueAnomalyTracker> defect_tracker_;
    std::shared_ptr<ap::certification::CertificationIntegration> cert_integration_;
    
    std::map<std::string, std::vector<HazardDefectMapping>> hazard_to_defects_;
    std::map<std::string, std::vector<std::string>> defect_to_hazards_;
    std::map<std::string, std::vector<std::string>> hazard_to_requirements_;
    std::map<std::string, HazardTrackingStatus> hazard_tracking_;
    
    GapAnalysisResult last_gap_analysis_;
    std::function<void(const std::string&, const std::string&)> auto_mapping_callback_;
    bool automatic_detection_enabled_;
    
    void initializeHazardTracking();
    void updateHazardTrackingStatus(const std::string& hazard_id);
    double calculateHazardCoverage(const std::string& hazard_id) const;
    bool isHazardFullyMitigated(const std::string& hazard_id) const;
    void detectUnmappedCriticalHazards();
    void suggestDefectMappings(const std::string& hazard_id);
};

class CatastrophicHazardMonitor {
public:
    CatastrophicHazardMonitor(std::shared_ptr<HazardAnalysisMapper> mapper);
    
    struct CatastrophicHazardAlert {
        std::string hazard_id;
        std::string hazard_description;
        std::string alert_reason;
        fta::SeverityCategory severity;
        std::vector<std::string> affected_systems;
        std::chrono::system_clock::time_point alert_time;
        bool acknowledged;
    };
    
    void startMonitoring(std::chrono::milliseconds check_interval);
    
    void stopMonitoring();
    
    std::vector<CatastrophicHazardAlert> getActiveAlerts() const;
    
    bool acknowledgeAlert(const std::string& hazard_id);
    
    void setAlertCallback(std::function<void(const CatastrophicHazardAlert&)> callback);
    
    struct MonitoringMetrics {
        size_t total_catastrophic_hazards;
        size_t unmitigated_catastrophic_hazards;
        size_t partially_mitigated_hazards;
        size_t fully_mitigated_hazards;
        double average_mitigation_coverage;
        std::chrono::system_clock::time_point last_check;
    };
    
    MonitoringMetrics getMetrics() const { return current_metrics_; }
    
    bool generateComplianceEvidence(const std::string& output_path) const;

private:
    std::shared_ptr<HazardAnalysisMapper> mapper_;
    std::vector<CatastrophicHazardAlert> active_alerts_;
    MonitoringMetrics current_metrics_;
    std::function<void(const CatastrophicHazardAlert&)> alert_callback_;
    bool monitoring_active_;
    std::thread monitoring_thread_;
    std::mutex alerts_mutex_;
    std::condition_variable monitoring_cv_;
    
    void monitoringLoop(std::chrono::milliseconds interval);
    void checkForNewCatastrophicHazards();
    void updateMetrics();
    void raiseAlert(const std::string& hazard_id, const std::string& reason);
};

}  // namespace safety
}  // namespace autopilot

#endif  // HAZARD_ANALYSIS_MAPPER_H