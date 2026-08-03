#ifndef CATASTROPHIC_DEFECT_TRACKER_H
#define CATASTROPHIC_DEFECT_TRACKER_H

#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <functional>
#include <thread>
#include <mutex>
#include <condition_variable>
#include "issue_anomaly_tracker.h"
#include "system_safety_assessment.h"
#include "hazard_analysis_mapper.h"
#include "certification_integration.h"

namespace autopilot {
namespace safety {

class CatastrophicDefectTracker {
public:
    struct CatastrophicDefect {
        std::string defect_id;
        std::string title;
        std::string description;
        ap::certification::IssueSeverity severity = ap::certification::IssueSeverity::NO_EFFECT;
        std::vector<std::string> linked_hazard_ids;
        std::vector<std::string> affected_dal_a_components;
        std::vector<std::string> affected_dal_b_components;
        
        struct ImpactAssessment {
            bool affects_flight_control = false;
            bool affects_envelope_protection = false;
            bool affects_stall_protection = false;
            bool affects_sensor_fusion = false;
            bool affects_mode_management = false;
            double safety_impact_score = 0.0;
            std::string worst_case_scenario;
        } impact;
        
        struct MitigationStatus {
            std::vector<std::string> active_mitigations;
            std::vector<std::string> planned_mitigations;
            double mitigation_effectiveness = 0.0;
            std::chrono::system_clock::time_point target_resolution_date;
            bool has_workaround = false;
            std::string workaround_description;
        } mitigation;
        
        struct VerificationStatus {
            bool test_case_exists = false;
            bool test_passed = false;
            bool regression_test_added = false;
            double mc_dc_coverage = 0.0;
            std::vector<std::string> verification_evidence;
        } verification;
        
        ap::certification::IssueStatus current_status = ap::certification::IssueStatus::OPEN;
        ap::certification::IssuePriority priority = ap::certification::IssuePriority::NONE;
        std::chrono::system_clock::time_point created_date;
        std::chrono::system_clock::time_point last_updated;
        std::chrono::system_clock::time_point sla_deadline;
        bool is_blocking_certification = false;
        bool requires_faa_notification = false;
    };
    
    struct DefectMetrics {
        size_t total_catastrophic_defects;
        size_t total_hazardous_defects;
        size_t open_catastrophic_defects;
        size_t open_hazardous_defects;
        size_t overdue_defects;
        size_t defects_blocking_certification;
        double average_resolution_time_days;
        double defect_escape_rate;
        std::map<std::string, size_t> defects_by_component;
        std::chrono::system_clock::time_point last_updated;
    };
    
    CatastrophicDefectTracker(
        std::shared_ptr<ap::certification::IssueAnomalyTracker> base_tracker,
        std::shared_ptr<HazardAnalysisMapper> hazard_mapper,
        std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa,
        std::shared_ptr<ap::certification::CertificationIntegration> cert_integration);
    
    bool registerCatastrophicDefect(
        const std::string& defect_id,
        const std::vector<std::string>& linked_hazard_ids,
        const CatastrophicDefect::ImpactAssessment& impact);
    
    bool updateDefectImpactAssessment(
        const std::string& defect_id,
        const CatastrophicDefect::ImpactAssessment& impact);
    
    bool updateMitigationStatus(
        const std::string& defect_id,
        const CatastrophicDefect::MitigationStatus& mitigation);
    
    bool updateVerificationStatus(
        const std::string& defect_id,
        const CatastrophicDefect::VerificationStatus& verification);
    
    std::vector<CatastrophicDefect> getAllCatastrophicDefects() const;
    
    std::vector<CatastrophicDefect> getOpenCatastrophicDefects() const;
    
    std::vector<CatastrophicDefect> getDefectsAffectingComponent(
        const std::string& component_name) const;
    
    std::vector<CatastrophicDefect> getDefectsBlockingCertification() const;
    
    std::vector<CatastrophicDefect> getOverdueDefects() const;
    
    CatastrophicDefect* getDefect(const std::string& defect_id);
    
    DefectMetrics calculateMetrics() const;
    
    bool performSafetyImpactAnalysis(const std::string& defect_id);
    
    double calculateDefectRiskScore(const std::string& defect_id) const;
    
    bool generateDO178CComplianceReport(const std::string& output_path) const;
    
    bool generateFAANotificationReport(const std::string& output_path) const;
    
    bool generateExecutiveSafetyReport(const std::string& output_path) const;
    
    void enableRealTimeMonitoring(bool enable);
    
    void setSLAThresholds(
        std::chrono::hours catastrophic_sla,
        std::chrono::hours hazardous_sla);
    
    void setNotificationCallback(
        std::function<void(const CatastrophicDefect&, const std::string&)> callback);
    
    struct ComplianceValidation {
        bool all_catastrophic_tracked;
        bool all_have_impact_assessment;
        bool all_have_mitigation_plan;
        bool all_have_verification_plan;
        bool meets_sla_requirements;
        std::vector<std::string> compliance_gaps;
    };
    
    ComplianceValidation validateCompliance() const;
    
    bool exportToJSON(const std::string& output_path) const;
    
    bool importFromJSON(const std::string& input_path);

private:
    std::shared_ptr<ap::certification::IssueAnomalyTracker> base_tracker_;
    std::shared_ptr<HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa_;
    std::shared_ptr<ap::certification::CertificationIntegration> cert_integration_;
    
    std::map<std::string, CatastrophicDefect> catastrophic_defects_;
    mutable std::mutex defects_mutex_;
    
    std::chrono::hours catastrophic_sla_{24};
    std::chrono::hours hazardous_sla_{72};
    
    bool monitoring_enabled_;
    std::thread monitoring_thread_;
    std::condition_variable monitoring_cv_;
    
    std::function<void(const CatastrophicDefect&, const std::string&)> notification_callback_;
    
    void monitoringLoop();
    void checkSLACompliance();
    void updateDefectFromBaseTracker(const std::string& defect_id);
    void calculateImpactScore(CatastrophicDefect& defect);
    void notifyStakeholders(const CatastrophicDefect& defect, const std::string& event);
    bool isDefectResolved(const CatastrophicDefect& defect) const;
    std::chrono::system_clock::time_point calculateSLADeadline(
        ap::certification::IssueSeverity severity) const;
};

class CatastrophicDefectAnalyzer {
public:
    CatastrophicDefectAnalyzer(
        std::shared_ptr<CatastrophicDefectTracker> tracker,
        std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa);
    
    struct TrendAnalysis {
        double defect_introduction_rate;  
        double defect_resolution_rate;    
        double mean_time_to_resolve;      
        std::map<std::string, double> defect_density_by_component;
        std::vector<std::pair<std::string, size_t>> top_defect_causes;
        std::chrono::system_clock::time_point analysis_date;
    };
    
    TrendAnalysis analyzeTrends(
        std::chrono::system_clock::time_point start_date,
        std::chrono::system_clock::time_point end_date) const;
    
    struct RootCauseAnalysis {
        std::string defect_id;
        std::vector<std::string> root_causes;
        std::vector<std::string> contributing_factors;
        std::string primary_failure_mode;
        std::vector<std::string> recommended_actions;
        double recurrence_probability;
    };
    
    RootCauseAnalysis performRootCauseAnalysis(const std::string& defect_id) const;
    
    struct SafetyRiskAssessment {
        std::map<std::string, double> component_risk_scores;
        std::vector<std::string> high_risk_areas;
        double overall_system_risk_score;
        std::vector<std::string> risk_mitigation_recommendations;
    };
    
    SafetyRiskAssessment assessSystemSafetyRisk() const;
    
    bool generateParetoAnalysis(const std::string& output_path) const;
    
    bool generateDefectHeatMap(const std::string& output_path) const;
    
    std::vector<std::string> predictHighRiskComponents() const;
    
    double calculateDefectEscapeProbability(const std::string& component) const;

private:
    std::shared_ptr<CatastrophicDefectTracker> tracker_;
    std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa_;

    std::map<std::string, std::vector<std::string>> component_dependencies_;
    
    void buildComponentDependencyMap();
    double calculateComponentComplexity(const std::string& component) const;
    std::vector<std::string> identifyDefectPatterns() const;
};

}  // namespace safety
}  // namespace autopilot

#endif  // CATASTROPHIC_DEFECT_TRACKER_H
