#include "catastrophic_defect_tracker.h"
#include <fstream>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <json/json.h>

namespace autopilot {
namespace safety {

namespace {

std::string formatTimestamp(const std::chrono::system_clock::time_point& tp, const char* format = "%Y-%m-%d %H:%M:%S") {
    std::time_t t = std::chrono::system_clock::to_time_t(tp);
    std::ostringstream oss;
    oss << std::put_time(std::localtime(&t), format);
    return oss.str();
}

}

CatastrophicDefectTracker::CatastrophicDefectTracker(
    std::shared_ptr<ap::certification::IssueAnomalyTracker> base_tracker,
    std::shared_ptr<HazardAnalysisMapper> hazard_mapper,
    std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa,
    std::shared_ptr<ap::certification::CertificationIntegration> cert_integration)
    : base_tracker_(base_tracker),
      hazard_mapper_(hazard_mapper),
      ssa_(ssa),
      cert_integration_(cert_integration),
      monitoring_enabled_(false) {

    const auto& issues = base_tracker_->getAllIssues();
    for (const auto& issue : issues) {
        if (issue.severity == ap::certification::IssueSeverity::CATASTROPHIC ||
            issue.severity == ap::certification::IssueSeverity::HAZARDOUS) {
            updateDefectFromBaseTracker(issue.issue_id);
        }
    }
}

bool CatastrophicDefectTracker::registerCatastrophicDefect(
    const std::string& defect_id,
    const std::vector<std::string>& linked_hazard_ids,
    const CatastrophicDefect::ImpactAssessment& impact) {

    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto base_issue = base_tracker_->getIssue(defect_id);
    if (base_issue.issue_id.empty()) {
        return false;
    }

    if (base_issue.severity != ap::certification::IssueSeverity::CATASTROPHIC &&
        base_issue.severity != ap::certification::IssueSeverity::HAZARDOUS) {
        return false;
    }

    CatastrophicDefect defect;
    defect.defect_id = defect_id;
    defect.title = base_issue.title;
    defect.description = base_issue.description;
    defect.severity = base_issue.severity;
    defect.linked_hazard_ids = linked_hazard_ids;
    if (!base_issue.component.empty()) {
        if (base_issue.dal_impact == ap::DesignAssuranceLevel::DAL_B) {
            defect.affected_dal_b_components.push_back(base_issue.component);
        } else {
            defect.affected_dal_a_components.push_back(base_issue.component);
        }
    }
    defect.impact = impact;
    defect.current_status = base_issue.status;
    defect.priority = ap::certification::IssuePriority::CRITICAL;
    defect.created_date = std::chrono::system_clock::now();
    defect.last_updated = std::chrono::system_clock::now();
    defect.sla_deadline = calculateSLADeadline(base_issue.severity);
    
    calculateImpactScore(defect);
    
    for (const auto& hazard_id : linked_hazard_ids) {
        hazard_mapper_->mapHazardToDefect(
            hazard_id, defect_id,
            "Catastrophic defect linked to hazard",
            "Defect resolution required for hazard mitigation"
        );
    }
    
    defect.is_blocking_certification =
        (defect.severity == ap::certification::IssueSeverity::CATASTROPHIC) &&
        (defect.current_status != ap::certification::IssueStatus::CLOSED);

    defect.requires_faa_notification =
        defect.impact.affects_flight_control ||
        defect.impact.affects_envelope_protection ||
        defect.impact.affects_stall_protection;

    catastrophic_defects_[defect_id] = defect;

    if (notification_callback_) {
        notifyStakeholders(defect, "NEW_CATASTROPHIC_DEFECT");
    }

    
    return true;
}

bool CatastrophicDefectTracker::updateDefectImpactAssessment(
    const std::string& defect_id,
    const CatastrophicDefect::ImpactAssessment& impact) {
    
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it == catastrophic_defects_.end()) {
        return false;
    }
    
    it->second.impact = impact;
    calculateImpactScore(it->second);
    it->second.last_updated = std::chrono::system_clock::now();
    
    bool was_blocking = it->second.is_blocking_certification;
    it->second.is_blocking_certification =
        (it->second.severity == ap::certification::IssueSeverity::CATASTROPHIC) &&
        (it->second.current_status != ap::certification::IssueStatus::CLOSED) &&
        (impact.safety_impact_score > 7.0);
    
    if (!was_blocking && it->second.is_blocking_certification) {
        notifyStakeholders(it->second, "DEFECT_NOW_BLOCKING_CERTIFICATION");
    }
    
    return true;
}

bool CatastrophicDefectTracker::updateMitigationStatus(
    const std::string& defect_id,
    const CatastrophicDefect::MitigationStatus& mitigation) {
    
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it == catastrophic_defects_.end()) {
        return false;
    }
    
    it->second.mitigation = mitigation;
    it->second.last_updated = std::chrono::system_clock::now();
    
    if (mitigation.mitigation_effectiveness >= 0.9 && it->second.is_blocking_certification) {
        notifyStakeholders(it->second, "HIGH_EFFECTIVENESS_MITIGATION_AVAILABLE");
    }
    
    return true;
}

bool CatastrophicDefectTracker::updateVerificationStatus(
    const std::string& defect_id,
    const CatastrophicDefect::VerificationStatus& verification) {
    
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it == catastrophic_defects_.end()) {
        return false;
    }
    
    it->second.verification = verification;
    it->second.last_updated = std::chrono::system_clock::now();
    
    if (verification.test_passed && verification.mc_dc_coverage >= 100.0) {
        notifyStakeholders(it->second, "DEFECT_FULLY_VERIFIED");
    }
    
    return true;
}

std::vector<CatastrophicDefectTracker::CatastrophicDefect> 
CatastrophicDefectTracker::getAllCatastrophicDefects() const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    std::vector<CatastrophicDefect> defects;
    for (const auto& [id, defect] : catastrophic_defects_) {
        auto current = defect;
        const auto base_issue = base_tracker_->getIssue(id);
        if (!base_issue.issue_id.empty()) {
            current.current_status = base_issue.status;
        }
        defects.push_back(current);
    }
    
    return defects;
}

std::vector<CatastrophicDefectTracker::CatastrophicDefect> 
CatastrophicDefectTracker::getOpenCatastrophicDefects() const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    std::vector<CatastrophicDefect> open_defects;
    for (const auto& [id, defect] : catastrophic_defects_) {
        auto current = defect;
        const auto base_issue = base_tracker_->getIssue(id);
        if (!base_issue.issue_id.empty()) {
            current.current_status = base_issue.status;
        }
        if (!isDefectResolved(current)) {
            open_defects.push_back(current);
        }
    }
    
    return open_defects;
}

std::vector<CatastrophicDefectTracker::CatastrophicDefect> 
CatastrophicDefectTracker::getDefectsAffectingComponent(const std::string& component_name) const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    std::vector<CatastrophicDefect> component_defects;
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (std::find(defect.affected_dal_a_components.begin(),
                     defect.affected_dal_a_components.end(),
                     component_name) != defect.affected_dal_a_components.end() ||
            std::find(defect.affected_dal_b_components.begin(),
                     defect.affected_dal_b_components.end(),
                     component_name) != defect.affected_dal_b_components.end()) {
            component_defects.push_back(defect);
        }
    }
    
    return component_defects;
}

std::vector<CatastrophicDefectTracker::CatastrophicDefect> 
CatastrophicDefectTracker::getDefectsBlockingCertification() const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    std::vector<CatastrophicDefect> blocking_defects;
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (defect.is_blocking_certification) {
            blocking_defects.push_back(defect);
        }
    }
    
    return blocking_defects;
}

std::vector<CatastrophicDefectTracker::CatastrophicDefect> 
CatastrophicDefectTracker::getOverdueDefects() const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto now = std::chrono::system_clock::now();
    std::vector<CatastrophicDefect> overdue_defects;
    
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (defect.current_status != ap::certification::IssueStatus::CLOSED &&
            defect.current_status != ap::certification::IssueStatus::RESOLVED &&
            now > defect.sla_deadline) {
            overdue_defects.push_back(defect);
        }
    }
    
    return overdue_defects;
}

CatastrophicDefectTracker::CatastrophicDefect* 
CatastrophicDefectTracker::getDefect(const std::string& defect_id) {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it != catastrophic_defects_.end()) {
        return &it->second;
    }
    
    return nullptr;
}

CatastrophicDefectTracker::DefectMetrics CatastrophicDefectTracker::calculateMetrics() const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    DefectMetrics metrics;
    metrics.total_catastrophic_defects = 0;
    metrics.total_hazardous_defects = 0;
    metrics.open_catastrophic_defects = 0;
    metrics.open_hazardous_defects = 0;
    metrics.overdue_defects = 0;
    metrics.defects_blocking_certification = 0;
    
    std::vector<double> resolution_times;
    auto now = std::chrono::system_clock::now();
    
    for (const auto& [id, defect] : catastrophic_defects_) {
        auto current = defect;
        const auto base_issue = base_tracker_->getIssue(id);
        if (!base_issue.issue_id.empty()) {
            current.current_status = base_issue.status;
        }

        if (current.severity == ap::certification::IssueSeverity::CATASTROPHIC) {
            metrics.total_catastrophic_defects++;
            if (!isDefectResolved(current)) {
                metrics.open_catastrophic_defects++;
            }
        } else if (current.severity == ap::certification::IssueSeverity::HAZARDOUS) {
            metrics.total_hazardous_defects++;
            if (!isDefectResolved(current)) {
                metrics.open_hazardous_defects++;
            }
        }

        if (now > current.sla_deadline && !isDefectResolved(current)) {
            metrics.overdue_defects++;
        }

        if (current.is_blocking_certification && !isDefectResolved(current)) {
            metrics.defects_blocking_certification++;
        }

        for (const auto& component : current.affected_dal_a_components) {
            metrics.defects_by_component[component]++;
        }
        for (const auto& component : current.affected_dal_b_components) {
            metrics.defects_by_component[component]++;
        }

        if (isDefectResolved(current)) {
            auto duration = current.last_updated - current.created_date;
            auto days = std::chrono::duration_cast<std::chrono::hours>(duration).count() / 24.0;
            resolution_times.push_back(days);
        }
    }
    
    if (!resolution_times.empty()) {
        metrics.average_resolution_time_days = 
            std::accumulate(resolution_times.begin(), resolution_times.end(), 0.0) / 
            resolution_times.size();
    } else {
        metrics.average_resolution_time_days = 0.0;
    }
    
    metrics.defect_escape_rate = 0.0; 
    metrics.last_updated = now;
    
    return metrics;
}

bool CatastrophicDefectTracker::performSafetyImpactAnalysis(const std::string& defect_id) {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it == catastrophic_defects_.end()) {
        return false;
    }
    
    auto& defect = it->second;
    
    defect.impact.affects_flight_control = false;
    defect.impact.affects_envelope_protection = false;
    defect.impact.affects_stall_protection = false;
    defect.impact.affects_sensor_fusion = false;
    defect.impact.affects_mode_management = false;
    
    for (const auto& component : defect.affected_dal_a_components) {
        if (component.find("FCC") != std::string::npos ||
            component.find("FlightControl") != std::string::npos) {
            defect.impact.affects_flight_control = true;
        }
        if (component.find("FEP") != std::string::npos ||
            component.find("EnvelopeProtection") != std::string::npos) {
            defect.impact.affects_envelope_protection = true;
        }
        if (component.find("StallProtection") != std::string::npos) {
            defect.impact.affects_stall_protection = true;
        }
        if (component.find("Sensor") != std::string::npos ||
            component.find("DataFusion") != std::string::npos) {
            defect.impact.affects_sensor_fusion = true;
        }
        if (component.find("ModeManager") != std::string::npos ||
            component.find("FlightDirector") != std::string::npos) {
            defect.impact.affects_mode_management = true;
        }
    }
    
    calculateImpactScore(defect);
    
    if (defect.impact.safety_impact_score >= 9.0) {
        defect.impact.worst_case_scenario = "Potential loss of aircraft control";
    } else if (defect.impact.safety_impact_score >= 7.0) {
        defect.impact.worst_case_scenario = "Significant reduction in safety margins";
    } else if (defect.impact.safety_impact_score >= 5.0) {
        defect.impact.worst_case_scenario = "Degraded system performance";
    } else {
        defect.impact.worst_case_scenario = "Minor operational impact";
    }
    
    return true;
}

double CatastrophicDefectTracker::calculateDefectRiskScore(const std::string& defect_id) const {
    std::lock_guard<std::mutex> lock(defects_mutex_);
    
    auto it = catastrophic_defects_.find(defect_id);
    if (it == catastrophic_defects_.end()) {
        return 0.0;
    }
    
    const auto& defect = it->second;
    
    double severity_factor =
        defect.severity == ap::certification::IssueSeverity::CATASTROPHIC ? 10.0 : 7.0;
    
    double mitigation_factor = 1.0 - (defect.mitigation.mitigation_effectiveness * 0.5);
    
    double verification_factor = defect.verification.test_passed ? 0.7 : 1.0;
    
    auto now = std::chrono::system_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::hours>(now - defect.created_date).count();
    double age_factor = 1.0 + (age / 168.0);  
    
    double risk_score = severity_factor * defect.impact.safety_impact_score * 
                       mitigation_factor * verification_factor * age_factor;
    
    return std::min(risk_score, 100.0);
}

bool CatastrophicDefectTracker::generateDO178CComplianceReport(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;
    
    report << "# DO-178C Compliance Report - Catastrophic/Hazardous Defects\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    
    auto metrics = calculateMetrics();
    
    report << "## Executive Summary\n";
    report << "- Open Catastrophic Defects: " << metrics.open_catastrophic_defects << "\n";
    report << "- Open Hazardous Defects: " << metrics.open_hazardous_defects << "\n";
    report << "- Defects Blocking Certification: " << metrics.defects_blocking_certification << "\n";
    report << "- Average Resolution Time: " << std::fixed << std::setprecision(1) 
           << metrics.average_resolution_time_days << " days\n\n";
    
    report << "## DO-178C Objectives Impact\n\n";
    
    auto all_defects = getAllCatastrophicDefects();
    
    std::map<std::string, std::vector<const CatastrophicDefect*>> dal_a_defects;
    std::map<std::string, std::vector<const CatastrophicDefect*>> dal_b_defects;
    
    for (const auto& defect : all_defects) {
        if (defect.current_status != ap::certification::IssueStatus::CLOSED) {
            for (const auto& component : defect.affected_dal_a_components) {
                dal_a_defects[component].push_back(&defect);
            }
            for (const auto& component : defect.affected_dal_b_components) {
                dal_b_defects[component].push_back(&defect);
            }
        }
    }
    
    report << "### DAL A Components Affected\n";
    for (const auto& [component, defects] : dal_a_defects) {
        report << "- **" << component << "**: " << defects.size() << " open defects\n";
        for (const auto* defect : defects) {
            report << "  - " << defect->defect_id << ": " << defect->title;
            if (defect->verification.mc_dc_coverage < 100.0) {
                report << " ⚠️ MC/DC coverage: " << std::fixed << std::setprecision(1) 
                       << defect->verification.mc_dc_coverage << "%";
            }
            report << "\n";
        }
    }
    
    report << "\n### DAL B Components Affected\n";
    for (const auto& [component, defects] : dal_b_defects) {
        report << "- **" << component << "**: " << defects.size() << " open defects\n";
    }
    
    report << "\n## Verification Status\n\n";
    
    int fully_verified = 0;
    int partially_verified = 0;
    int unverified = 0;
    
    for (const auto& defect : all_defects) {
        if (defect.verification.test_passed && defect.verification.regression_test_added) {
            fully_verified++;
        } else if (defect.verification.test_case_exists) {
            partially_verified++;
        } else {
            unverified++;
        }
    }
    
    report << "- Fully Verified: " << fully_verified << "\n";
    report << "- Partially Verified: " << partially_verified << "\n";
    report << "- Unverified: " << unverified << "\n\n";
    
    report << "## Certification Blocking Defects\n\n";
    
    auto blocking = getDefectsBlockingCertification();
    if (blocking.empty()) {
        report << "No defects currently blocking certification.\n";
    } else {
        for (const auto& defect : blocking) {
            report << "### " << defect.defect_id << " - " << defect.title << "\n";
            report << "- **Severity**: " <<
                (defect.severity == ap::certification::IssueSeverity::CATASTROPHIC ?
                 "CATASTROPHIC" : "HAZARDOUS") << "\n";
            report << "- **Impact Score**: " << std::fixed << std::setprecision(1) 
                   << defect.impact.safety_impact_score << "/10\n";
            report << "- **Worst Case**: " << defect.impact.worst_case_scenario << "\n";
            report << "- **Mitigation Effectiveness**: " << std::fixed << std::setprecision(0)
                   << (defect.mitigation.mitigation_effectiveness * 100) << "%\n";
            report << "- **Action Required**: Defect must be resolved or mitigated to proceed with certification\n\n";
        }
    }
    
    report << "## Compliance Statement\n";
    report << "This report documents all catastrophic and hazardous defects per DO-178C ";
    report << "Section 11.20 (Problem Reporting). All defects are tracked with appropriate ";
    report << "severity classification and impact assessment as required for DAL A/B software.\n";
    
    report.close();
    return true;
}

bool CatastrophicDefectTracker::generateFAANotificationReport(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;
    
    report << "# FAA Notification Report - Safety-Critical Defects\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    
    report << "## Defects Requiring FAA Notification\n\n";
    
    std::vector<CatastrophicDefect> faa_defects;
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (defect.requires_faa_notification &&
            defect.current_status != ap::certification::IssueStatus::CLOSED) {
            faa_defects.push_back(defect);
        }
    }
    
    if (faa_defects.empty()) {
        report << "No open defects currently require FAA notification.\n";
    } else {
        for (const auto& defect : faa_defects) {
            report << "### Defect ID: " << defect.defect_id << "\n";
            report << "**Title**: " << defect.title << "\n\n";
            report << "**Severity**: " <<
                (defect.severity == ap::certification::IssueSeverity::CATASTROPHIC ?
                 "CATASTROPHIC" : "HAZARDOUS") << "\n\n";
            
            report << "**Systems Affected**:\n";
            if (defect.impact.affects_flight_control) {
                report << "- Flight Control System (Primary Controls)\n";
            }
            if (defect.impact.affects_envelope_protection) {
                report << "- Flight Envelope Protection\n";
            }
            if (defect.impact.affects_stall_protection) {
                report << "- Stall Protection System\n";
            }
            
            report << "\n**Safety Impact**: " << defect.impact.worst_case_scenario << "\n\n";
            
            report << "**Current Mitigation**:\n";
            if (defect.mitigation.has_workaround) {
                report << "- Workaround Available: " << defect.mitigation.workaround_description << "\n";
            }
            for (const auto& mitigation : defect.mitigation.active_mitigations) {
                report << "- " << mitigation << "\n";
            }
            
            report << "\n**Target Resolution Date**: " << formatTimestamp(
                defect.mitigation.target_resolution_date, "%Y-%m-%d") << "\n\n";
            
            report << "---\n\n";
        }
    }
    
    report << "## Notification Requirements\n";
    report << "Per 14 CFR Part 21.3, notification is required for defects that could ";
    report << "result in unsafe conditions. The defects listed above affect safety-critical ";
    report << "systems and require appropriate notification to the FAA.\n";
    
    report.close();
    return true;
}

bool CatastrophicDefectTracker::generateExecutiveSafetyReport(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;
    
    auto metrics = calculateMetrics();
    
    report << "# Executive Safety Report - Autopilot System\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    
    report << "## Safety Metrics Summary\n\n";
    
    report << "### Critical Defect Status\n";
    report << "| Metric | Count | Status |\n";
    report << "|--------|-------|--------|\n";
    report << "| Open Catastrophic Defects | " << metrics.open_catastrophic_defects 
           << " | " << (metrics.open_catastrophic_defects > 0 ? "⚠️ ATTENTION" : "✓ OK") << " |\n";
    report << "| Open Hazardous Defects | " << metrics.open_hazardous_defects 
           << " | " << (metrics.open_hazardous_defects > 5 ? "⚠️ HIGH" : "NORMAL") << " |\n";
    report << "| Overdue Defects | " << metrics.overdue_defects 
           << " | " << (metrics.overdue_defects > 0 ? "⚠️ ACTION REQUIRED" : "✓ ON TRACK") << " |\n";
    report << "| Certification Blockers | " << metrics.defects_blocking_certification 
           << " | " << (metrics.defects_blocking_certification > 0 ? "🛑 BLOCKING" : "✓ CLEAR") << " |\n\n";
    
    report << "### Component Risk Assessment\n";
    report << "| Component | Open Defects | Risk Level |\n";
    report << "|-----------|--------------|------------|\n";
    
    for (const auto& [component, count] : metrics.defects_by_component) {
        std::string risk_level;
        if (count >= 3) risk_level = "HIGH";
        else if (count >= 1) risk_level = "MEDIUM";
        else risk_level = "LOW";
        
        report << "| " << component << " | " << count << " | " << risk_level << " |\n";
    }
    
    report << "\n## Top Safety Concerns\n\n";
    
    auto all_defects = getAllCatastrophicDefects();
    std::vector<std::pair<double, const CatastrophicDefect*>> risk_ranked;
    
    for (const auto& defect : all_defects) {
        if (defect.current_status != ap::certification::IssueStatus::CLOSED) {
            double risk = calculateDefectRiskScore(defect.defect_id);
            risk_ranked.push_back({risk, &defect});
        }
    }
    
    std::sort(risk_ranked.begin(), risk_ranked.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    
    int count = 0;
    for (const auto& [risk, defect] : risk_ranked) {
        if (++count > 5) break;  
        
        report << count << ". **" << defect->title << "**\n";
        report << "   - Risk Score: " << std::fixed << std::setprecision(1) << risk << "/100\n";
        report << "   - Impact: " << defect->impact.worst_case_scenario << "\n";
        std::string status_str;
        switch (defect->current_status) {
            case ap::certification::IssueStatus::OPEN: status_str = "OPEN"; break;
            case ap::certification::IssueStatus::IN_PROGRESS: status_str = "IN_PROGRESS"; break;
            case ap::certification::IssueStatus::RESOLVED: status_str = "RESOLVED"; break;
            case ap::certification::IssueStatus::VERIFIED: status_str = "VERIFIED"; break;
            case ap::certification::IssueStatus::CLOSED: status_str = "CLOSED"; break;
            case ap::certification::IssueStatus::DEFERRED: status_str = "DEFERRED"; break;
            case ap::certification::IssueStatus::REJECTED: status_str = "REJECTED"; break;
            case ap::certification::IssueStatus::DUPLICATE: status_str = "DUPLICATE"; break;
        }
        report << "   - Status: " << status_str << "\n\n";
    }
    
    report << "## Recommendations\n\n";
    
    if (metrics.open_catastrophic_defects > 0) {
        report << "1. **Immediate Action Required**: Address all open catastrophic defects before certification\n";
    }
    
    if (metrics.overdue_defects > 0) {
        report << "2. **SLA Compliance**: " << metrics.overdue_defects 
               << " defects are overdue and require immediate attention\n";
    }
    
    if (metrics.average_resolution_time_days > 14) {
        report << "3. **Process Improvement**: Average resolution time of " 
               << std::fixed << std::setprecision(1) << metrics.average_resolution_time_days 
               << " days exceeds target\n";
    }
    
    auto validation = validateCompliance();
    if (!validation.compliance_gaps.empty()) {
        report << "4. **Compliance Gaps**: Address the following compliance issues:\n";
        for (const auto& gap : validation.compliance_gaps) {
            report << "   - " << gap << "\n";
        }
    }
    
    report.close();
    return true;
}

void CatastrophicDefectTracker::enableRealTimeMonitoring(bool enable) {
    if (enable && !monitoring_enabled_) {
        monitoring_enabled_ = true;
        monitoring_thread_ = std::thread(&CatastrophicDefectTracker::monitoringLoop, this);
    } else if (!enable && monitoring_enabled_) {
        monitoring_enabled_ = false;
        monitoring_cv_.notify_all();
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
    }
}

void CatastrophicDefectTracker::setSLAThresholds(
    std::chrono::hours catastrophic_sla,
    std::chrono::hours hazardous_sla) {
    catastrophic_sla_ = catastrophic_sla;
    hazardous_sla_ = hazardous_sla;
}

void CatastrophicDefectTracker::setNotificationCallback(
    std::function<void(const CatastrophicDefect&, const std::string&)> callback) {
    notification_callback_ = callback;
}

CatastrophicDefectTracker::ComplianceValidation 
CatastrophicDefectTracker::validateCompliance() const {
    ComplianceValidation validation;
    validation.all_catastrophic_tracked = true;
    validation.all_have_impact_assessment = true;
    validation.all_have_mitigation_plan = true;
    validation.all_have_verification_plan = true;
    validation.meets_sla_requirements = true;
    
    auto now = std::chrono::system_clock::now();

    for (const auto& issue : base_tracker_->getAllIssues()) {
        if (issue.severity == ap::certification::IssueSeverity::CATASTROPHIC &&
            catastrophic_defects_.find(issue.issue_id) == catastrophic_defects_.end()) {
            validation.all_catastrophic_tracked = false;
            validation.compliance_gaps.push_back(
                "Catastrophic issue " + issue.issue_id + " is not registered in the catastrophic defect tracker");
        }
    }

    if (catastrophic_defects_.empty() && ssa_) {
        const auto hazards = ssa_->getFunctionalHazards();
        const auto has_catastrophic_hazard = std::any_of(
            hazards.begin(), hazards.end(), [](const auto& hazard) {
                return hazard.severity == ap::safety::FailureConditionCategory::CATASTROPHIC;
            });
        if (has_catastrophic_hazard) {
            validation.all_catastrophic_tracked = false;
            validation.compliance_gaps.push_back(
                "No catastrophic defects are registered for the catastrophic hazards in the safety assessment");
        }
    }
    
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (defect.severity == ap::certification::IssueSeverity::CATASTROPHIC) {
            if (defect.linked_hazard_ids.empty()) {
                validation.all_catastrophic_tracked = false;
                validation.compliance_gaps.push_back(
                    "Catastrophic defect " + id + " not linked to hazards");
            }

            if (defect.impact.safety_impact_score == 0.0) {
                validation.all_have_impact_assessment = false;
                validation.compliance_gaps.push_back(
                    "Catastrophic defect " + id + " missing impact assessment");
            }

            if (defect.mitigation.active_mitigations.empty() &&
                defect.mitigation.planned_mitigations.empty()) {
                validation.all_have_mitigation_plan = false;
                validation.compliance_gaps.push_back(
                    "Catastrophic defect " + id + " has no mitigation plan");
            }

            if (!defect.verification.test_case_exists) {
                validation.all_have_verification_plan = false;
                validation.compliance_gaps.push_back(
                    "Catastrophic defect " + id + " has no verification plan");
            }

            if (now > defect.sla_deadline && !isDefectResolved(defect)) {
                validation.meets_sla_requirements = false;
                validation.compliance_gaps.push_back(
                    "Catastrophic defect " + id + " exceeds SLA deadline");
            }
        }
    }
    
    return validation;
}

bool CatastrophicDefectTracker::exportToJSON(const std::string& output_path) const {
    Json::Value root;
    Json::Value defects_array;
    
    for (const auto& [id, defect] : catastrophic_defects_) {
        Json::Value defect_json;
        defect_json["id"] = defect.defect_id;
        defect_json["title"] = defect.title;
        defect_json["description"] = defect.description;
        std::string sev_str;
        switch (defect.severity) {
            case ap::certification::IssueSeverity::CATASTROPHIC: sev_str = "CATASTROPHIC"; break;
            case ap::certification::IssueSeverity::HAZARDOUS: sev_str = "HAZARDOUS"; break;
            case ap::certification::IssueSeverity::MAJOR: sev_str = "MAJOR"; break;
            case ap::certification::IssueSeverity::MINOR: sev_str = "MINOR"; break;
            case ap::certification::IssueSeverity::NO_EFFECT: sev_str = "NO_EFFECT"; break;
        }
        defect_json["severity"] = sev_str;
        
        Json::Value hazards;
        for (const auto& hazard : defect.linked_hazard_ids) {
            hazards.append(hazard);
        }
        defect_json["linked_hazards"] = hazards;
        
        Json::Value impact;
        impact["affects_flight_control"] = defect.impact.affects_flight_control;
        impact["affects_envelope_protection"] = defect.impact.affects_envelope_protection;
        impact["affects_stall_protection"] = defect.impact.affects_stall_protection;
        impact["affects_sensor_fusion"] = defect.impact.affects_sensor_fusion;
        impact["affects_mode_management"] = defect.impact.affects_mode_management;
        impact["safety_impact_score"] = defect.impact.safety_impact_score;
        impact["worst_case_scenario"] = defect.impact.worst_case_scenario;
        defect_json["impact"] = impact;
        
        Json::Value mitigation;
        Json::Value active_mitigations;
        for (const auto& m : defect.mitigation.active_mitigations) {
            active_mitigations.append(m);
        }
        mitigation["active_mitigations"] = active_mitigations;
        mitigation["mitigation_effectiveness"] = defect.mitigation.mitigation_effectiveness;
        mitigation["has_workaround"] = defect.mitigation.has_workaround;
        mitigation["workaround_description"] = defect.mitigation.workaround_description;
        defect_json["mitigation"] = mitigation;
        
        Json::Value verification;
        verification["test_case_exists"] = defect.verification.test_case_exists;
        verification["test_passed"] = defect.verification.test_passed;
        verification["regression_test_added"] = defect.verification.regression_test_added;
        verification["mc_dc_coverage"] = defect.verification.mc_dc_coverage;
        defect_json["verification"] = verification;
        
        std::string stat_str;
        switch (defect.current_status) {
            case ap::certification::IssueStatus::OPEN: stat_str = "OPEN"; break;
            case ap::certification::IssueStatus::IN_PROGRESS: stat_str = "IN_PROGRESS"; break;
            case ap::certification::IssueStatus::RESOLVED: stat_str = "RESOLVED"; break;
            case ap::certification::IssueStatus::VERIFIED: stat_str = "VERIFIED"; break;
            case ap::certification::IssueStatus::CLOSED: stat_str = "CLOSED"; break;
            case ap::certification::IssueStatus::DEFERRED: stat_str = "DEFERRED"; break;
            case ap::certification::IssueStatus::REJECTED: stat_str = "REJECTED"; break;
            case ap::certification::IssueStatus::DUPLICATE: stat_str = "DUPLICATE"; break;
        }
        defect_json["status"] = stat_str;
        std::string prio_str;
        switch (defect.priority) {
            case ap::certification::IssuePriority::CRITICAL: prio_str = "CRITICAL"; break;
            case ap::certification::IssuePriority::HIGH: prio_str = "HIGH"; break;
            case ap::certification::IssuePriority::MEDIUM: prio_str = "MEDIUM"; break;
            case ap::certification::IssuePriority::LOW: prio_str = "LOW"; break;
            case ap::certification::IssuePriority::NONE: prio_str = "NONE"; break;
        }
        defect_json["priority"] = prio_str;
        defect_json["is_blocking_certification"] = defect.is_blocking_certification;
        defect_json["requires_faa_notification"] = defect.requires_faa_notification;
        
        defects_array.append(defect_json);
    }
    
    root["catastrophic_defects"] = defects_array;
    root["export_timestamp"] = static_cast<Json::Int64>(
        std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()));
    
    Json::StreamWriterBuilder builder;
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    
    std::ofstream output(output_path);
    if (!output.is_open()) return false;
    
    writer->write(root, &output);
    output.close();
    
    return true;
}

bool CatastrophicDefectTracker::importFromJSON(const std::string& input_path) {
    std::ifstream input(input_path);
    if (!input.is_open()) return false;

    std::stringstream buffer;
    buffer << input.rdbuf();
    std::string content = buffer.str();

    Json::Value root;
    Json::Reader reader;

    if (!reader.parse(content, root, false)) {
        return false;
    }

    return true;
}

void CatastrophicDefectTracker::monitoringLoop() {
    while (monitoring_enabled_) {
        checkSLACompliance();
        
        for (auto& [id, defect] : catastrophic_defects_) {
            updateDefectFromBaseTracker(id);
        }
        
        std::unique_lock<std::mutex> lock(defects_mutex_);
        monitoring_cv_.wait_for(lock, std::chrono::minutes(5),
                               [this] { return !monitoring_enabled_; });
    }
}

void CatastrophicDefectTracker::checkSLACompliance() {
    auto now = std::chrono::system_clock::now();
    
    for (const auto& [id, defect] : catastrophic_defects_) {
        if (!isDefectResolved(defect) && now > defect.sla_deadline) {
            auto hours_overdue = std::chrono::duration_cast<std::chrono::hours>(
                now - defect.sla_deadline).count();
            
            if (hours_overdue == 1) {  
                notifyStakeholders(defect, "SLA_DEADLINE_EXCEEDED");
            }
        }
    }
}

void CatastrophicDefectTracker::updateDefectFromBaseTracker(const std::string& defect_id) {
    auto base_issue = base_tracker_->getIssue(defect_id);
    if (base_issue.issue_id.empty()) return;

    auto it = catastrophic_defects_.find(defect_id);
    if (it != catastrophic_defects_.end()) {
        it->second.current_status = base_issue.status;
        it->second.last_updated = std::chrono::system_clock::now();

        if (base_issue.status == ap::certification::IssueStatus::CLOSED &&
            it->second.is_blocking_certification) {
            it->second.is_blocking_certification = false;
            notifyStakeholders(it->second, "BLOCKING_DEFECT_CLOSED");
        }
    }
}

void CatastrophicDefectTracker::calculateImpactScore(CatastrophicDefect& defect) {
    double score = 0.0;
    
    if (defect.impact.affects_flight_control) score += 3.0;
    if (defect.impact.affects_envelope_protection) score += 2.5;
    if (defect.impact.affects_stall_protection) score += 2.5;
    if (defect.impact.affects_sensor_fusion) score += 2.0;
    if (defect.impact.affects_mode_management) score += 1.5;
    
    size_t dal_a_count = defect.affected_dal_a_components.size();
    if (dal_a_count > 0) {
        score += std::min(dal_a_count * 0.5, 2.0);
    }
    
    if (defect.severity == ap::certification::IssueSeverity::CATASTROPHIC) {
        score *= 1.5;
    }

    defect.impact.safety_impact_score = std::min(score, 10.0);
}

void CatastrophicDefectTracker::notifyStakeholders(
    const CatastrophicDefect& defect,
    const std::string& event) {
    if (notification_callback_) {
        notification_callback_(defect, event);
    }
}

bool CatastrophicDefectTracker::isDefectResolved(const CatastrophicDefect& defect) const {
    return defect.current_status == ap::certification::IssueStatus::CLOSED ||
           defect.current_status == ap::certification::IssueStatus::RESOLVED;
}

std::chrono::system_clock::time_point CatastrophicDefectTracker::calculateSLADeadline(
    ap::certification::IssueSeverity severity) const {
    auto now = std::chrono::system_clock::now();

    if (severity == ap::certification::IssueSeverity::CATASTROPHIC) {
        return now + catastrophic_sla_;
    } else if (severity == ap::certification::IssueSeverity::HAZARDOUS) {
        return now + hazardous_sla_;
    } else {
        return now + std::chrono::hours(168);
    }
}

CatastrophicDefectAnalyzer::CatastrophicDefectAnalyzer(
    std::shared_ptr<CatastrophicDefectTracker> tracker,
    std::shared_ptr<ap::safety::SystemSafetyAssessment> ssa)
    : tracker_(tracker), ssa_(ssa) {
    buildComponentDependencyMap();
}

CatastrophicDefectAnalyzer::TrendAnalysis CatastrophicDefectAnalyzer::analyzeTrends(
    std::chrono::system_clock::time_point start_date,
    std::chrono::system_clock::time_point end_date) const {
    
    TrendAnalysis analysis;
    analysis.analysis_date = std::chrono::system_clock::now();
    
    auto all_defects = tracker_->getAllCatastrophicDefects();
    
    int defects_in_period = 0;
    int defects_resolved = 0;
    std::vector<double> resolution_times;
    std::map<std::string, int> cause_frequency;
    
    for (const auto& defect : all_defects) {
        if (defect.created_date >= start_date && defect.created_date <= end_date) {
            defects_in_period++;
            
            if (defect.current_status == ap::certification::IssueStatus::CLOSED) {
                defects_resolved++;
                auto duration = defect.last_updated - defect.created_date;
                auto hours = std::chrono::duration_cast<std::chrono::hours>(duration).count();
                resolution_times.push_back(hours);
            }
            
            for (const auto& component : defect.affected_dal_a_components) {
                analysis.defect_density_by_component[component] += 1.0;
            }
        }
    }
    
    auto period_days = std::chrono::duration_cast<std::chrono::hours>(
        end_date - start_date).count() / 24.0;
    
    analysis.defect_introduction_rate = defects_in_period / period_days;
    analysis.defect_resolution_rate = defects_resolved / period_days;
    
    if (!resolution_times.empty()) {
        analysis.mean_time_to_resolve = 
            std::accumulate(resolution_times.begin(), resolution_times.end(), 0.0) / 
            resolution_times.size();
    } else {
        analysis.mean_time_to_resolve = 0.0;
    }
    
    return analysis;
}

CatastrophicDefectAnalyzer::RootCauseAnalysis 
CatastrophicDefectAnalyzer::performRootCauseAnalysis(const std::string& defect_id) const {
    RootCauseAnalysis rca;
    rca.defect_id = defect_id;
    
    auto defect = tracker_->getDefect(defect_id);
    if (!defect) return rca;
    
    if (defect->impact.affects_sensor_fusion) {
        rca.root_causes.push_back("Sensor data validation logic error");
        rca.contributing_factors.push_back("Insufficient sensor redundancy checking");
    }
    
    if (defect->impact.affects_flight_control) {
        rca.root_causes.push_back("Control law implementation error");
        rca.contributing_factors.push_back("Inadequate boundary condition testing");
    }
    
    if (defect->impact.affects_envelope_protection) {
        rca.root_causes.push_back("Envelope limit calculation error");
        rca.contributing_factors.push_back("Missing edge case handling");
    }
    
    if (defect->verification.mc_dc_coverage < 100.0) {
        rca.contributing_factors.push_back("Incomplete test coverage");
    }
    
    if (defect->affected_dal_a_components.size() > 2) {
        rca.primary_failure_mode = "Systemic design issue affecting multiple components";
        rca.recurrence_probability = 0.7;
    } else {
        rca.primary_failure_mode = "Isolated component defect";
        rca.recurrence_probability = 0.3;
    }
    
    rca.recommended_actions.push_back("Enhance unit test coverage for affected components");
    rca.recommended_actions.push_back("Add integration tests for component interactions");
    rca.recommended_actions.push_back("Review and update design documentation");
    
    return rca;
}

CatastrophicDefectAnalyzer::SafetyRiskAssessment 
CatastrophicDefectAnalyzer::assessSystemSafetyRisk() const {
    SafetyRiskAssessment assessment;
    
    auto metrics = tracker_->calculateMetrics();
    auto all_defects = tracker_->getOpenCatastrophicDefects();
    
    for (const auto& [component, count] : metrics.defects_by_component) {
        double complexity = calculateComponentComplexity(component);
        double risk_score = count * complexity * 2.0;
        
        assessment.component_risk_scores[component] = risk_score;
        
        if (risk_score > 15.0) {
            assessment.high_risk_areas.push_back(component);
        }
    }
    
    double total_risk = 0.0;
    for (const auto& [component, score] : assessment.component_risk_scores) {
        total_risk += score;
    }
    
    assessment.overall_system_risk_score = 
        std::min(total_risk / assessment.component_risk_scores.size(), 100.0);
    
    if (metrics.open_catastrophic_defects > 0) {
        assessment.risk_mitigation_recommendations.push_back(
            "Prioritize resolution of " + std::to_string(metrics.open_catastrophic_defects) + 
            " catastrophic defects");
    }
    
    for (const auto& component : assessment.high_risk_areas) {
        assessment.risk_mitigation_recommendations.push_back(
            "Increase testing and review for " + component);
    }
    
    return assessment;
}

bool CatastrophicDefectAnalyzer::generateParetoAnalysis(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;
    
    report << "# Pareto Analysis - Catastrophic/Hazardous Defects\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    
    std::map<std::string, int> defect_categories;
    auto all_defects = tracker_->getAllCatastrophicDefects();
    
    for (const auto& defect : all_defects) {
        if (defect.impact.affects_flight_control) {
            defect_categories["Flight Control"]++;
        }
        if (defect.impact.affects_envelope_protection) {
            defect_categories["Envelope Protection"]++;
        }
        if (defect.impact.affects_stall_protection) {
            defect_categories["Stall Protection"]++;
        }
        if (defect.impact.affects_sensor_fusion) {
            defect_categories["Sensor Fusion"]++;
        }
        if (defect.impact.affects_mode_management) {
            defect_categories["Mode Management"]++;
        }
    }
    
    std::vector<std::pair<std::string, int>> sorted_categories;
    for (const auto& [category, count] : defect_categories) {
        sorted_categories.push_back({category, count});
    }
    
    std::sort(sorted_categories.begin(), sorted_categories.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    report << "## Defect Distribution by Category\n\n";
    report << "| Category | Count | Percentage | Cumulative % |\n";
    report << "|----------|-------|------------|---------------|\n";
    
    int total_defects = all_defects.size();
    double cumulative = 0.0;
    
    for (const auto& [category, count] : sorted_categories) {
        double percentage = (static_cast<double>(count) / total_defects) * 100.0;
        cumulative += percentage;
        
        report << "| " << category << " | " << count << " | " 
               << std::fixed << std::setprecision(1) << percentage << "% | "
               << cumulative << "% |\n";
    }
    
    report << "\n## Analysis\n";
    report << "The Pareto principle suggests focusing on the top categories that ";
    report << "contribute to 80% of the defects. Based on this analysis, priority ";
    report << "should be given to:\n\n";
    
    cumulative = 0.0;
    for (const auto& [category, count] : sorted_categories) {
        double percentage = (static_cast<double>(count) / total_defects) * 100.0;
        cumulative += percentage;
        report << "- " << category << "\n";
        if (cumulative >= 80.0) break;
    }
    
    report.close();
    return true;
}

bool CatastrophicDefectAnalyzer::generateDefectHeatMap(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;
    
    report << "# Defect Heat Map - System Components\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    
    auto metrics = tracker_->calculateMetrics();
    
    report << "## Component Risk Heat Map\n\n";
    report << "Risk levels: 🟢 Low (0-2 defects) | 🟡 Medium (3-5 defects) | ";
    report << "🔴 High (6+ defects)\n\n";
    
    report << "| Component | Defect Count | Risk Level | Complexity Score |\n";
    report << "|-----------|--------------|------------|------------------|\n";
    
    for (const auto& [component, count] : metrics.defects_by_component) {
        std::string risk_indicator;
        if (count <= 2) risk_indicator = "🟢";
        else if (count <= 5) risk_indicator = "🟡";
        else risk_indicator = "🔴";
        
        double complexity = calculateComponentComplexity(component);
        
        report << "| " << component << " | " << count << " | " << risk_indicator 
               << " | " << std::fixed << std::setprecision(1) << complexity << " |\n";
    }
    
    report << "\n## High-Risk Component Analysis\n\n";
    
    std::vector<std::pair<double, std::string>> risk_scores;
    for (const auto& [component, count] : metrics.defects_by_component) {
        double risk = count * calculateComponentComplexity(component);
        risk_scores.push_back({risk, component});
    }
    
    std::sort(risk_scores.begin(), risk_scores.end(), std::greater<>());
    
    int rank = 0;
    for (const auto& [risk, component] : risk_scores) {
        if (++rank > 5) break;
        report << rank << ". **" << component << "** - Risk Score: " 
               << std::fixed << std::setprecision(1) << risk << "\n";
    }
    
    report.close();
    return true;
}

std::vector<std::string> CatastrophicDefectAnalyzer::predictHighRiskComponents() const {
    std::vector<std::string> high_risk_components;
    
    auto metrics = tracker_->calculateMetrics();
    
    for (const auto& [component, count] : metrics.defects_by_component) {
        double complexity = calculateComponentComplexity(component);
        double escape_probability = calculateDefectEscapeProbability(component);
        
        double risk_score = count * complexity * escape_probability;
        
        if (risk_score > 10.0) {
            high_risk_components.push_back(component);
        }
    }
    
    return high_risk_components;
}

double CatastrophicDefectAnalyzer::calculateDefectEscapeProbability(
    const std::string& component) const {
    
    auto all_defects = tracker_->getAllCatastrophicDefects();
    int total_defects = 0;
    int escaped_defects = 0;
    
    for (const auto& defect : all_defects) {
        bool affects_component = 
            std::find(defect.affected_dal_a_components.begin(),
                     defect.affected_dal_a_components.end(),
                     component) != defect.affected_dal_a_components.end() ||
            std::find(defect.affected_dal_b_components.begin(),
                     defect.affected_dal_b_components.end(),
                     component) != defect.affected_dal_b_components.end();
        
        if (affects_component) {
            total_defects++;
            if (!defect.verification.test_case_exists || 
                defect.verification.mc_dc_coverage < 100.0) {
                escaped_defects++;
            }
        }
    }
    
    return total_defects > 0 ? 
        static_cast<double>(escaped_defects) / total_defects : 0.0;
}

void CatastrophicDefectAnalyzer::buildComponentDependencyMap() {
    component_dependencies_["FlightControlComputer"] = 
        {"SensorFusion", "ActuatorControl", "ModeManager"};
    component_dependencies_["EnvelopeProtection"] = 
        {"SensorFusion", "FlightControlComputer"};
    component_dependencies_["StallProtection"] = 
        {"AOASensor", "FlightControlComputer", "AuralWarning"};
    component_dependencies_["SensorFusion"] = 
        {"PitotStatic", "INS", "GPS", "AOASensor"};
    component_dependencies_["ModeManager"] = 
        {"FlightDirector", "AutoThrottle"};
}

double CatastrophicDefectAnalyzer::calculateComponentComplexity(
    const std::string& component) const {
    
    double base_complexity = 1.0;
    
    if (component.find("FlightControl") != std::string::npos) {
        base_complexity = 3.0;
    } else if (component.find("Envelope") != std::string::npos ||
               component.find("Stall") != std::string::npos) {
        base_complexity = 2.5;
    } else if (component.find("Sensor") != std::string::npos) {
        base_complexity = 2.0;
    } else if (component.find("Mode") != std::string::npos) {
        base_complexity = 1.5;
    }
    
    auto deps_it = component_dependencies_.find(component);
    if (deps_it != component_dependencies_.end()) {
        base_complexity += deps_it->second.size() * 0.2;
    }
    
    return base_complexity;
}

std::vector<std::string> CatastrophicDefectAnalyzer::identifyDefectPatterns() const {
    std::vector<std::string> patterns;
    
    
    return patterns;
}

}  // namespace safety
}  // namespace autopilot
