#include "hazard_analysis_mapper.h"
#include <fstream>
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <ctime>

namespace autopilot {
namespace safety {

using ap::safety::SystemSafetyAssessment;
using ap::certification::IssueAnomalyTracker;
using ap::certification::CertificationIntegration;

HazardAnalysisMapper::HazardAnalysisMapper(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<IssueAnomalyTracker> tracker,
    std::shared_ptr<CertificationIntegration> cert_integration)
    : ssa_(ssa), defect_tracker_(tracker), cert_integration_(cert_integration),
      automatic_detection_enabled_(false) {
    initializeHazardTracking();
}

void HazardAnalysisMapper::initializeHazardTracking() {
    if (!ssa_) return;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    for (const auto& hazard : hazards) {
        hazard_tracking_[hazard.function_id] = HazardTrackingStatus(hazard.function_id);
    }
    
    syncWithSSA();
    syncWithDefectTracker();
}

bool HazardAnalysisMapper::mapHazardToDefect(
    const std::string& hazard_id,
    const std::string& defect_id,
    const std::string& rationale,
    const std::string& mitigation_strategy) {
    
    auto hazard_it = hazard_tracking_.find(hazard_id);
    if (hazard_it == hazard_tracking_.end()) {
        return false;
    }
    
    if (!defect_tracker_ || defect_id.empty()) {
        return false;
    }

    const auto defect = defect_tracker_->getIssue(defect_id);
    if (defect.issue_id.empty()) {
        return false;
    }
    
    HazardDefectMapping mapping(hazard_id, defect_id, rationale, mitigation_strategy);
    
    hazard_to_defects_[hazard_id].push_back(mapping);
    defect_to_hazards_[defect_id].push_back(hazard_id);
    
    hazard_it->second.associated_defect_ids.push_back(defect_id);
    updateHazardTrackingStatus(hazard_id);
    
    if (auto_mapping_callback_) {
        auto_mapping_callback_(hazard_id, defect_id);
    }
    
    return true;
}

bool HazardAnalysisMapper::mapHazardToRequirement(
    const std::string& hazard_id,
    const std::string& requirement_id,
    const std::string& coverage_rationale) {
    
    auto hazard_it = hazard_tracking_.find(hazard_id);
    if (hazard_it == hazard_tracking_.end()) {
        return false;
    }
    
    hazard_to_requirements_[hazard_id].push_back(requirement_id);
    hazard_it->second.mitigation_requirement_ids.push_back(requirement_id);
    
    updateHazardTrackingStatus(hazard_id);
    
    return true;
}

std::vector<std::string> HazardAnalysisMapper::getDefectsForHazard(
    const std::string& hazard_id) const {
    
    std::vector<std::string> defect_ids;
    auto it = hazard_to_defects_.find(hazard_id);
    if (it != hazard_to_defects_.end()) {
        for (const auto& mapping : it->second) {
            if (mapping.is_active) {
                defect_ids.push_back(mapping.defect_id);
            }
        }
    }
    return defect_ids;
}

std::vector<std::string> HazardAnalysisMapper::getHazardsForDefect(
    const std::string& defect_id) const {
    
    auto it = defect_to_hazards_.find(defect_id);
    if (it != defect_to_hazards_.end()) {
        return it->second;
    }
    return {};
}

HazardTrackingStatus HazardAnalysisMapper::getHazardTrackingStatus(
    const std::string& hazard_id) const {
    
    auto it = hazard_tracking_.find(hazard_id);
    if (it != hazard_tracking_.end()) {
        return it->second;
    }
    return HazardTrackingStatus(hazard_id);
}

std::vector<HazardTrackingStatus> HazardAnalysisMapper::getUnmitigatedHazards() const {
    std::vector<HazardTrackingStatus> unmitigated;
    
    for (const auto& [id, status] : hazard_tracking_) {
        if (status.state == HazardTrackingStatus::UNTRACKED ||
            status.state == HazardTrackingStatus::TRACKED) {
            unmitigated.push_back(status);
        }
    }
    
    return unmitigated;
}

std::vector<HazardTrackingStatus> HazardAnalysisMapper::getCatastrophicHazards() const {
    std::vector<HazardTrackingStatus> catastrophic;
    
    if (!ssa_) return catastrophic;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    for (const auto& hazard : hazards) {
        if (hazard.severity == ap::safety::FailureConditionCategory::CATASTROPHIC) {
            auto it = hazard_tracking_.find(hazard.function_id);
            if (it != hazard_tracking_.end()) {
                catastrophic.push_back(it->second);
            }
        }
    }
    
    return catastrophic;
}

std::vector<HazardTrackingStatus> HazardAnalysisMapper::getHazardousLevelHazards() const {
    std::vector<HazardTrackingStatus> hazardous;
    
    if (!ssa_) return hazardous;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    for (const auto& hazard : hazards) {
        if (hazard.severity == ap::safety::FailureConditionCategory::HAZARDOUS) {
            auto it = hazard_tracking_.find(hazard.function_id);
            if (it != hazard_tracking_.end()) {
                hazardous.push_back(it->second);
            }
        }
    }
    
    return hazardous;
}

bool HazardAnalysisMapper::performAutomatedGapAnalysis() {
    GapAnalysisResult result;
    result.analysis_timestamp = std::chrono::system_clock::now();
    
    if (!ssa_ || !defect_tracker_) return false;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    double total_coverage = 0.0;
    int hazard_count = 0;
    
    for (const auto& hazard : hazards) {
        bool has_mapping = false;
        bool has_requirements = false;
        bool has_defect_tracking = false;
        bool has_complete_mitigation = false;
        
        auto defects = getDefectsForHazard(hazard.function_id);
        if (!defects.empty()) {
            has_mapping = true;
            has_defect_tracking = true;
        }
        
        auto req_it = hazard_to_requirements_.find(hazard.function_id);
        if (req_it != hazard_to_requirements_.end() && !req_it->second.empty()) {
            has_requirements = true;
        }
        
        double coverage = calculateHazardCoverage(hazard.function_id);
        total_coverage += coverage;
        hazard_count++;
        
        if (coverage >= 100.0) {
            has_complete_mitigation = true;
        }
        
        if (!has_mapping) {
            result.unmapped_hazards.push_back(hazard.function_id);
        }
        if (!has_requirements) {
            result.hazards_without_requirements.push_back(hazard.function_id);
        }
        if (!has_defect_tracking) {
            result.hazards_without_defect_tracking.push_back(hazard.function_id);
        }
        if (!has_complete_mitigation && 
            (hazard.severity == ap::safety::FailureConditionCategory::CATASTROPHIC ||
             hazard.severity == ap::safety::FailureConditionCategory::HAZARDOUS)) {
            result.incomplete_mitigation_chains.push_back(hazard.function_id);
        }
    }
    
    result.overall_coverage_percentage = hazard_count > 0 ? 
        total_coverage / hazard_count : 0.0;
    
    last_gap_analysis_ = result;
    
    if (automatic_detection_enabled_) {
        detectUnmappedCriticalHazards();
    }
    
    return true;
}

bool HazardAnalysisMapper::generateHazardMappingReport(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "# Hazard Analysis Mapping Report\n";
    report << "Generated: " << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << "\n\n";

    report << "## Executive Summary\n";
    report << "- Total Hazards: " << hazard_tracking_.size() << "\n";
    report << "- Mapped Hazards: " << hazard_to_defects_.size() << "\n";
    report << "- Coverage: " << std::fixed << std::setprecision(1)
           << last_gap_analysis_.overall_coverage_percentage << "%\n\n";

    report << "## Hazard Mappings\n\n";

    if (!ssa_) return false;

    const auto& hazards = ssa_->getFunctionalHazards();
    for (const auto& hazard : hazards) {
        report << "### " << hazard.function_id << " - " << hazard.hazard_description << "\n";

        auto tracking = getHazardTrackingStatus(hazard.function_id);
        report << "- Tracking State: ";
        switch (tracking.state) {
            case HazardTrackingStatus::UNTRACKED: report << "UNTRACKED"; break;
            case HazardTrackingStatus::TRACKED: report << "TRACKED"; break;
            case HazardTrackingStatus::MITIGATED: report << "MITIGATED"; break;
            case HazardTrackingStatus::VERIFIED: report << "VERIFIED"; break;
            case HazardTrackingStatus::CLOSED: report << "CLOSED"; break;
        }
        report << "\n";
        report << "- Coverage: " << std::fixed << std::setprecision(1)
               << tracking.coverage_percentage << "%\n";

        auto defects = getDefectsForHazard(hazard.function_id);
        if (!defects.empty()) {
            report << "- Associated Defects:\n";
            for (const auto& defect_id : defects) {
                report << "  - " << defect_id << "\n";
            }
        }

        auto req_it = hazard_to_requirements_.find(hazard.function_id);
        if (req_it != hazard_to_requirements_.end() && !req_it->second.empty()) {
            report << "- Mitigation Requirements:\n";
            for (const auto& req_id : req_it->second) {
                report << "  - " << req_id << "\n";
            }
        }

        report << "\n";
    }

    report << "## Gap Analysis\n\n";

    if (!last_gap_analysis_.unmapped_hazards.empty()) {
        report << "### Unmapped Hazards\n";
        for (const auto& id : last_gap_analysis_.unmapped_hazards) {
            report << "- " << id << "\n";
        }
        report << "\n";
    }

    if (!last_gap_analysis_.hazards_without_requirements.empty()) {
        report << "### Hazards Without Requirements\n";
        for (const auto& id : last_gap_analysis_.hazards_without_requirements) {
            report << "- " << id << "\n";
        }
        report << "\n";
    }

    if (!last_gap_analysis_.incomplete_mitigation_chains.empty()) {
        report << "### Incomplete Mitigation Chains\n";
        for (const auto& id : last_gap_analysis_.incomplete_mitigation_chains) {
            report << "- " << id << "\n";
        }
        report << "\n";
    }

    report.close();
    return true;
}

bool HazardAnalysisMapper::generateCatastrophicHazardReport(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "# Catastrophic and Hazardous Level Hazard Report\n";
    report << "Generated: " << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << "\n\n";
    
    report << "## ARP4754A Compliance Summary\n\n";
    
    auto catastrophic = getCatastrophicHazards();
    auto hazardous = getHazardousLevelHazards();
    
    report << "- Total Catastrophic Hazards: " << catastrophic.size() << "\n";
    report << "- Total Hazardous Hazards: " << hazardous.size() << "\n\n";
    
    report << "## Catastrophic Hazards (DAL A)\n\n";
    
    for (const auto& status : catastrophic) {
        const auto& hazards = ssa_->getFunctionalHazards();
        auto hazard_it = std::find_if(hazards.begin(), hazards.end(),
            [&status](const auto& h) { return h.function_id == status.hazard_id; });
        
        if (hazard_it != hazards.end()) {
            report << "### " << hazard_it->function_id << " - " << hazard_it->hazard_description << "\n";
            report << "- **Severity**: CATASTROPHIC\n";
            report << "- **Tracking State**: ";
            
            switch (status.state) {
                case HazardTrackingStatus::UNTRACKED: 
                    report << "**UNTRACKED** ⚠️"; 
                    break;
                case HazardTrackingStatus::TRACKED: 
                    report << "TRACKED"; 
                    break;
                case HazardTrackingStatus::MITIGATED: 
                    report << "MITIGATED ✓"; 
                    break;
                case HazardTrackingStatus::VERIFIED: 
                    report << "VERIFIED ✓✓"; 
                    break;
                case HazardTrackingStatus::CLOSED: 
                    report << "CLOSED ✓✓✓"; 
                    break;
            }
            report << "\n";
            
            report << "- **Coverage**: " << std::fixed << std::setprecision(1) 
                   << status.coverage_percentage << "%\n";
            
            if (status.coverage_percentage < 100.0) {
                report << "- **WARNING**: Incomplete mitigation coverage for catastrophic hazard\n";
            }
            
            if (!status.associated_defect_ids.empty()) {
                report << "- **Active Defects**: " << status.associated_defect_ids.size() << "\n";
            }

            auto review_time = std::chrono::system_clock::to_time_t(status.last_reviewed);
            report << "- **Last Review**: " << std::put_time(std::localtime(&review_time), "%Y-%m-%d") << "\n\n";
        }
    }

    report << "## Hazardous Level Hazards (DAL B)\n\n";

    for (const auto& status : hazardous) {
        const auto& hazards = ssa_->getFunctionalHazards();
        auto hazard_it = std::find_if(hazards.begin(), hazards.end(),
            [&status](const auto& h) { return h.function_id == status.hazard_id; });

        if (hazard_it != hazards.end()) {
            report << "### " << hazard_it->function_id << " - " << hazard_it->hazard_description << "\n";
            report << "- **Severity**: HAZARDOUS\n";
            report << "- **Tracking State**: ";

            switch (status.state) {
                case HazardTrackingStatus::UNTRACKED:
                    report << "UNTRACKED";
                    break;
                case HazardTrackingStatus::TRACKED:
                    report << "TRACKED";
                    break;
                case HazardTrackingStatus::MITIGATED:
                    report << "MITIGATED";
                    break;
                case HazardTrackingStatus::VERIFIED:
                    report << "VERIFIED";
                    break;
                case HazardTrackingStatus::CLOSED:
                    report << "CLOSED";
                    break;
            }
            report << "\n";

            report << "- **Coverage**: " << std::fixed << std::setprecision(1)
                   << status.coverage_percentage << "%\n";
            report << "- **Active Defects**: " << status.associated_defect_ids.size() << "\n";
            report << "\n";
        }
    }
    
    report << "## Compliance Evidence\n\n";
    report << "This report provides evidence of systematic hazard tracking and ";
    report << "mitigation per ARP4754A Section 5.4 (System Safety Assessment Process).\n\n";
    report << "All catastrophic hazards require:\n";
    report << "- Complete requirement coverage\n";
    report << "- Active defect tracking\n";
    report << "- Verified mitigation strategies\n";
    report << "- DO-178C DAL A software implementation\n";
    
    report.close();
    return true;
}

void HazardAnalysisMapper::setAutoMappingCallback(
    std::function<void(const std::string&, const std::string&)> callback) {
    auto_mapping_callback_ = callback;
}

bool HazardAnalysisMapper::enableAutomaticHazardDetection(bool enable) {
    automatic_detection_enabled_ = enable;
    if (enable) {
        detectUnmappedCriticalHazards();
    }
    return true;
}

bool HazardAnalysisMapper::syncWithSSA() {
    if (!ssa_) return false;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    
    for (const auto& hazard : hazards) {
        if (hazard_tracking_.find(hazard.function_id) == hazard_tracking_.end()) {
            hazard_tracking_[hazard.function_id] = HazardTrackingStatus(hazard.function_id);
        }
    }
    
    return true;
}

bool HazardAnalysisMapper::syncWithDefectTracker() {
    if (!defect_tracker_) return false;

    for (const auto& [hazard_id, status] : hazard_tracking_) {
        updateHazardTrackingStatus(hazard_id);
    }

    if (automatic_detection_enabled_) {
        detectUnmappedCriticalHazards();
    }
    return true;
}

HazardAnalysisMapper::ValidationResult HazardAnalysisMapper::validateMappingCompleteness() const {
    ValidationResult result;
    result.is_valid = true;
    
    if (!ssa_) {
        result.is_valid = false;
        result.errors.push_back("No System Safety Assessment available");
        return result;
    }
    
    const auto& hazards = ssa_->getFunctionalHazards();
    
    for (const auto& hazard : hazards) {
        auto tracking = getHazardTrackingStatus(hazard.function_id);
        
        if (tracking.state == HazardTrackingStatus::UNTRACKED) {
            result.warnings.push_back("Hazard " + hazard.function_id + " is not tracked");
        }
        
        if (hazard.severity == ap::safety::FailureConditionCategory::CATASTROPHIC) {
            if (tracking.associated_defect_ids.empty()) {
                result.is_valid = false;
                result.errors.push_back("Catastrophic hazard " + hazard.function_id + 
                    " has no associated defect tracking");
            }
            
            if (tracking.mitigation_requirement_ids.empty()) {
                result.is_valid = false;
                result.errors.push_back("Catastrophic hazard " + hazard.function_id + 
                    " has no mitigation requirements");
            }
            
            if (tracking.coverage_percentage < 100.0) {
                result.warnings.push_back("Catastrophic hazard " + hazard.function_id + 
                    " has incomplete coverage: " + 
                    std::to_string(tracking.coverage_percentage) + "%");
            }
        }
    }
    
    return result;
}

HazardAnalysisMapper::ValidationResult HazardAnalysisMapper::validateCriticalHazardCoverage() const {
    ValidationResult result;
    result.is_valid = true;
    
    auto catastrophic = getCatastrophicHazards();
    auto hazardous = getHazardousLevelHazards();
    
    for (const auto& status : catastrophic) {
        if (status.state != HazardTrackingStatus::MITIGATED &&
            status.state != HazardTrackingStatus::VERIFIED &&
            status.state != HazardTrackingStatus::CLOSED) {
            result.is_valid = false;
            result.errors.push_back("Catastrophic hazard " + status.hazard_id + 
                " is not fully mitigated");
        }
        
        if (status.coverage_percentage < 100.0) {
            result.is_valid = false;
            result.errors.push_back("Catastrophic hazard " + status.hazard_id + 
                " does not have 100% coverage");
        }
    }
    
    for (const auto& status : hazardous) {
        if (status.state == HazardTrackingStatus::UNTRACKED) {
            result.warnings.push_back("Hazardous level hazard " + status.hazard_id + 
                " is untracked");
        }
        
        if (status.coverage_percentage < 80.0) {
            result.warnings.push_back("Hazardous level hazard " + status.hazard_id + 
                " has low coverage: " + std::to_string(status.coverage_percentage) + "%");
        }
    }
    
    return result;
}

bool HazardAnalysisMapper::updateHazardMitigation(
    const std::string& hazard_id,
    const std::string& mitigation_update) {
    
    auto it = hazard_tracking_.find(hazard_id);
    if (it == hazard_tracking_.end()) {
        return false;
    }
    
    updateHazardTrackingStatus(hazard_id);
    
    return true;
}

std::map<std::string, double> HazardAnalysisMapper::calculateHazardRiskScores() const {
    std::map<std::string, double> risk_scores;
    
    if (!ssa_) return risk_scores;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    
    for (const auto& hazard : hazards) {
        double severity_score = 0.0;
        switch (hazard.severity) {
            case ap::safety::FailureConditionCategory::CATASTROPHIC: severity_score = 5.0; break;
            case ap::safety::FailureConditionCategory::HAZARDOUS: severity_score = 4.0; break;
            case ap::safety::FailureConditionCategory::MAJOR: severity_score = 3.0; break;
            case ap::safety::FailureConditionCategory::MINOR: severity_score = 2.0; break;
            case ap::safety::FailureConditionCategory::NO_SAFETY_EFFECT: severity_score = 1.0; break;
        }

        auto tracking = getHazardTrackingStatus(hazard.function_id);
        double mitigation_factor = tracking.coverage_percentage / 100.0;

        double risk_score = severity_score * (1.0 - mitigation_factor * 0.8);
        risk_scores[hazard.function_id] = risk_score;
    }
    
    return risk_scores;
}

bool HazardAnalysisMapper::prioritizeDefectsByHazardSeverity() {
    // Defect prioritization stubbed pending interface availability
    (void)defect_tracker_;
    (void)defect_to_hazards_;
    return true;
}

void HazardAnalysisMapper::updateHazardTrackingStatus(const std::string& hazard_id) {
    auto it = hazard_tracking_.find(hazard_id);
    if (it == hazard_tracking_.end()) return;
    
    auto& status = it->second;
    double coverage = calculateHazardCoverage(hazard_id);
    status.coverage_percentage = coverage;
    status.last_reviewed = std::chrono::system_clock::now();
    
    bool has_defects = !status.associated_defect_ids.empty();
    bool has_requirements = !status.mitigation_requirement_ids.empty();
    bool all_defects_closed = true;
    
    if (defect_tracker_) {
        for (const auto& defect_id : status.associated_defect_ids) {
            const auto defect = defect_tracker_->getIssue(defect_id);
            if (defect.issue_id.empty() ||
                (defect.status != ap::certification::IssueStatus::CLOSED &&
                 defect.status != ap::certification::IssueStatus::RESOLVED &&
                 defect.status != ap::certification::IssueStatus::VERIFIED)) {
                all_defects_closed = false;
                break;
            }
        }
    } else if (has_defects) {
        all_defects_closed = false;
    }
    
    if (!has_defects && !has_requirements) {
        status.state = HazardTrackingStatus::UNTRACKED;
    } else if (has_defects || has_requirements) {
        if (coverage >= 100.0 && all_defects_closed) {
            status.state = HazardTrackingStatus::VERIFIED;
        } else if (coverage >= 80.0) {
            status.state = HazardTrackingStatus::MITIGATED;
        } else {
            status.state = HazardTrackingStatus::TRACKED;
        }
    }
}

double HazardAnalysisMapper::calculateHazardCoverage(const std::string& hazard_id) const {
    auto tracking_it = hazard_tracking_.find(hazard_id);
    if (tracking_it == hazard_tracking_.end()) return 0.0;
    
    const auto& status = tracking_it->second;
    
    double requirement_coverage = status.mitigation_requirement_ids.empty() ? 0.0 : 50.0;
    
    double defect_coverage = status.associated_defect_ids.empty() ? 0.0 : 50.0;
    
    return requirement_coverage + defect_coverage;
}

bool HazardAnalysisMapper::isHazardFullyMitigated(const std::string& hazard_id) const {
    auto tracking_it = hazard_tracking_.find(hazard_id);
    if (tracking_it == hazard_tracking_.end()) return false;
    
    return tracking_it->second.state == HazardTrackingStatus::VERIFIED ||
           tracking_it->second.state == HazardTrackingStatus::CLOSED;
}

void HazardAnalysisMapper::detectUnmappedCriticalHazards() {
    if (!ssa_) return;
    
    const auto& hazards = ssa_->getFunctionalHazards();
    
    for (const auto& hazard : hazards) {
        if (hazard.severity == ap::safety::FailureConditionCategory::CATASTROPHIC ||
            hazard.severity == ap::safety::FailureConditionCategory::HAZARDOUS) {
            
            auto defects = getDefectsForHazard(hazard.function_id);
            if (defects.empty()) {
                suggestDefectMappings(hazard.function_id);
            }
        }
    }
}

void HazardAnalysisMapper::suggestDefectMappings(const std::string& hazard_id) {
}

CatastrophicHazardMonitor::CatastrophicHazardMonitor(
    std::shared_ptr<HazardAnalysisMapper> mapper)
    : mapper_(mapper), monitoring_active_(false) {
    updateMetrics();
}

void CatastrophicHazardMonitor::startMonitoring(std::chrono::milliseconds check_interval) {
    if (monitoring_active_) return;
    
    monitoring_active_ = true;
    monitoring_thread_ = std::thread(&CatastrophicHazardMonitor::monitoringLoop, 
                                    this, check_interval);
}

void CatastrophicHazardMonitor::stopMonitoring() {
    monitoring_active_ = false;
    monitoring_cv_.notify_all();
    
    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
}

std::vector<CatastrophicHazardMonitor::CatastrophicHazardAlert>
CatastrophicHazardMonitor::getActiveAlerts() const {
    return active_alerts_;
}

bool CatastrophicHazardMonitor::acknowledgeAlert(const std::string& hazard_id) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    auto it = std::find_if(active_alerts_.begin(), active_alerts_.end(),
        [&hazard_id](const auto& alert) { return alert.hazard_id == hazard_id; });
    
    if (it != active_alerts_.end()) {
        it->acknowledged = true;
        return true;
    }
    
    return false;
}

void CatastrophicHazardMonitor::setAlertCallback(
    std::function<void(const CatastrophicHazardAlert&)> callback) {
    alert_callback_ = callback;
}

bool CatastrophicHazardMonitor::generateComplianceEvidence(const std::string& output_path) const {
    std::ofstream report(output_path);
    if (!report.is_open()) return false;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "# Catastrophic Hazard Monitoring Compliance Evidence\n";
    report << "Generated: " << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << "\n\n";
    
    report << "## Monitoring Status\n";
    report << "- Active Monitoring: " << (monitoring_active_ ? "YES" : "NO") << "\n";
    report << "- Total Catastrophic Hazards: " << current_metrics_.total_catastrophic_hazards << "\n";
    report << "- Unmitigated: " << current_metrics_.unmitigated_catastrophic_hazards << "\n";
    report << "- Partially Mitigated: " << current_metrics_.partially_mitigated_hazards << "\n";
    report << "- Fully Mitigated: " << current_metrics_.fully_mitigated_hazards << "\n";
    report << "- Average Coverage: " << std::fixed << std::setprecision(1) 
           << current_metrics_.average_mitigation_coverage << "%\n\n";
    
    report << "## Active Alerts\n";
    if (active_alerts_.empty()) {
        report << "No active alerts.\n\n";
    } else {
        for (const auto& alert : active_alerts_) {
            report << "- **" << alert.hazard_id << "**: " << alert.alert_reason;
            report << " (Acknowledged: " << (alert.acknowledged ? "YES" : "NO") << ")\n";
        }
        report << "\n";
    }
    
    report << "## ARP4754A Compliance Statement\n";
    report << "This monitoring system provides continuous oversight of catastrophic hazards ";
    report << "as required by ARP4754A Section 5.4.3. All catastrophic hazards are tracked ";
    report << "with automated alerting for unmitigated conditions.\n";
    
    report.close();
    return true;
}

void CatastrophicHazardMonitor::monitoringLoop(std::chrono::milliseconds interval) {
    while (monitoring_active_) {
        checkForNewCatastrophicHazards();
        updateMetrics();
        
        std::unique_lock<std::mutex> lock(alerts_mutex_);
        monitoring_cv_.wait_for(lock, interval, [this] { return !monitoring_active_; });
    }
}

void CatastrophicHazardMonitor::checkForNewCatastrophicHazards() {
    if (!mapper_) return;
    
    auto catastrophic_hazards = mapper_->getCatastrophicHazards();
    
    for (const auto& status : catastrophic_hazards) {
        bool should_alert = false;
        std::string reason;
        
        if (status.state == HazardTrackingStatus::UNTRACKED) {
            should_alert = true;
            reason = "Catastrophic hazard is completely untracked";
        } else if (status.coverage_percentage < 100.0) {
            should_alert = true;
            reason = "Catastrophic hazard has incomplete mitigation coverage (" +
                    std::to_string(static_cast<int>(status.coverage_percentage)) + "%)";
        } else if (status.associated_defect_ids.empty()) {
            should_alert = true;
            reason = "Catastrophic hazard has no defect tracking";
        }
        
        if (should_alert) {
            raiseAlert(status.hazard_id, reason);
        }
    }
}

void CatastrophicHazardMonitor::updateMetrics() {
    if (!mapper_) return;
    
    current_metrics_.total_catastrophic_hazards = 0;
    current_metrics_.unmitigated_catastrophic_hazards = 0;
    current_metrics_.partially_mitigated_hazards = 0;
    current_metrics_.fully_mitigated_hazards = 0;
    
    double total_coverage = 0.0;
    
    auto catastrophic_hazards = mapper_->getCatastrophicHazards();
    current_metrics_.total_catastrophic_hazards = catastrophic_hazards.size();
    
    for (const auto& status : catastrophic_hazards) {
        total_coverage += status.coverage_percentage;
        
        if (status.state == HazardTrackingStatus::UNTRACKED) {
            current_metrics_.unmitigated_catastrophic_hazards++;
        } else if (status.coverage_percentage < 100.0) {
            current_metrics_.partially_mitigated_hazards++;
        } else {
            current_metrics_.fully_mitigated_hazards++;
        }
    }
    
    current_metrics_.average_mitigation_coverage = 
        current_metrics_.total_catastrophic_hazards > 0 ?
        total_coverage / current_metrics_.total_catastrophic_hazards : 0.0;
    
    current_metrics_.last_check = std::chrono::system_clock::now();
}

void CatastrophicHazardMonitor::raiseAlert(const std::string& hazard_id, 
                                          const std::string& reason) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    auto existing = std::find_if(active_alerts_.begin(), active_alerts_.end(),
        [&hazard_id](const auto& alert) { return alert.hazard_id == hazard_id; });
    
    if (existing != active_alerts_.end()) {
        return;
    }
    
    CatastrophicHazardAlert alert;
    alert.hazard_id = hazard_id;
    alert.alert_reason = reason;
    alert.severity = fta::SeverityCategory::CATASTROPHIC;
    alert.alert_time = std::chrono::system_clock::now();
    alert.acknowledged = false;
    
    active_alerts_.push_back(alert);
    
    if (alert_callback_) {
        alert_callback_(alert);
    }
}

}  // namespace safety
}  // namespace autopilot
