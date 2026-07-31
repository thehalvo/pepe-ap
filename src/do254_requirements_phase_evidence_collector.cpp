#include "do254_requirements_phase_evidence_collector.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <filesystem>
#include <random>
#include <openssl/sha.h>

namespace ap {
namespace hardware {
namespace evidence {

namespace fs = std::filesystem;

RequirementsPhaseEvidenceCollector::RequirementsPhaseEvidenceCollector()
    : initialized_(false) {
}

RequirementsPhaseEvidenceCollector::~RequirementsPhaseEvidenceCollector() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode RequirementsPhaseEvidenceCollector::initialize(
    const RequirementsPhaseCollectorConfig& config,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Initialize requirements phase evidence collector");

    config_ = config;
    evidence_aggregator_ = evidence_aggregator;

    if (!config_.output_directory.empty()) {
        createDirectory(config_.output_directory);
        createDirectory(config_.output_directory + "/" + config_.evidence_archive_directory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Requirements phase evidence collector initialized");

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::shutdown() {
    initialized_ = false;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Requirements phase evidence collector shutdown");

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::registerPHACDocument(
    const PHACDocumentRecord& phac) {

    AP_REQUIREMENT_TRACE("CR-HW-01", "Register PHAC document for DO-254 compliance");

    std::lock_guard<std::mutex> lock(data_mutex_);

    phac_documents_[phac.document_id] = phac;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered PHAC document: " + phac.document_id);

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::updatePHACStatus(
    const std::string& document_id,
    bool approved,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = phac_documents_.find(document_id);
    if (it == phac_documents_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.approved = approved;
    it->second.approver = approver;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.status = approved ? "APPROVED" : "REJECTED";

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated PHAC status: " + document_id + " to " +
                (approved ? "APPROVED" : "REJECTED"));

    return StatusCode::OK;
}

std::optional<PHACDocumentRecord> RequirementsPhaseEvidenceCollector::getPHACDocument(
    const std::string& document_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = phac_documents_.find(document_id);
    if (it != phac_documents_.end()) {
        return it->second;
    }
    return std::nullopt;
}

EvidenceFileRecord RequirementsPhaseEvidenceCollector::collectPHACEvidence(
    const std::string& document_id,
    const std::string& file_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-01", "Collect PHAC document as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            file_path,
            DO254EvidenceCategory::HARDWARE_REQUIREMENTS,
            "PHAC Document: " + document_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-01");
        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-02");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = file_path;
        record.original_filename = fs::path(file_path).filename().string();
        record.file_hash = calculateFileHash(file_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "PHAC Document: " + document_id;
        record.category = DO254EvidenceCategory::HARDWARE_REQUIREMENTS;
        record.linked_requirements.push_back("CR-HW-01");
        record.linked_requirements.push_back("CR-HW-02");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = phac_documents_.find(document_id);
        if (it != phac_documents_.end()) {
            it->second.file_path = file_path;
            it->second.file_hash = record.file_hash;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected PHAC evidence: " + record.file_id);

    return record;
}

StatusCode RequirementsPhaseEvidenceCollector::registerHRDDocument(
    const HRDDocumentRecord& hrd) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Register HRD document with requirements traceability");

    std::lock_guard<std::mutex> lock(data_mutex_);

    hrd_documents_[hrd.document_id] = hrd;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered HRD document: " + hrd.document_id +
                " with " + std::to_string(hrd.total_requirements) + " requirements");

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::updateHRDStatus(
    const std::string& document_id,
    bool approved,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hrd_documents_.find(document_id);
    if (it == hrd_documents_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.approved = approved;
    it->second.approver = approver;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.status = approved ? "APPROVED" : "REJECTED";

    return StatusCode::OK;
}

std::optional<HRDDocumentRecord> RequirementsPhaseEvidenceCollector::getHRDDocument(
    const std::string& document_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hrd_documents_.find(document_id);
    if (it != hrd_documents_.end()) {
        return it->second;
    }
    return std::nullopt;
}

EvidenceFileRecord RequirementsPhaseEvidenceCollector::collectHRDEvidence(
    const std::string& document_id,
    const std::string& file_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Collect HRD document as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            file_path,
            DO254EvidenceCategory::HARDWARE_REQUIREMENTS,
            "HRD Document: " + document_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-02");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = file_path;
        record.original_filename = fs::path(file_path).filename().string();
        record.file_hash = calculateFileHash(file_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "HRD Document: " + document_id;
        record.category = DO254EvidenceCategory::HARDWARE_REQUIREMENTS;
        record.linked_requirements.push_back("CR-HW-02");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = hrd_documents_.find(document_id);
        if (it != hrd_documents_.end()) {
            it->second.file_path = file_path;
            it->second.file_hash = record.file_hash;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected HRD evidence: " + record.file_id);

    return record;
}

StatusCode RequirementsPhaseEvidenceCollector::registerHardwareRequirement(
    const HardwareRequirementRecord& requirement) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Register hardware requirement with system traceability");

    std::lock_guard<std::mutex> lock(data_mutex_);

    hardware_requirements_[requirement.requirement_id] = requirement;

    if (!requirement.source_system_requirement_id.empty()) {
        component_requirements_[requirement.source_system_requirement_id].push_back(
            requirement.requirement_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered hardware requirement: " + requirement.requirement_id +
                " traced to: " + requirement.source_system_requirement_id);

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::updateRequirementValidation(
    const std::string& requirement_id,
    RequirementValidationStatus status,
    const std::string& evidence_id,
    const std::string& validated_by) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hardware_requirements_.find(requirement_id);
    if (it == hardware_requirements_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.validation_status = status;
    it->second.validation_evidence_id = evidence_id;
    it->second.validation_date = std::chrono::system_clock::now();
    it->second.validated_by = validated_by;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated requirement validation: " + requirement_id +
                " to " + validationStatusToString(status));

    return StatusCode::OK;
}

std::optional<HardwareRequirementRecord> RequirementsPhaseEvidenceCollector::getHardwareRequirement(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hardware_requirements_.find(requirement_id);
    if (it != hardware_requirements_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HardwareRequirementRecord> RequirementsPhaseEvidenceCollector::getRequirementsForComponent(
    const std::string& component_id) const {

    std::vector<HardwareRequirementRecord> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, req] : hardware_requirements_) {
        results.push_back(req);
    }

    return results;
}

std::vector<std::string> RequirementsPhaseEvidenceCollector::getDerivedRequirementsRequiringAssessment() const {
    std::vector<std::string> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, req] : hardware_requirements_) {
        if (req.is_derived && req.safety_impact_assessment.empty()) {
            results.push_back(id);
        }
    }

    return results;
}

StatusCode RequirementsPhaseEvidenceCollector::registerTraceabilityLink(
    const SystemToHardwareTraceabilityLink& link) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Register system to hardware traceability link");

    std::lock_guard<std::mutex> lock(data_mutex_);

    traceability_links_[link.link_id] = link;
    requirement_to_links_[link.hardware_requirement_id].push_back(link.link_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered traceability link: " + link.system_requirement_id +
                " -> " + link.hardware_requirement_id);

    return StatusCode::OK;
}

bool RequirementsPhaseEvidenceCollector::verifyBidirectionalTraceability(
    const std::string& hardware_requirement_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto links_it = requirement_to_links_.find(hardware_requirement_id);
    if (links_it == requirement_to_links_.end() || links_it->second.empty()) {
        return false;
    }

    for (const auto& link_id : links_it->second) {
        auto link_it = traceability_links_.find(link_id);
        if (link_it != traceability_links_.end()) {
            if (link_it->second.bidirectional_verified) {
                return true;
            }
        }
    }

    return false;
}

std::vector<SystemToHardwareTraceabilityLink> RequirementsPhaseEvidenceCollector::getTraceabilityLinksForRequirement(
    const std::string& hardware_requirement_id) const {

    std::vector<SystemToHardwareTraceabilityLink> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto links_it = requirement_to_links_.find(hardware_requirement_id);
    if (links_it != requirement_to_links_.end()) {
        for (const auto& link_id : links_it->second) {
            auto link_it = traceability_links_.find(link_id);
            if (link_it != traceability_links_.end()) {
                results.push_back(link_it->second);
            }
        }
    }

    return results;
}

std::vector<std::string> RequirementsPhaseEvidenceCollector::getUntraceableRequirements() const {
    std::vector<std::string> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, req] : hardware_requirements_) {
        if (!req.is_derived) {
            auto links_it = requirement_to_links_.find(id);
            if (links_it == requirement_to_links_.end() || links_it->second.empty()) {
                results.push_back(id);
            }
        }
    }

    return results;
}

double RequirementsPhaseEvidenceCollector::calculateTraceabilityCoverage(
    const std::string& component_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    int total_non_derived = 0;
    int traced = 0;

    for (const auto& [id, req] : hardware_requirements_) {
        if (!req.is_derived) {
            total_non_derived++;
            auto links_it = requirement_to_links_.find(id);
            if (links_it != requirement_to_links_.end() && !links_it->second.empty()) {
                traced++;
            }
        }
    }

    if (total_non_derived == 0) {
        return 100.0;
    }

    return (static_cast<double>(traced) / total_non_derived) * 100.0;
}

StatusCode RequirementsPhaseEvidenceCollector::recordRequirementsReview(
    const RequirementsReviewRecord& review) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Record requirements review for verification compliance");

    std::lock_guard<std::mutex> lock(data_mutex_);

    review_records_[review.review_id] = review;
    document_reviews_[review.document_id].push_back(review.review_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded requirements review: " + review.review_id +
                " with " + std::to_string(review.total_findings) + " findings");

    return StatusCode::OK;
}

StatusCode RequirementsPhaseEvidenceCollector::updateReviewActionItem(
    const std::string& review_id,
    const std::string& action_id,
    const std::string& status) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto review_it = review_records_.find(review_id);
    if (review_it == review_records_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (auto& action : review_it->second.action_items) {
        if (action.action_id == action_id) {
            action.status = status;
            return StatusCode::OK;
        }
    }

    return StatusCode::ERROR_NOT_FOUND;
}

std::vector<RequirementsReviewRecord> RequirementsPhaseEvidenceCollector::getReviewsForDocument(
    const std::string& document_id) const {

    std::vector<RequirementsReviewRecord> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto doc_it = document_reviews_.find(document_id);
    if (doc_it != document_reviews_.end()) {
        for (const auto& review_id : doc_it->second) {
            auto review_it = review_records_.find(review_id);
            if (review_it != review_records_.end()) {
                results.push_back(review_it->second);
            }
        }
    }

    return results;
}

std::vector<RequirementsReviewRecord::ActionItem> RequirementsPhaseEvidenceCollector::getOpenActionItems(
    const std::string& component_id) const {

    std::vector<RequirementsReviewRecord::ActionItem> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, review] : review_records_) {
        for (const auto& action : review.action_items) {
            if (action.status != "CLOSED" && action.status != "COMPLETED") {
                results.push_back(action);
            }
        }
    }

    return results;
}

RequirementsPhaseEvidenceSummary RequirementsPhaseEvidenceCollector::generateEvidenceSummary(
    const std::string& component_id) {

    AP_REQUIREMENT_TRACE("CR-DEL-01", "Generate requirements phase evidence summary");

    RequirementsPhaseEvidenceSummary summary;
    summary.component_id = component_id;
    summary.last_update = std::chrono::system_clock::now();

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, phac] : phac_documents_) {
        if (phac.approved) {
            summary.phac_approved = true;
            summary.phac_document_id = id;
            summary.phac_version = phac.version;
            summary.dal_level = phac.assigned_dal;
            break;
        }
    }

    for (const auto& [id, hrd] : hrd_documents_) {
        if (hrd.component_id == component_id || component_id.empty()) {
            if (hrd.approved) {
                summary.hrd_approved = true;
                summary.hrd_document_id = id;
                summary.hrd_version = hrd.version;
            }
        }
    }

    int validated = 0;
    int derived = 0;
    int safety_critical = 0;

    for (const auto& [id, req] : hardware_requirements_) {
        summary.total_requirements++;
        if (req.validation_status == RequirementValidationStatus::VALIDATED) {
            validated++;
        }
        if (req.is_derived) {
            derived++;
        }
        if (req.requirement_type == HardwareRequirementType::SAFETY) {
            safety_critical++;
        }
    }

    summary.validated_requirements = validated;
    summary.derived_requirements = derived;
    summary.safety_critical_requirements = safety_critical;

    int verified_links = 0;
    for (const auto& [id, link] : traceability_links_) {
        summary.total_traceability_links++;
        if (link.bidirectional_verified) {
            verified_links++;
        }
    }
    summary.verified_traceability_links = verified_links;

    if (summary.total_requirements > 0) {
        int traced = summary.total_requirements - static_cast<int>(getUntraceableRequirements().size());
        summary.traceability_coverage_percent =
            (static_cast<double>(traced) / (summary.total_requirements - derived)) * 100.0;
    }

    for (const auto& req_id : getUntraceableRequirements()) {
        summary.untraceable_requirements.push_back(req_id);
    }

    int open_findings = 0;
    int open_actions = 0;
    for (const auto& [id, review] : review_records_) {
        summary.reviews_completed++;
        open_findings += review.critical_findings + review.major_findings;
        for (const auto& action : review.action_items) {
            if (action.status != "CLOSED" && action.status != "COMPLETED") {
                open_actions++;
            }
        }
    }
    summary.open_findings = open_findings;
    summary.open_action_items = open_actions;

    summary.total_evidence_files = static_cast<int>(collected_evidence_ids_.size());

    auto gaps = validateDALCompliance(component_id, summary.dal_level);
    summary.compliance_gaps = gaps;
    summary.meets_dal_requirements = gaps.empty();

    summary.phase_complete = summary.phac_approved &&
                             summary.hrd_approved &&
                             summary.meets_dal_requirements &&
                             summary.open_findings == 0 &&
                             summary.open_action_items == 0;

    return summary;
}

StatusCode RequirementsPhaseEvidenceCollector::generateTraceabilityMatrix(
    const std::string& component_id,
    const std::string& output_path) {

    AP_REQUIREMENT_TRACE("CR-HW-02", "Generate system to hardware traceability matrix");

    std::string content = generateTraceabilityMatrixHTML(component_id);
    return writeToFile(content, output_path);
}

StatusCode RequirementsPhaseEvidenceCollector::generateHTMLReport(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateHTMLReportContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode RequirementsPhaseEvidenceCollector::generateJSONSummary(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateJSONContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode RequirementsPhaseEvidenceCollector::exportRequirementsPhaseEvidence(
    const std::string& component_id,
    const std::string& output_directory) {

    createDirectory(output_directory);
    createDirectory(output_directory + "/documents");
    createDirectory(output_directory + "/reports");

    generateHTMLReport(component_id, output_directory + "/reports/requirements_phase_report.html");
    generateJSONSummary(component_id, output_directory + "/reports/requirements_phase_summary.json");
    generateTraceabilityMatrix(component_id, output_directory + "/reports/traceability_matrix.html");

    std::ofstream manifest(output_directory + "/MANIFEST.txt");
    manifest << "DO-254 Requirements Phase Evidence Package\n";
    manifest << "==========================================\n\n";
    manifest << "Component ID: " << component_id << "\n";
    manifest << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    manifest << "Contents:\n";
    manifest << "  - PHAC Documents\n";
    manifest << "  - HRD Documents\n";
    manifest << "  - Requirements Traceability Matrix\n";
    manifest << "  - Requirements Review Records\n";
    manifest.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Exported requirements phase evidence to: " + output_directory);

    return StatusCode::OK;
}

std::vector<std::string> RequirementsPhaseEvidenceCollector::validateDALCompliance(
    const std::string& component_id,
    HardwareDAL dal) {

    std::vector<std::string> gaps;

    std::lock_guard<std::mutex> lock(data_mutex_);

    bool phac_found = false;
    for (const auto& [id, phac] : phac_documents_) {
        if (phac.approved) {
            phac_found = true;
            if (!validatePHACCompleteness(phac, dal)) {
                gaps.push_back("PHAC document incomplete for DAL " + dalToString(dal));
            }
        }
    }
    if (!phac_found) {
        gaps.push_back("No approved PHAC document found");
    }

    bool hrd_found = false;
    for (const auto& [id, hrd] : hrd_documents_) {
        if (hrd.component_id == component_id || component_id.empty()) {
            if (hrd.approved) {
                hrd_found = true;
                if (!validateHRDCompleteness(hrd, dal)) {
                    gaps.push_back("HRD document incomplete for DAL " + dalToString(dal));
                }
            }
        }
    }
    if (!hrd_found) {
        gaps.push_back("No approved HRD document found");
    }

    if (config_.require_bidirectional_traceability) {
        for (const auto& [id, req] : hardware_requirements_) {
            if (!req.is_derived) {
                auto links = requirement_to_links_.find(id);
                if (links == requirement_to_links_.end() || links->second.empty()) {
                    gaps.push_back("Requirement " + id + " missing system traceability");
                }
            }
        }
    }

    if (config_.require_derived_requirement_rationale) {
        for (const auto& [id, req] : hardware_requirements_) {
            if (req.is_derived && req.derivation_rationale.empty()) {
                gaps.push_back("Derived requirement " + id + " missing rationale");
            }
        }
    }

    if (config_.require_safety_impact_assessment) {
        for (const auto& [id, req] : hardware_requirements_) {
            if (req.is_derived && req.safety_impact_assessment.empty()) {
                gaps.push_back("Derived requirement " + id + " missing safety impact assessment");
            }
        }
    }

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        for (const auto& [doc_id, review_ids] : document_reviews_) {
            if (review_ids.size() < config_.minimum_reviews_per_hrd) {
                gaps.push_back("Document " + doc_id + " has insufficient reviews");
            }
        }
    }

    return gaps;
}

bool RequirementsPhaseEvidenceCollector::isRequirementsPhaseComplete(
    const std::string& component_id) {

    auto summary = generateEvidenceSummary(component_id);
    return summary.phase_complete;
}

double RequirementsPhaseEvidenceCollector::getPhaseCompletionPercent(
    const std::string& component_id) const {

    double total_items = 6.0;
    double completed = 0.0;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, phac] : phac_documents_) {
        if (phac.approved) {
            completed += 1.0;
            break;
        }
    }

    for (const auto& [id, hrd] : hrd_documents_) {
        if (hrd.approved) {
            completed += 1.0;
            break;
        }
    }

    if (!hardware_requirements_.empty()) {
        completed += 1.0;
    }

    if (!traceability_links_.empty()) {
        completed += 1.0;
    }

    if (!review_records_.empty()) {
        completed += 1.0;
    }

    if (!collected_evidence_ids_.empty()) {
        completed += 1.0;
    }

    return (completed / total_items) * 100.0;
}

std::map<std::string, double> RequirementsPhaseEvidenceCollector::getRequirementsStatistics(
    const std::string& component_id) const {

    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_requirements"] = static_cast<double>(hardware_requirements_.size());

    int validated = 0;
    int derived = 0;
    int safety = 0;

    for (const auto& [id, req] : hardware_requirements_) {
        if (req.validation_status == RequirementValidationStatus::VALIDATED) {
            validated++;
        }
        if (req.is_derived) {
            derived++;
        }
        if (req.requirement_type == HardwareRequirementType::SAFETY) {
            safety++;
        }
    }

    stats["validated_requirements"] = static_cast<double>(validated);
    stats["derived_requirements"] = static_cast<double>(derived);
    stats["safety_requirements"] = static_cast<double>(safety);
    stats["total_traceability_links"] = static_cast<double>(traceability_links_.size());
    stats["total_reviews"] = static_cast<double>(review_records_.size());

    if (!hardware_requirements_.empty()) {
        stats["validation_rate"] = (static_cast<double>(validated) / hardware_requirements_.size()) * 100.0;
    }

    return stats;
}

std::map<std::string, double> RequirementsPhaseEvidenceCollector::getOverallStatistics() const {
    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_phac_documents"] = static_cast<double>(phac_documents_.size());
    stats["total_hrd_documents"] = static_cast<double>(hrd_documents_.size());
    stats["total_requirements"] = static_cast<double>(hardware_requirements_.size());
    stats["total_traceability_links"] = static_cast<double>(traceability_links_.size());
    stats["total_reviews"] = static_cast<double>(review_records_.size());
    stats["total_evidence_files"] = static_cast<double>(collected_evidence_ids_.size());

    return stats;
}

std::string RequirementsPhaseEvidenceCollector::generateUniqueId(const std::string& prefix) const {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(10000, 99999);

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << prefix << "_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S")
       << "_" << dis(gen);
    return ss.str();
}

std::string RequirementsPhaseEvidenceCollector::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

std::string RequirementsPhaseEvidenceCollector::calculateFileHash(
    const std::string& file_path) const {

    std::ifstream file(file_path, std::ios::binary);
    if (!file.is_open()) {
        return "";
    }

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_CTX sha256;
    SHA256_Init(&sha256);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }
    if (file.gcount() > 0) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }

    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(hash[i]);
    }

    return ss.str();
}

std::string RequirementsPhaseEvidenceCollector::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "A";
        case HardwareDAL::LEVEL_B: return "B";
        case HardwareDAL::LEVEL_C: return "C";
        case HardwareDAL::LEVEL_D: return "D";
        case HardwareDAL::LEVEL_E: return "E";
        default: return "?";
    }
}

std::string RequirementsPhaseEvidenceCollector::requirementTypeToString(
    HardwareRequirementType type) const {

    switch (type) {
        case HardwareRequirementType::FUNCTIONAL: return "FUNCTIONAL";
        case HardwareRequirementType::PERFORMANCE: return "PERFORMANCE";
        case HardwareRequirementType::TIMING: return "TIMING";
        case HardwareRequirementType::INTERFACE: return "INTERFACE";
        case HardwareRequirementType::SAFETY: return "SAFETY";
        case HardwareRequirementType::ENVIRONMENTAL: return "ENVIRONMENTAL";
        case HardwareRequirementType::TESTABILITY: return "TESTABILITY";
        case HardwareRequirementType::RELIABILITY: return "RELIABILITY";
        case HardwareRequirementType::DERIVED: return "DERIVED";
        default: return "UNKNOWN";
    }
}

std::string RequirementsPhaseEvidenceCollector::validationStatusToString(
    RequirementValidationStatus status) const {

    switch (status) {
        case RequirementValidationStatus::NOT_VALIDATED: return "NOT_VALIDATED";
        case RequirementValidationStatus::VALIDATED: return "VALIDATED";
        case RequirementValidationStatus::VALIDATION_FAILED: return "VALIDATION_FAILED";
        case RequirementValidationStatus::VALIDATION_IN_PROGRESS: return "VALIDATION_IN_PROGRESS";
        case RequirementValidationStatus::VALIDATION_DEFERRED: return "VALIDATION_DEFERRED";
        case RequirementValidationStatus::NOT_APPLICABLE: return "NOT_APPLICABLE";
        default: return "UNKNOWN";
    }
}

std::string RequirementsPhaseEvidenceCollector::generateHTMLReportContent(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-254 Requirements Phase Evidence Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".section { margin: 20px 0; padding: 15px; background-color: #ecf0f1; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; text-align: center; min-width: 120px; }\n";
    html << ".metric-value { font-size: 24px; font-weight: bold; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>DO-254 Requirements Phase Evidence Report</h1>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Requirements Phase Statistics</h2>\n";
    auto stats = getRequirementsStatistics(component_id);
    for (const auto& [name, value] : stats) {
        html << "<div class=\"metric\"><div class=\"metric-value\">"
             << std::fixed << std::setprecision(0) << value << "</div>" << name << "</div>\n";
    }
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>PHAC Documents</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Document ID</th><th>Title</th><th>Version</th><th>DAL</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, phac] : phac_documents_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << phac.document_title << "</td>\n";
        html << "<td>" << phac.version << "</td>\n";
        html << "<td>" << dalToString(phac.assigned_dal) << "</td>\n";
        html << "<td class=\"" << (phac.approved ? "pass" : "fail") << "\">"
             << phac.status << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>HRD Documents</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Document ID</th><th>Title</th><th>Version</th><th>Requirements</th><th>Traceability %</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, hrd] : hrd_documents_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << hrd.document_title << "</td>\n";
        html << "<td>" << hrd.version << "</td>\n";
        html << "<td>" << hrd.total_requirements << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << hrd.system_traceability_percent << "%</td>\n";
        html << "<td class=\"" << (hrd.approved ? "pass" : "fail") << "\">"
             << hrd.status << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Hardware Requirements</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Req ID</th><th>Type</th><th>DAL</th><th>Source System Req</th><th>Validation</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, req] : hardware_requirements_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << requirementTypeToString(req.requirement_type) << "</td>\n";
        html << "<td>" << dalToString(req.dal_level) << "</td>\n";
        html << "<td>" << (req.is_derived ? "DERIVED" : req.source_system_requirement_id) << "</td>\n";
        html << "<td class=\"" << (req.validation_status == RequirementValidationStatus::VALIDATED ? "pass" : "fail") << "\">"
             << validationStatusToString(req.validation_status) << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Requirements Traceability (CR-HW-02)</h2>\n";
    double coverage = calculateTraceabilityCoverage(component_id);
    html << "<p><strong>Traceability Coverage:</strong> " << std::fixed << std::setprecision(1) << coverage << "%</p>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Link ID</th><th>System Req</th><th>Hardware Req</th><th>Bidirectional</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, link] : traceability_links_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << link.system_requirement_id << "</td>\n";
        html << "<td>" << link.hardware_requirement_id << "</td>\n";
        html << "<td class=\"" << (link.bidirectional_verified ? "pass" : "fail") << "\">"
             << (link.bidirectional_verified ? "YES" : "NO") << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>Generated by DO-254 Requirements Phase Evidence Collector</p>\n";
    html << "<p>Requirements: CR-HW-01, CR-HW-02, CR-HW-03</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string RequirementsPhaseEvidenceCollector::generateJSONContent(
    const std::string& component_id) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"component_id\": \"" << component_id << "\",\n";
    json << "  \"generation_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";

    auto stats = getRequirementsStatistics(component_id);
    json << "  \"statistics\": {\n";
    bool first = true;
    for (const auto& [name, value] : stats) {
        if (!first) json << ",\n";
        json << "    \"" << name << "\": " << std::fixed << std::setprecision(2) << value;
        first = false;
    }
    json << "\n  },\n";

    json << "  \"phac_documents\": [\n";
    first = true;
    for (const auto& [id, phac] : phac_documents_) {
        if (!first) json << ",\n";
        json << "    {\n";
        json << "      \"document_id\": \"" << id << "\",\n";
        json << "      \"title\": \"" << phac.document_title << "\",\n";
        json << "      \"version\": \"" << phac.version << "\",\n";
        json << "      \"dal_level\": \"" << dalToString(phac.assigned_dal) << "\",\n";
        json << "      \"approved\": " << (phac.approved ? "true" : "false") << "\n";
        json << "    }";
        first = false;
    }
    json << "\n  ],\n";

    json << "  \"hrd_documents\": [\n";
    first = true;
    for (const auto& [id, hrd] : hrd_documents_) {
        if (!first) json << ",\n";
        json << "    {\n";
        json << "      \"document_id\": \"" << id << "\",\n";
        json << "      \"title\": \"" << hrd.document_title << "\",\n";
        json << "      \"version\": \"" << hrd.version << "\",\n";
        json << "      \"total_requirements\": " << hrd.total_requirements << ",\n";
        json << "      \"traceability_percent\": " << std::fixed << std::setprecision(1) << hrd.system_traceability_percent << ",\n";
        json << "      \"approved\": " << (hrd.approved ? "true" : "false") << "\n";
        json << "    }";
        first = false;
    }
    json << "\n  ],\n";

    json << "  \"traceability_coverage_percent\": " << std::fixed << std::setprecision(1) << calculateTraceabilityCoverage(component_id) << "\n";

    json << "}\n";

    return json.str();
}

std::string RequirementsPhaseEvidenceCollector::generateTraceabilityMatrixHTML(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>System to Hardware Requirements Traceability Matrix (CR-HW-02)</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".traced { background-color: #d4edda; }\n";
    html << ".untraced { background-color: #f8d7da; }\n";
    html << ".derived { background-color: #fff3cd; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>System to Hardware Requirements Traceability Matrix</h1>\n";
    html << "<p>DO-254 Compliance Evidence for CR-HW-02</p>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "</div>\n";

    double coverage = calculateTraceabilityCoverage(component_id);
    html << "<p><strong>Traceability Coverage:</strong> " << std::fixed << std::setprecision(1) << coverage << "%</p>\n";

    html << "<table>\n";
    html << "<thead><tr><th>Hardware Req ID</th><th>Requirement Type</th><th>System Requirement ID</th><th>Rationale</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";

    for (const auto& [id, req] : hardware_requirements_) {
        std::string row_class;
        std::string status;

        if (req.is_derived) {
            row_class = "derived";
            status = "DERIVED";
        } else {
            auto links = requirement_to_links_.find(id);
            if (links != requirement_to_links_.end() && !links->second.empty()) {
                row_class = "traced";
                status = "TRACED";
            } else {
                row_class = "untraced";
                status = "NOT TRACED";
            }
        }

        html << "<tr class=\"" << row_class << "\">\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << requirementTypeToString(req.requirement_type) << "</td>\n";
        html << "<td>" << (req.is_derived ? "N/A (Derived)" : req.source_system_requirement_id) << "</td>\n";
        html << "<td>" << (req.is_derived ? req.derivation_rationale : req.traceability_rationale) << "</td>\n";
        html << "<td>" << status << "</td>\n";
        html << "</tr>\n";
    }

    html << "</tbody></table>\n";

    html << "<h2>Legend</h2>\n";
    html << "<p><span class=\"traced\" style=\"padding: 3px 10px;\">Green</span> = Traced to System Requirement</p>\n";
    html << "<p><span class=\"untraced\" style=\"padding: 3px 10px;\">Red</span> = Not Traced (Compliance Gap)</p>\n";
    html << "<p><span class=\"derived\" style=\"padding: 3px 10px;\">Yellow</span> = Derived Requirement (requires rationale and safety assessment)</p>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

bool RequirementsPhaseEvidenceCollector::validatePHACCompleteness(
    const PHACDocumentRecord& phac,
    HardwareDAL dal) const {

    if (phac.system_overview.empty()) return false;
    if (phac.certification_basis.empty()) return false;
    if (phac.hardware_overview.empty()) return false;
    if (phac.hardware_design_lifecycle.empty()) return false;
    if (phac.hardware_verification_approach.empty()) return false;
    if (phac.hardware_configuration_management.empty()) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (phac.hardware_process_assurance.empty()) return false;
    }

    return true;
}

bool RequirementsPhaseEvidenceCollector::validateHRDCompleteness(
    const HRDDocumentRecord& hrd,
    HardwareDAL dal) const {

    if (hrd.total_requirements == 0) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (hrd.system_traceability_percent < 100.0 && hrd.untraceable_requirements > 0) {
            if (hrd.derived_requirements == 0) {
                return false;
            }
        }
    }

    return true;
}

bool RequirementsPhaseEvidenceCollector::validateRequirementCompleteness(
    const HardwareRequirementRecord& req,
    HardwareDAL dal) const {

    if (req.requirement_text.empty()) return false;
    if (req.verification_method.empty()) return false;
    if (req.acceptance_criteria.empty()) return false;

    if (!req.is_derived) {
        if (req.source_system_requirement_id.empty()) return false;
    } else {
        if (req.derivation_rationale.empty()) return false;
        if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
            if (req.safety_impact_assessment.empty()) return false;
        }
    }

    return true;
}

StatusCode RequirementsPhaseEvidenceCollector::createDirectory(const std::string& path) const {
    try {
        fs::create_directories(path);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to create directory: " + path + " " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode RequirementsPhaseEvidenceCollector::writeToFile(
    const std::string& content,
    const std::string& path) const {

    std::ofstream file(path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to open file for writing: " + path);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    file << content;
    file.close();

    return StatusCode::OK;
}

std::unique_ptr<RequirementsPhaseEvidenceCollector>
RequirementsPhaseEvidenceCollectorFactory::createDALACollector(const std::string& output_directory) {

    auto collector = std::make_unique<RequirementsPhaseEvidenceCollector>();

    RequirementsPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.require_bidirectional_traceability = true;
    config.require_derived_requirement_rationale = true;
    config.require_safety_impact_assessment = true;
    config.minimum_reviews_per_hrd = 2;
    config.minimum_reviewers_per_review = 3;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<RequirementsPhaseEvidenceCollector>
RequirementsPhaseEvidenceCollectorFactory::createDALBCollector(const std::string& output_directory) {

    auto collector = std::make_unique<RequirementsPhaseEvidenceCollector>();

    RequirementsPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_requirements = true;
    config.require_bidirectional_traceability = true;
    config.require_derived_requirement_rationale = true;
    config.require_safety_impact_assessment = false;
    config.minimum_reviews_per_hrd = 1;
    config.minimum_reviewers_per_review = 2;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<RequirementsPhaseEvidenceCollector>
RequirementsPhaseEvidenceCollectorFactory::createIntegratedCollector(
    const std::string& output_directory,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    auto collector = std::make_unique<RequirementsPhaseEvidenceCollector>();

    RequirementsPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.require_bidirectional_traceability = true;
    config.require_derived_requirement_rationale = true;
    config.require_safety_impact_assessment = true;
    config.minimum_reviews_per_hrd = 2;
    config.minimum_reviewers_per_review = 3;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config, evidence_aggregator);
    return collector;
}

} // namespace evidence
} // namespace hardware
} // namespace ap
