#include "do254_detailed_design_phase_evidence_collector.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <filesystem>
#include <random>
#include <regex>
#include <openssl/sha.h>

namespace ap {
namespace hardware {
namespace evidence {

namespace fs = std::filesystem;

DetailedDesignPhaseEvidenceCollector::DetailedDesignPhaseEvidenceCollector()
    : initialized_(false) {
}

DetailedDesignPhaseEvidenceCollector::~DetailedDesignPhaseEvidenceCollector() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode DetailedDesignPhaseEvidenceCollector::initialize(
    const DetailedDesignPhaseCollectorConfig& config,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Initialize detailed design phase evidence collector");

    config_ = config;
    evidence_aggregator_ = evidence_aggregator;

    if (!config_.output_directory.empty()) {
        createDirectory(config_.output_directory);
        createDirectory(config_.output_directory + "/" + config_.evidence_archive_directory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Detailed design phase evidence collector initialized");

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::shutdown() {
    initialized_ = false;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Detailed design phase evidence collector shutdown");

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::registerArchitectureSpec(
    const HardwareArchitectureSpec& has) {

    AP_REQUIREMENT_TRACE("CR-HW-01", "Register hardware architecture specification");

    std::lock_guard<std::mutex> lock(data_mutex_);

    architecture_specs_[has.document_id] = has;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered architecture specification: " + has.document_id);

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::updateArchitectureSpecStatus(
    const std::string& document_id,
    bool approved,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = architecture_specs_.find(document_id);
    if (it == architecture_specs_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.approved = approved;
    it->second.approver = approver;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.status = approved ? "APPROVED" : "REJECTED";

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated architecture spec status: " + document_id);

    return StatusCode::OK;
}

std::optional<HardwareArchitectureSpec> DetailedDesignPhaseEvidenceCollector::getArchitectureSpec(
    const std::string& document_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = architecture_specs_.find(document_id);
    if (it != architecture_specs_.end()) {
        return it->second;
    }
    return std::nullopt;
}

EvidenceFileRecord DetailedDesignPhaseEvidenceCollector::collectArchitectureSpecEvidence(
    const std::string& document_id,
    const std::string& file_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect architecture specification as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            file_path,
            DO254EvidenceCategory::HARDWARE_DESIGN,
            "Hardware Architecture Specification: " + document_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-01");
        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-03");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = file_path;
        record.original_filename = fs::path(file_path).filename().string();
        record.file_hash = calculateFileHash(file_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "Hardware Architecture Specification: " + document_id;
        record.category = DO254EvidenceCategory::HARDWARE_DESIGN;
        record.linked_requirements.push_back("CR-HW-01");
        record.linked_requirements.push_back("CR-HW-03");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = architecture_specs_.find(document_id);
        if (it != architecture_specs_.end()) {
            it->second.file_path = file_path;
            it->second.file_hash = record.file_hash;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected architecture spec evidence: " + record.file_id);

    return record;
}

StatusCode DetailedDesignPhaseEvidenceCollector::registerDetailedDesign(
    const HardwareDetailedDesign& hdd) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Register hardware detailed design document");

    std::lock_guard<std::mutex> lock(data_mutex_);

    detailed_designs_[hdd.document_id] = hdd;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered detailed design: " + hdd.document_id +
                " with " + std::to_string(hdd.modules.size()) + " modules");

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::updateDetailedDesignStatus(
    const std::string& document_id,
    bool approved,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = detailed_designs_.find(document_id);
    if (it == detailed_designs_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.approved = approved;
    it->second.approver = approver;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.status = approved ? "APPROVED" : "REJECTED";

    return StatusCode::OK;
}

std::optional<HardwareDetailedDesign> DetailedDesignPhaseEvidenceCollector::getDetailedDesign(
    const std::string& document_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = detailed_designs_.find(document_id);
    if (it != detailed_designs_.end()) {
        return it->second;
    }
    return std::nullopt;
}

EvidenceFileRecord DetailedDesignPhaseEvidenceCollector::collectDetailedDesignEvidence(
    const std::string& document_id,
    const std::string& file_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect detailed design document as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            file_path,
            DO254EvidenceCategory::HARDWARE_DESIGN,
            "Hardware Detailed Design: " + document_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-03");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = file_path;
        record.original_filename = fs::path(file_path).filename().string();
        record.file_hash = calculateFileHash(file_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "Hardware Detailed Design: " + document_id;
        record.category = DO254EvidenceCategory::HARDWARE_DESIGN;
        record.linked_requirements.push_back("CR-HW-03");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = detailed_designs_.find(document_id);
        if (it != detailed_designs_.end()) {
            it->second.file_path = file_path;
            it->second.file_hash = record.file_hash;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected detailed design evidence: " + record.file_id);

    return record;
}

StatusCode DetailedDesignPhaseEvidenceCollector::registerHDLArtifact(
    const HDLCodeArtifact& artifact) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Register HDL code artifact");

    std::lock_guard<std::mutex> lock(data_mutex_);

    hdl_artifacts_[artifact.artifact_id] = artifact;

    for (const auto& req_id : artifact.traced_requirements) {
        design_to_requirements_[artifact.artifact_id].push_back(req_id);
        requirement_to_designs_[req_id].push_back(artifact.artifact_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered HDL artifact: " + artifact.artifact_id +
                " module: " + artifact.module_name +
                " (" + std::to_string(artifact.lines_of_code) + " LOC)");

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::updateHDLReviewStatus(
    const std::string& artifact_id,
    bool reviewed,
    const std::string& reviewer,
    const std::string& comments) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hdl_artifacts_.find(artifact_id);
    if (it == hdl_artifacts_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.peer_reviewed = reviewed;
    it->second.reviewer = reviewer;
    it->second.review_date = std::chrono::system_clock::now();
    it->second.review_comments = comments;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated HDL review status: " + artifact_id);

    return StatusCode::OK;
}

std::optional<HDLCodeArtifact> DetailedDesignPhaseEvidenceCollector::getHDLArtifact(
    const std::string& artifact_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hdl_artifacts_.find(artifact_id);
    if (it != hdl_artifacts_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HDLCodeArtifact> DetailedDesignPhaseEvidenceCollector::getHDLArtifactsForComponent(
    const std::string& component_id) const {

    std::vector<HDLCodeArtifact> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = component_hdl_artifacts_.find(component_id);
    if (it != component_hdl_artifacts_.end()) {
        for (const auto& artifact_id : it->second) {
            auto artifact_it = hdl_artifacts_.find(artifact_id);
            if (artifact_it != hdl_artifacts_.end()) {
                results.push_back(artifact_it->second);
            }
        }
    }

    return results;
}

EvidenceFileRecord DetailedDesignPhaseEvidenceCollector::collectHDLEvidence(
    const std::string& artifact_id,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect HDL code as evidence");

    EvidenceFileRecord record;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hdl_artifacts_.find(artifact_id);
    if (it == hdl_artifacts_.end()) {
        return record;
    }

    const auto& artifact = it->second;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            artifact.file_path,
            DO254EvidenceCategory::HDL_CODE,
            "HDL Code: " + artifact.module_name,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-03");

        for (const auto& req_id : artifact.traced_requirements) {
            evidence_aggregator_->linkEvidenceToRequirement(record.file_id, req_id);
        }
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = artifact.file_path;
        record.original_filename = artifact.file_name;
        record.file_hash = artifact.file_hash;
        record.file_size_bytes = artifact.file_size_bytes;
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "HDL Code: " + artifact.module_name;
        record.category = DO254EvidenceCategory::HDL_CODE;
        record.linked_requirements.push_back("CR-HW-03");
        for (const auto& req_id : artifact.traced_requirements) {
            record.linked_requirements.push_back(req_id);
        }
    }

    collected_evidence_ids_.insert(record.file_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected HDL evidence: " + record.file_id +
                " for module: " + artifact.module_name);

    return record;
}

int DetailedDesignPhaseEvidenceCollector::importHDLFilesFromDirectory(
    const std::string& directory,
    const std::string& component_id,
    HardwareDAL dal) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Import HDL files from directory");

    int count = 0;

    if (!fs::exists(directory)) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "HDL directory does not exist: " + directory);
        return 0;
    }

    for (const auto& entry : fs::recursive_directory_iterator(directory)) {
        if (entry.is_regular_file()) {
            std::string path = entry.path().string();
            std::string ext = entry.path().extension().string();

            HDLLanguage lang = detectHDLLanguage(path);
            if (lang == HDLLanguage::VHDL_2008 || lang == HDLLanguage::VERILOG_2001 ||
                lang == HDLLanguage::SYSTEM_VERILOG) {

                HDLCodeArtifact artifact;
                artifact.artifact_id = generateUniqueId("HDL");
                artifact.file_path = path;
                artifact.file_name = entry.path().filename().string();
                artifact.language = lang;
                artifact.file_hash = calculateFileHash(path);
                artifact.file_size_bytes = getFileSize(path);
                artifact.lines_of_code = countLinesOfCode(path);
                artifact.comment_lines = countCommentLines(path, lang);
                artifact.module_name = extractModuleName(path, lang);
                artifact.dal_level = dal;
                artifact.created_date = std::chrono::system_clock::now();
                artifact.modified_date = std::chrono::system_clock::now();
                artifact.traceability_status = DesignTraceabilityStatus::NOT_TRACED;
                artifact.peer_reviewed = false;
                artifact.synthesizable = true;

                {
                    std::lock_guard<std::mutex> lock(data_mutex_);
                    hdl_artifacts_[artifact.artifact_id] = artifact;
                    component_hdl_artifacts_[component_id].push_back(artifact.artifact_id);
                }

                count++;
            }
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Imported " + std::to_string(count) + " HDL files from " + directory);

    return count;
}

StatusCode DetailedDesignPhaseEvidenceCollector::linkHDLToRequirement(
    const std::string& artifact_id,
    const std::string& requirement_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = hdl_artifacts_.find(artifact_id);
    if (it == hdl_artifacts_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.traced_requirements.push_back(requirement_id);
    if (it->second.traced_requirements.size() > 0) {
        it->second.traceability_status = DesignTraceabilityStatus::FULLY_TRACED;
    }

    design_to_requirements_[artifact_id].push_back(requirement_id);
    requirement_to_designs_[requirement_id].push_back(artifact_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Linked HDL " + artifact_id + " to requirement " + requirement_id);

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::recordDesignReview(
    const DesignReviewRecord& review) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Record design review for verification compliance");

    std::lock_guard<std::mutex> lock(data_mutex_);

    review_records_[review.review_id] = review;
    document_reviews_[review.design_document_id].push_back(review.review_id);

    for (const auto& hdl_id : review.hdl_artifacts_reviewed) {
        auto it = hdl_artifacts_.find(hdl_id);
        if (it != hdl_artifacts_.end()) {
            it->second.peer_reviewed = true;
            it->second.review_date = review.review_date;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded design review: " + review.review_id +
                " type: " + reviewTypeToString(review.review_type) +
                " with " + std::to_string(review.total_findings) + " findings");

    return StatusCode::OK;
}

StatusCode DetailedDesignPhaseEvidenceCollector::updateReviewActionItem(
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

std::vector<DesignReviewRecord> DetailedDesignPhaseEvidenceCollector::getReviewsForDocument(
    const std::string& document_id) const {

    std::vector<DesignReviewRecord> results;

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

std::vector<DesignReviewRecord::ActionItem> DetailedDesignPhaseEvidenceCollector::getOpenActionItems(
    const std::string& component_id) const {

    std::vector<DesignReviewRecord::ActionItem> results;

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

StatusCode DetailedDesignPhaseEvidenceCollector::recordDesignVerification(
    const DesignVerificationRecord& verification) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Record design verification");

    std::lock_guard<std::mutex> lock(data_mutex_);

    verification_records_[verification.verification_id] = verification;
    document_verifications_[verification.design_document_id].push_back(verification.verification_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded design verification: " + verification.verification_id +
                " type: " + verification.verification_type +
                " result: " + (verification.verification_passed ? "PASSED" : "FAILED"));

    return StatusCode::OK;
}

std::vector<DesignVerificationRecord> DetailedDesignPhaseEvidenceCollector::getVerificationsForDocument(
    const std::string& document_id) const {

    std::vector<DesignVerificationRecord> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto doc_it = document_verifications_.find(document_id);
    if (doc_it != document_verifications_.end()) {
        for (const auto& ver_id : doc_it->second) {
            auto ver_it = verification_records_.find(ver_id);
            if (ver_it != verification_records_.end()) {
                results.push_back(ver_it->second);
            }
        }
    }

    return results;
}

std::map<std::string, double> DetailedDesignPhaseEvidenceCollector::calculateAverageCoverage(
    const std::string& component_id) const {

    std::map<std::string, double> coverage;
    double total_statement = 0.0, total_branch = 0.0, total_toggle = 0.0, total_fsm = 0.0;
    int count = 0;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, ver] : verification_records_) {
        if (ver.verification_passed) {
            total_statement += ver.statement_coverage;
            total_branch += ver.branch_coverage;
            total_toggle += ver.toggle_coverage;
            total_fsm += ver.fsm_coverage;
            count++;
        }
    }

    if (count > 0) {
        coverage["statement_coverage"] = total_statement / count;
        coverage["branch_coverage"] = total_branch / count;
        coverage["toggle_coverage"] = total_toggle / count;
        coverage["fsm_coverage"] = total_fsm / count;
    }

    return coverage;
}

double DetailedDesignPhaseEvidenceCollector::calculateDesignTraceabilityCoverage(
    const std::string& component_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    int total_elements = 0;
    int traced_elements = 0;

    for (const auto& [id, artifact] : hdl_artifacts_) {
        total_elements++;
        if (!artifact.traced_requirements.empty()) {
            traced_elements++;
        }
    }

    for (const auto& [id, hdd] : detailed_designs_) {
        total_elements += hdd.total_design_elements;
        traced_elements += hdd.traced_design_elements;
    }

    if (total_elements == 0) {
        return 100.0;
    }

    return (static_cast<double>(traced_elements) / total_elements) * 100.0;
}

std::vector<std::string> DetailedDesignPhaseEvidenceCollector::getUntracedDesignElements(
    const std::string& component_id) const {

    std::vector<std::string> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, artifact] : hdl_artifacts_) {
        if (artifact.traced_requirements.empty()) {
            results.push_back(artifact.artifact_id + " (" + artifact.module_name + ")");
        }
    }

    for (const auto& [id, hdd] : detailed_designs_) {
        for (const auto& element : hdd.untraced_elements) {
            results.push_back(element);
        }
    }

    return results;
}

bool DetailedDesignPhaseEvidenceCollector::verifyDesignTraceability(
    const std::string& element_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = design_to_requirements_.find(element_id);
    return it != design_to_requirements_.end() && !it->second.empty();
}

DetailedDesignPhaseEvidenceSummary DetailedDesignPhaseEvidenceCollector::generateEvidenceSummary(
    const std::string& component_id) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Generate detailed design phase evidence summary");

    DetailedDesignPhaseEvidenceSummary summary;
    summary.component_id = component_id;
    summary.last_update = std::chrono::system_clock::now();

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, has] : architecture_specs_) {
        if (has.component_id == component_id || component_id.empty()) {
            if (has.approved) {
                summary.has_approved = true;
                summary.has_document_id = id;
                summary.has_version = has.version;
                summary.dal_level = has.dal_level;
                break;
            }
        }
    }

    for (const auto& [id, hdd] : detailed_designs_) {
        if (hdd.component_id == component_id || component_id.empty()) {
            if (hdd.approved) {
                summary.hdd_approved = true;
                summary.hdd_document_id = id;
                summary.hdd_version = hdd.version;
            }
            summary.total_design_elements += hdd.total_design_elements;
            summary.traced_design_elements += hdd.traced_design_elements;
        }
    }

    int reviewed = 0;
    int synthesized = 0;
    int total_loc = 0;

    for (const auto& [id, artifact] : hdl_artifacts_) {
        summary.total_hdl_files++;
        total_loc += artifact.lines_of_code;
        if (artifact.peer_reviewed) {
            reviewed++;
        }
        if (artifact.synthesizable) {
            synthesized++;
        }
        if (!artifact.traced_requirements.empty()) {
            summary.traced_design_elements++;
        }
        summary.total_design_elements++;
    }

    summary.reviewed_hdl_files = reviewed;
    summary.synthesized_hdl_files = synthesized;
    summary.total_lines_of_code = total_loc;

    if (summary.total_design_elements > 0) {
        summary.design_traceability_percent =
            (static_cast<double>(summary.traced_design_elements) / summary.total_design_elements) * 100.0;
    }

    summary.untraced_elements = getUntracedDesignElements(component_id);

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

    int passed_verifications = 0;
    for (const auto& [id, ver] : verification_records_) {
        summary.total_verifications++;
        if (ver.verification_passed) {
            passed_verifications++;
        }
    }
    summary.passed_verifications = passed_verifications;
    if (summary.total_verifications > 0) {
        summary.verification_pass_rate =
            (static_cast<double>(passed_verifications) / summary.total_verifications) * 100.0;
    }

    summary.total_evidence_files = static_cast<int>(collected_evidence_ids_.size());

    auto gaps = validateDALCompliance(component_id, summary.dal_level);
    summary.compliance_gaps = gaps;
    summary.meets_dal_requirements = gaps.empty();

    summary.phase_complete = summary.has_approved &&
                             summary.hdd_approved &&
                             summary.meets_dal_requirements &&
                             summary.open_findings == 0 &&
                             summary.open_action_items == 0;

    return summary;
}

StatusCode DetailedDesignPhaseEvidenceCollector::generateDesignTraceabilityMatrix(
    const std::string& component_id,
    const std::string& output_path) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Generate design to requirements traceability matrix");

    std::string content = generateTraceabilityMatrixHTML(component_id);
    return writeToFile(content, output_path);
}

StatusCode DetailedDesignPhaseEvidenceCollector::generateHTMLReport(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateHTMLReportContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode DetailedDesignPhaseEvidenceCollector::generateJSONSummary(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateJSONContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode DetailedDesignPhaseEvidenceCollector::exportDetailedDesignPhaseEvidence(
    const std::string& component_id,
    const std::string& output_directory) {

    createDirectory(output_directory);
    createDirectory(output_directory + "/documents");
    createDirectory(output_directory + "/hdl");
    createDirectory(output_directory + "/reports");

    generateHTMLReport(component_id, output_directory + "/reports/detailed_design_phase_report.html");
    generateJSONSummary(component_id, output_directory + "/reports/detailed_design_phase_summary.json");
    generateDesignTraceabilityMatrix(component_id, output_directory + "/reports/design_traceability_matrix.html");

    std::ofstream manifest(output_directory + "/MANIFEST.txt");
    manifest << "DO-254 Detailed Design Phase Evidence Package\n";
    manifest << "=============================================\n\n";
    manifest << "Component ID: " << component_id << "\n";
    manifest << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    manifest << "Contents:\n";
    manifest << "  Hardware Architecture Specifications\n";
    manifest << "  Hardware Detailed Design Documents\n";
    manifest << "  HDL Source Code Artifacts\n";
    manifest << "  Design Review Records\n";
    manifest << "  Design Verification Reports\n";
    manifest << "  Design to Requirements Traceability Matrix\n";
    manifest.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Exported detailed design phase evidence to: " + output_directory);

    return StatusCode::OK;
}

std::vector<std::string> DetailedDesignPhaseEvidenceCollector::validateDALCompliance(
    const std::string& component_id,
    HardwareDAL dal) {

    std::vector<std::string> gaps;

    std::lock_guard<std::mutex> lock(data_mutex_);

    bool has_found = false;
    for (const auto& [id, has] : architecture_specs_) {
        if (has.approved) {
            has_found = true;
            if (!validateArchitectureSpecCompleteness(has, dal)) {
                gaps.push_back("Architecture specification incomplete for DAL " + dalToString(dal));
            }
        }
    }
    if (!has_found) {
        gaps.push_back("No approved hardware architecture specification found");
    }

    bool hdd_found = false;
    for (const auto& [id, hdd] : detailed_designs_) {
        if (hdd.approved) {
            hdd_found = true;
            if (!validateDetailedDesignCompleteness(hdd, dal)) {
                gaps.push_back("Detailed design document incomplete for DAL " + dalToString(dal));
            }
        }
    }
    if (!hdd_found) {
        gaps.push_back("No approved detailed design document found");
    }

    if (config_.require_hdl_reviews) {
        for (const auto& [id, artifact] : hdl_artifacts_) {
            if (!artifact.peer_reviewed) {
                gaps.push_back("HDL artifact " + artifact.module_name + " not peer reviewed");
            }
        }
    }

    if (config_.require_design_traceability) {
        double coverage = calculateDesignTraceabilityCoverage(component_id);
        if (coverage < 100.0) {
            gaps.push_back("Design traceability coverage at " +
                          std::to_string(static_cast<int>(coverage)) + "%, 100% required");
        }
    }

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        bool has_reviews = false;
        for (const auto& [doc_id, review_ids] : document_reviews_) {
            if (review_ids.size() >= config_.minimum_design_reviews) {
                has_reviews = true;
                break;
            }
        }
        if (!has_reviews) {
            gaps.push_back("Insufficient design reviews for DAL " + dalToString(dal));
        }
    }

    return gaps;
}

bool DetailedDesignPhaseEvidenceCollector::isDetailedDesignPhaseComplete(
    const std::string& component_id) {

    auto summary = generateEvidenceSummary(component_id);
    return summary.phase_complete;
}

double DetailedDesignPhaseEvidenceCollector::getPhaseCompletionPercent(
    const std::string& component_id) const {

    double total_items = 7.0;
    double completed = 0.0;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, has] : architecture_specs_) {
        if (has.approved) {
            completed += 1.0;
            break;
        }
    }

    for (const auto& [id, hdd] : detailed_designs_) {
        if (hdd.approved) {
            completed += 1.0;
            break;
        }
    }

    if (!hdl_artifacts_.empty()) {
        completed += 1.0;
    }

    int reviewed_count = 0;
    for (const auto& [id, artifact] : hdl_artifacts_) {
        if (artifact.peer_reviewed) {
            reviewed_count++;
        }
    }
    if (reviewed_count > 0 && reviewed_count == static_cast<int>(hdl_artifacts_.size())) {
        completed += 1.0;
    } else if (reviewed_count > 0) {
        completed += 0.5;
    }

    if (!design_to_requirements_.empty()) {
        completed += 1.0;
    }

    if (!review_records_.empty()) {
        completed += 1.0;
    }

    if (!verification_records_.empty()) {
        completed += 1.0;
    }

    return (completed / total_items) * 100.0;
}

std::map<std::string, double> DetailedDesignPhaseEvidenceCollector::getDesignStatistics(
    const std::string& component_id) const {

    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_architecture_specs"] = static_cast<double>(architecture_specs_.size());
    stats["total_detailed_designs"] = static_cast<double>(detailed_designs_.size());
    stats["total_hdl_artifacts"] = static_cast<double>(hdl_artifacts_.size());

    int total_loc = 0;
    int total_comments = 0;
    int reviewed = 0;

    for (const auto& [id, artifact] : hdl_artifacts_) {
        total_loc += artifact.lines_of_code;
        total_comments += artifact.comment_lines;
        if (artifact.peer_reviewed) {
            reviewed++;
        }
    }

    stats["total_lines_of_code"] = static_cast<double>(total_loc);
    stats["total_comment_lines"] = static_cast<double>(total_comments);
    stats["reviewed_hdl_files"] = static_cast<double>(reviewed);
    stats["total_reviews"] = static_cast<double>(review_records_.size());
    stats["total_verifications"] = static_cast<double>(verification_records_.size());
    stats["design_traceability_percent"] = calculateDesignTraceabilityCoverage(component_id);

    return stats;
}

std::map<std::string, double> DetailedDesignPhaseEvidenceCollector::getOverallStatistics() const {
    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_architecture_specs"] = static_cast<double>(architecture_specs_.size());
    stats["total_detailed_designs"] = static_cast<double>(detailed_designs_.size());
    stats["total_hdl_artifacts"] = static_cast<double>(hdl_artifacts_.size());
    stats["total_reviews"] = static_cast<double>(review_records_.size());
    stats["total_verifications"] = static_cast<double>(verification_records_.size());
    stats["total_evidence_files"] = static_cast<double>(collected_evidence_ids_.size());

    return stats;
}

std::string DetailedDesignPhaseEvidenceCollector::generateUniqueId(const std::string& prefix) const {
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

std::string DetailedDesignPhaseEvidenceCollector::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

std::string DetailedDesignPhaseEvidenceCollector::calculateFileHash(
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

size_t DetailedDesignPhaseEvidenceCollector::getFileSize(const std::string& file_path) const {
    try {
        return fs::file_size(file_path);
    } catch (...) {
        return 0;
    }
}

std::string DetailedDesignPhaseEvidenceCollector::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "A";
        case HardwareDAL::LEVEL_B: return "B";
        case HardwareDAL::LEVEL_C: return "C";
        case HardwareDAL::LEVEL_D: return "D";
        case HardwareDAL::LEVEL_E: return "E";
        default: return "?";
    }
}

std::string DetailedDesignPhaseEvidenceCollector::documentTypeToString(DesignDocumentType type) const {
    switch (type) {
        case DesignDocumentType::HARDWARE_ARCHITECTURE_SPEC: return "HARDWARE_ARCHITECTURE_SPEC";
        case DesignDocumentType::HARDWARE_DETAILED_DESIGN: return "HARDWARE_DETAILED_DESIGN";
        case DesignDocumentType::INTERFACE_SPECIFICATION: return "INTERFACE_SPECIFICATION";
        case DesignDocumentType::HDL_SOURCE_CODE: return "HDL_SOURCE_CODE";
        case DesignDocumentType::TIMING_CONSTRAINTS: return "TIMING_CONSTRAINTS";
        case DesignDocumentType::SCHEMATIC_DESIGN: return "SCHEMATIC_DESIGN";
        case DesignDocumentType::PCB_LAYOUT_DESIGN: return "PCB_LAYOUT_DESIGN";
        case DesignDocumentType::SIMULATION_MODEL: return "SIMULATION_MODEL";
        case DesignDocumentType::SYNTHESIS_REPORT: return "SYNTHESIS_REPORT";
        case DesignDocumentType::IMPLEMENTATION_REPORT: return "IMPLEMENTATION_REPORT";
        default: return "UNKNOWN";
    }
}

std::string DetailedDesignPhaseEvidenceCollector::reviewTypeToString(DesignReviewType type) const {
    switch (type) {
        case DesignReviewType::CONCEPTUAL_DESIGN_REVIEW: return "CONCEPTUAL_DESIGN_REVIEW";
        case DesignReviewType::PRELIMINARY_DESIGN_REVIEW: return "PRELIMINARY_DESIGN_REVIEW";
        case DesignReviewType::CRITICAL_DESIGN_REVIEW: return "CRITICAL_DESIGN_REVIEW";
        case DesignReviewType::HARDWARE_DESIGN_REVIEW: return "HARDWARE_DESIGN_REVIEW";
        case DesignReviewType::PEER_REVIEW: return "PEER_REVIEW";
        case DesignReviewType::FINAL_DESIGN_REVIEW: return "FINAL_DESIGN_REVIEW";
        default: return "UNKNOWN";
    }
}

std::string DetailedDesignPhaseEvidenceCollector::hdlLanguageToString(HDLLanguage lang) const {
    switch (lang) {
        case HDLLanguage::VHDL_2008: return "VHDL_2008";
        case HDLLanguage::VHDL_1993: return "VHDL_1993";
        case HDLLanguage::VERILOG_2001: return "VERILOG_2001";
        case HDLLanguage::VERILOG_2005: return "VERILOG_2005";
        case HDLLanguage::SYSTEM_VERILOG: return "SYSTEM_VERILOG";
        default: return "UNKNOWN";
    }
}

int DetailedDesignPhaseEvidenceCollector::countLinesOfCode(const std::string& file_path) const {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        return 0;
    }

    int count = 0;
    std::string line;
    while (std::getline(file, line)) {
        count++;
    }
    return count;
}

int DetailedDesignPhaseEvidenceCollector::countCommentLines(
    const std::string& file_path, HDLLanguage lang) const {

    std::ifstream file(file_path);
    if (!file.is_open()) {
        return 0;
    }

    int count = 0;
    std::string line;
    bool in_block_comment = false;

    while (std::getline(file, line)) {
        size_t pos = line.find_first_not_of(" \t");
        if (pos == std::string::npos) {
            continue;
        }

        if (lang == HDLLanguage::VHDL_2008 || lang == HDLLanguage::VHDL_1993) {
            if (line.find("--") != std::string::npos) {
                count++;
            }
        } else {
            if (in_block_comment) {
                count++;
                if (line.find("*/") != std::string::npos) {
                    in_block_comment = false;
                }
            } else if (line.find("/*") != std::string::npos) {
                count++;
                if (line.find("*/") == std::string::npos) {
                    in_block_comment = true;
                }
            } else if (line.find("//") != std::string::npos) {
                count++;
            }
        }
    }

    return count;
}

std::string DetailedDesignPhaseEvidenceCollector::extractModuleName(
    const std::string& file_path, HDLLanguage lang) const {

    std::ifstream file(file_path);
    if (!file.is_open()) {
        return fs::path(file_path).stem().string();
    }

    std::string line;
    std::regex vhdl_entity_regex(R"(entity\s+(\w+)\s+is)", std::regex::icase);
    std::regex verilog_module_regex(R"(module\s+(\w+))", std::regex::icase);
    std::smatch match;

    while (std::getline(file, line)) {
        if (lang == HDLLanguage::VHDL_2008 || lang == HDLLanguage::VHDL_1993) {
            if (std::regex_search(line, match, vhdl_entity_regex)) {
                return match[1].str();
            }
        } else {
            if (std::regex_search(line, match, verilog_module_regex)) {
                return match[1].str();
            }
        }
    }

    return fs::path(file_path).stem().string();
}

HDLLanguage DetailedDesignPhaseEvidenceCollector::detectHDLLanguage(
    const std::string& file_path) const {

    std::string ext = fs::path(file_path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

    if (ext == ".vhd" || ext == ".vhdl") {
        return HDLLanguage::VHDL_2008;
    } else if (ext == ".v") {
        return HDLLanguage::VERILOG_2001;
    } else if (ext == ".sv") {
        return HDLLanguage::SYSTEM_VERILOG;
    }

    return HDLLanguage::VHDL_2008;
}

std::string DetailedDesignPhaseEvidenceCollector::generateHTMLReportContent(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-254 Detailed Design Phase Evidence Report</title>\n";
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
    html << "<h1>DO-254 Detailed Design Phase Evidence Report</h1>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Design Phase Statistics</h2>\n";
    auto stats = getDesignStatistics(component_id);
    for (const auto& [name, value] : stats) {
        html << "<div class=\"metric\"><div class=\"metric-value\">"
             << std::fixed << std::setprecision(0) << value << "</div>" << name << "</div>\n";
    }
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Architecture Specifications</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Document ID</th><th>Title</th><th>Version</th><th>DAL</th><th>Coverage %</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, has] : architecture_specs_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << has.document_title << "</td>\n";
        html << "<td>" << has.version << "</td>\n";
        html << "<td>" << dalToString(has.dal_level) << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << has.requirements_coverage_percent << "%</td>\n";
        html << "<td class=\"" << (has.approved ? "pass" : "fail") << "\">"
             << has.status << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>HDL Code Artifacts</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Module</th><th>Language</th><th>LOC</th><th>Traced Reqs</th><th>Reviewed</th><th>DAL</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, artifact] : hdl_artifacts_) {
        html << "<tr>\n";
        html << "<td>" << artifact.module_name << "</td>\n";
        html << "<td>" << hdlLanguageToString(artifact.language) << "</td>\n";
        html << "<td>" << artifact.lines_of_code << "</td>\n";
        html << "<td>" << artifact.traced_requirements.size() << "</td>\n";
        html << "<td class=\"" << (artifact.peer_reviewed ? "pass" : "fail") << "\">"
             << (artifact.peer_reviewed ? "YES" : "NO") << "</td>\n";
        html << "<td>" << dalToString(artifact.dal_level) << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Design Reviews</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Review ID</th><th>Type</th><th>Date</th><th>Disposition</th><th>Findings</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, review] : review_records_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << reviewTypeToString(review.review_type) << "</td>\n";
        html << "<td>" << formatTimestamp(review.review_date) << "</td>\n";
        html << "<td>" << review.overall_disposition << "</td>\n";
        html << "<td>" << review.total_findings << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Design Traceability (CR-HW-03)</h2>\n";
    double coverage = calculateDesignTraceabilityCoverage(component_id);
    html << "<p><strong>Design to Requirements Traceability Coverage:</strong> "
         << std::fixed << std::setprecision(1) << coverage << "%</p>\n";
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>Generated by DO-254 Detailed Design Phase Evidence Collector</p>\n";
    html << "<p>Requirements: CR-HW-01, CR-HW-03</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string DetailedDesignPhaseEvidenceCollector::generateJSONContent(
    const std::string& component_id) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"component_id\": \"" << component_id << "\",\n";
    json << "  \"generation_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";

    auto stats = getDesignStatistics(component_id);
    json << "  \"statistics\": {\n";
    bool first = true;
    for (const auto& [name, value] : stats) {
        if (!first) json << ",\n";
        json << "    \"" << name << "\": " << std::fixed << std::setprecision(2) << value;
        first = false;
    }
    json << "\n  },\n";

    json << "  \"hdl_artifacts\": [\n";
    first = true;
    for (const auto& [id, artifact] : hdl_artifacts_) {
        if (!first) json << ",\n";
        json << "    {\n";
        json << "      \"artifact_id\": \"" << id << "\",\n";
        json << "      \"module_name\": \"" << artifact.module_name << "\",\n";
        json << "      \"language\": \"" << hdlLanguageToString(artifact.language) << "\",\n";
        json << "      \"lines_of_code\": " << artifact.lines_of_code << ",\n";
        json << "      \"traced_requirements\": " << artifact.traced_requirements.size() << ",\n";
        json << "      \"peer_reviewed\": " << (artifact.peer_reviewed ? "true" : "false") << ",\n";
        json << "      \"dal_level\": \"" << dalToString(artifact.dal_level) << "\"\n";
        json << "    }";
        first = false;
    }
    json << "\n  ],\n";

    json << "  \"design_traceability_percent\": " << std::fixed << std::setprecision(1)
         << calculateDesignTraceabilityCoverage(component_id) << "\n";

    json << "}\n";

    return json.str();
}

std::string DetailedDesignPhaseEvidenceCollector::generateTraceabilityMatrixHTML(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Design to Requirements Traceability Matrix (CR-HW-03)</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".traced { background-color: #d4edda; }\n";
    html << ".untraced { background-color: #f8d7da; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>Design to Requirements Traceability Matrix</h1>\n";
    html << "<p>DO-254 Compliance Evidence for CR-HW-03</p>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "</div>\n";

    double coverage = calculateDesignTraceabilityCoverage(component_id);
    html << "<p><strong>Design Traceability Coverage:</strong> " << std::fixed << std::setprecision(1) << coverage << "%</p>\n";

    html << "<h2>HDL Modules to Requirements</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Module Name</th><th>File</th><th>Traced Requirements</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";

    for (const auto& [id, artifact] : hdl_artifacts_) {
        std::string row_class = artifact.traced_requirements.empty() ? "untraced" : "traced";
        std::string status = artifact.traced_requirements.empty() ? "NOT TRACED" : "TRACED";

        html << "<tr class=\"" << row_class << "\">\n";
        html << "<td>" << artifact.module_name << "</td>\n";
        html << "<td>" << artifact.file_name << "</td>\n";
        html << "<td>";
        for (size_t i = 0; i < artifact.traced_requirements.size(); ++i) {
            if (i > 0) html << ", ";
            html << artifact.traced_requirements[i];
        }
        html << "</td>\n";
        html << "<td>" << status << "</td>\n";
        html << "</tr>\n";
    }

    html << "</tbody></table>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

bool DetailedDesignPhaseEvidenceCollector::validateArchitectureSpecCompleteness(
    const HardwareArchitectureSpec& has, HardwareDAL dal) const {

    if (has.system_context.empty()) return false;
    if (has.hardware_overview.empty()) return false;
    if (has.functional_blocks.empty()) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (has.safety_architecture.empty()) return false;
        if (has.requirements_coverage_percent < 100.0) return false;
    }

    return true;
}

bool DetailedDesignPhaseEvidenceCollector::validateDetailedDesignCompleteness(
    const HardwareDetailedDesign& hdd, HardwareDAL dal) const {

    if (hdd.modules.empty()) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (hdd.design_traceability_percent < 100.0) return false;
    }

    return true;
}

bool DetailedDesignPhaseEvidenceCollector::validateHDLArtifactCompleteness(
    const HDLCodeArtifact& artifact, HardwareDAL dal) const {

    if (artifact.module_name.empty()) return false;
    if (artifact.file_hash.empty()) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (!artifact.peer_reviewed) return false;
        if (artifact.traced_requirements.empty()) return false;
    }

    return true;
}

StatusCode DetailedDesignPhaseEvidenceCollector::createDirectory(const std::string& path) const {
    try {
        fs::create_directories(path);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to create directory: " + path + " " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode DetailedDesignPhaseEvidenceCollector::writeToFile(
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

std::unique_ptr<DetailedDesignPhaseEvidenceCollector>
DetailedDesignPhaseEvidenceCollectorFactory::createDALACollector(const std::string& output_directory) {

    auto collector = std::make_unique<DetailedDesignPhaseEvidenceCollector>();

    DetailedDesignPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.require_design_traceability = true;
    config.require_hdl_reviews = true;
    config.require_synthesis_verification = true;
    config.minimum_design_reviews = 3;
    config.minimum_reviewers_per_review = 3;
    config.minimum_coverage_percent = 100.0;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<DetailedDesignPhaseEvidenceCollector>
DetailedDesignPhaseEvidenceCollectorFactory::createDALBCollector(const std::string& output_directory) {

    auto collector = std::make_unique<DetailedDesignPhaseEvidenceCollector>();

    DetailedDesignPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_requirements = true;
    config.require_design_traceability = true;
    config.require_hdl_reviews = true;
    config.require_synthesis_verification = false;
    config.minimum_design_reviews = 2;
    config.minimum_reviewers_per_review = 2;
    config.minimum_coverage_percent = 95.0;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<DetailedDesignPhaseEvidenceCollector>
DetailedDesignPhaseEvidenceCollectorFactory::createIntegratedCollector(
    const std::string& output_directory,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    auto collector = std::make_unique<DetailedDesignPhaseEvidenceCollector>();

    DetailedDesignPhaseCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.require_design_traceability = true;
    config.require_hdl_reviews = true;
    config.require_synthesis_verification = true;
    config.minimum_design_reviews = 3;
    config.minimum_reviewers_per_review = 3;
    config.minimum_coverage_percent = 100.0;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    collector->initialize(config, evidence_aggregator);
    return collector;
}

} // namespace evidence
} // namespace hardware
} // namespace ap
