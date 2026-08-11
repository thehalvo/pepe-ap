#include "sensor_interface_board_do254_compliance.h"
#include "logger.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <random>

namespace ap {
namespace hardware {

// ============================================================================
// SensorInterfaceBoardDO254Compliance Implementation
// ============================================================================

SensorInterfaceBoardDO254Compliance::SensorInterfaceBoardDO254Compliance()
    : initialized_(false) {
}

SensorInterfaceBoardDO254Compliance::~SensorInterfaceBoardDO254Compliance() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode SensorInterfaceBoardDO254Compliance::initialize(
    std::shared_ptr<HardwareComplianceTracker> tracker) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    compliance_tracker_ = tracker;

    if (!compliance_tracker_) {
        AP_LOG_ERROR(Subsystem::HARDWARE_INTERFACE,
                     "DO254Compliance: Invalid compliance tracker provided");
        return StatusCode::INVALID_PARAMETER;
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "DO254Compliance: Sensor interface board compliance manager initialized "
                "per SR-SIF-03 and CR-HW-01/02/03");

    return StatusCode::SUCCESS;
}

StatusCode SensorInterfaceBoardDO254Compliance::shutdown() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Clear all data
    boards_.clear();
    requirements_.clear();
    artifacts_.clear();
    verification_results_.clear();
    baselines_.clear();
    board_to_requirements_.clear();
    board_to_artifacts_.clear();
    board_to_verifications_.clear();
    change_history_.clear();

    compliance_tracker_.reset();
    initialized_ = false;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "DO254Compliance: Manager shutdown complete");

    return StatusCode::SUCCESS;
}

// ============================================================================
// Board Registration and Management
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::registerBoard(
    const SensorInterfaceBoardRecord& record) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (record.board_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    if (boards_.find(record.board_id) != boards_.end()) {
        AP_LOG_WARNING(Subsystem::HARDWARE_INTERFACE,
                       "DO254Compliance: Board already registered: " + record.board_id);
        return StatusCode::ALREADY_EXISTS;
    }

    boards_[record.board_id] = record;

    // Register with global compliance tracker
    if (compliance_tracker_) {
        HardwareComponentRecord component{};
        const auto now = std::chrono::system_clock::now();
        component.component_id = record.board_id;
        component.component_name = record.board_name;
        component.part_number = record.part_number;
        component.serial_number = record.serial_number;
        component.hardware_version = record.hardware_revision;
        component.manufacturer = record.manufacturer;
        component.dal_level = record.assigned_dal;
        component.compliance_status = record.compliance_status;
        component.applicable_requirements = record.requirement_ids;
        component.connected_software_components = record.connected_software_components;
        component.requirements_validated = false;
        component.design_verified = false;
        component.implementation_verified = false;
        component.integration_tested = false;
        component.last_verification_date = now;
        component.certification_expiry_date = now + days(365);

        const auto tracker_status = compliance_tracker_->registerHardwareComponent(component);
        if (tracker_status != StatusCode::SUCCESS) {
            boards_.erase(record.board_id);
            return tracker_status;
        }
    }

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "DO254Compliance: Registered board " + record.board_id +
                " as DAL " + dalToString(record.assigned_dal) +
                " per SR-SIF-03");

    return StatusCode::SUCCESS;
}

StatusCode SensorInterfaceBoardDO254Compliance::unregisterBoard(
    const std::string& board_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto it = boards_.find(board_id);
    if (it == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Remove associated data
    board_to_requirements_.erase(board_id);
    board_to_artifacts_.erase(board_id);
    board_to_verifications_.erase(board_id);

    boards_.erase(it);

    return StatusCode::SUCCESS;
}

std::optional<SensorInterfaceBoardRecord>
SensorInterfaceBoardDO254Compliance::getBoardRecord(const std::string& board_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = boards_.find(board_id);
    if (it != boards_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<SensorInterfaceBoardRecord>
SensorInterfaceBoardDO254Compliance::getAllBoards() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<SensorInterfaceBoardRecord> result;
    result.reserve(boards_.size());
    for (const auto& [id, record] : boards_) {
        result.push_back(record);
    }
    return result;
}

std::vector<SensorInterfaceBoardRecord>
SensorInterfaceBoardDO254Compliance::getBoardsByDAL(HardwareDAL dal) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<SensorInterfaceBoardRecord> result;
    for (const auto& [id, record] : boards_) {
        if (record.assigned_dal == dal) {
            result.push_back(record);
        }
    }
    return result;
}

std::vector<SensorInterfaceBoardRecord>
SensorInterfaceBoardDO254Compliance::getBoardsByType(SensorInterfaceBoardType type) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<SensorInterfaceBoardRecord> result;
    for (const auto& [id, record] : boards_) {
        if (record.board_type == type) {
            result.push_back(record);
        }
    }
    return result;
}

StatusCode SensorInterfaceBoardDO254Compliance::updateBoardPhase(
    const std::string& board_id,
    DO254LifecyclePhase phase) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = boards_.find(board_id);
    if (it == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    DO254LifecyclePhase old_phase = it->second.current_phase;
    it->second.current_phase = phase;

    // Record phase transition
    recordConfigurationChange(board_id,
                              "Lifecycle phase transition: " + phaseToString(old_phase) +
                              " -> " + phaseToString(phase),
                              "Development progress");

    return StatusCode::SUCCESS;
}

// ============================================================================
// Requirements Management (CR-HW-02)
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::addRequirement(
    const HardwareRequirement& requirement) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (requirement.requirement_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    requirements_[requirement.requirement_id] = requirement;

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "DO254Compliance: Added requirement " + requirement.requirement_id +
                 " traced from " + requirement.parent_system_requirement_id +
                 " per CR-HW-02");

    return StatusCode::SUCCESS;
}

std::optional<HardwareRequirement> SensorInterfaceBoardDO254Compliance::getRequirement(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = requirements_.find(requirement_id);
    if (it != requirements_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HardwareRequirement> SensorInterfaceBoardDO254Compliance::getBoardRequirements(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareRequirement> result;

    auto board_reqs = board_to_requirements_.find(board_id);
    if (board_reqs != board_to_requirements_.end()) {
        for (const auto& req_id : board_reqs->second) {
            auto req = requirements_.find(req_id);
            if (req != requirements_.end()) {
                result.push_back(req->second);
            }
        }
    }
    return result;
}

std::vector<HardwareRequirement> SensorInterfaceBoardDO254Compliance::getRequirementsByParent(
    const std::string& system_requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareRequirement> result;
    for (const auto& [id, req] : requirements_) {
        if (req.parent_system_requirement_id == system_requirement_id) {
            result.push_back(req);
        }
    }
    return result;
}

StatusCode SensorInterfaceBoardDO254Compliance::linkRequirementToBoard(
    const std::string& board_id,
    const std::string& requirement_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (boards_.find(board_id) == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    if (requirements_.find(requirement_id) == requirements_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    if (compliance_tracker_) {
        const auto tracker_status = compliance_tracker_->addApplicableRequirement(
            board_id, requirement_id);
        if (tracker_status != StatusCode::SUCCESS) {
            return tracker_status;
        }
    }

    auto& board_requirements = board_to_requirements_[board_id];
    if (std::find(board_requirements.begin(), board_requirements.end(), requirement_id) ==
        board_requirements.end()) {
        board_requirements.push_back(requirement_id);
    }

    auto& board_record_requirements = boards_[board_id].requirement_ids;
    if (std::find(board_record_requirements.begin(), board_record_requirements.end(), requirement_id) ==
        board_record_requirements.end()) {
        board_record_requirements.push_back(requirement_id);
    }

    return StatusCode::SUCCESS;
}

// ============================================================================
// Design Artifact Management
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::addDesignArtifact(
    const HardwareDesignArtifact& artifact) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    artifacts_[artifact.artifact_id] = artifact;
    return StatusCode::SUCCESS;
}

std::optional<HardwareDesignArtifact> SensorInterfaceBoardDO254Compliance::getDesignArtifact(
    const std::string& artifact_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = artifacts_.find(artifact_id);
    if (it != artifacts_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HardwareDesignArtifact>
SensorInterfaceBoardDO254Compliance::getArtifactsForRequirement(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareDesignArtifact> result;
    for (const auto& [id, artifact] : artifacts_) {
        auto& reqs = artifact.implements_requirements;
        if (std::find(reqs.begin(), reqs.end(), requirement_id) != reqs.end()) {
            result.push_back(artifact);
        }
    }
    return result;
}

StatusCode SensorInterfaceBoardDO254Compliance::linkArtifactToBoard(
    const std::string& board_id,
    const std::string& artifact_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (boards_.find(board_id) == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    board_to_artifacts_[board_id].push_back(artifact_id);
    boards_[board_id].design_artifact_ids.push_back(artifact_id);

    return StatusCode::SUCCESS;
}

// ============================================================================
// Verification Management (CR-HW-03)
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::addVerificationResult(
    const HardwareVerificationResult& result) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    verification_results_[result.result_id] = result;

    // Update requirement verification status
    auto req = requirements_.find(result.requirement_id);
    if (req != requirements_.end()) {
        req->second.is_verified = result.passed;
        req->second.verification_evidence_id = result.result_id;
    }

    // Notify on verification failure
    if (!result.passed && verification_failure_callback_) {
        verification_failure_callback_("", result.requirement_id, result.deviation_analysis);
    }

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "DO254Compliance: Verification result " + result.result_id +
                 " for requirement " + result.requirement_id +
                 ": " + (result.passed ? "PASSED" : "FAILED") +
                 " per CR-HW-03");

    return StatusCode::SUCCESS;
}

std::optional<HardwareVerificationResult>
SensorInterfaceBoardDO254Compliance::getVerificationResult(
    const std::string& result_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = verification_results_.find(result_id);
    if (it != verification_results_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HardwareVerificationResult>
SensorInterfaceBoardDO254Compliance::getVerificationResultsForRequirement(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareVerificationResult> result;
    for (const auto& [id, vr] : verification_results_) {
        if (vr.requirement_id == requirement_id) {
            result.push_back(vr);
        }
    }
    return result;
}

std::vector<HardwareVerificationResult>
SensorInterfaceBoardDO254Compliance::getVerificationResultsForBoard(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareVerificationResult> result;

    auto board_verifs = board_to_verifications_.find(board_id);
    if (board_verifs != board_to_verifications_.end()) {
        for (const auto& verif_id : board_verifs->second) {
            auto verif = verification_results_.find(verif_id);
            if (verif != verification_results_.end()) {
                result.push_back(verif->second);
            }
        }
    }
    return result;
}

StatusCode SensorInterfaceBoardDO254Compliance::updateRequirementVerificationStatus(
    const std::string& requirement_id,
    bool is_verified,
    const std::string& evidence_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = requirements_.find(requirement_id);
    if (it == requirements_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.is_verified = is_verified;
    it->second.verification_evidence_id = evidence_id;

    return StatusCode::SUCCESS;
}

// ============================================================================
// Configuration Management
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::establishBaseline(
    const ConfigurationManagementRecord& record) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    baselines_[record.baseline_id] = record;
    return StatusCode::SUCCESS;
}

std::optional<ConfigurationManagementRecord>
SensorInterfaceBoardDO254Compliance::getCurrentBaseline(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        return std::nullopt;
    }

    auto baseline_it = baselines_.find(board_it->second.current_baseline_id);
    if (baseline_it != baselines_.end()) {
        return baseline_it->second;
    }
    return std::nullopt;
}

std::string SensorInterfaceBoardDO254Compliance::recordConfigurationChange(
    const std::string& board_id,
    const std::string& change_description,
    const std::string& change_rationale) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::string change_id = generateUniqueId("CHG");
    auto now = std::chrono::system_clock::now();

    change_history_.emplace_back(board_id, change_description, change_rationale, now);

    return change_id;
}

// ============================================================================
// Compliance Assessment
// ============================================================================

HardwareComplianceStatus SensorInterfaceBoardDO254Compliance::assessBoardCompliance(
    const std::string& board_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = boards_.find(board_id);
    if (it == boards_.end()) {
        return HardwareComplianceStatus::NON_COMPLIANT;
    }

    auto& board = it->second;

    // Check requirements traceability
    auto trace_issues = validateRequirementsTraceability(board_id);

    // Check design verification
    auto verif_issues = validateDesignVerification(board_id);

    // Calculate compliance percentage
    board.compliance_percentage = calculateBoardCompliancePercentage(board_id);

    // Determine overall status
    HardwareComplianceStatus old_status = board.compliance_status;
    HardwareComplianceStatus new_status;

    if (trace_issues.empty() && verif_issues.empty() &&
        board.compliance_percentage >= 100.0) {
        new_status = HardwareComplianceStatus::COMPLIANT;
    } else if (board.compliance_percentage >= 75.0) {
        new_status = HardwareComplianceStatus::PARTIALLY_COMPLIANT;
    } else if (board.compliance_percentage >= 25.0) {
        new_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    } else {
        new_status = HardwareComplianceStatus::NON_COMPLIANT;
    }

    board.compliance_status = new_status;
    board.last_verification_date = std::chrono::system_clock::now();

    // Notify callback if status changed
    if (old_status != new_status && compliance_callback_) {
        compliance_callback_(board_id, old_status, new_status);
    }

    // Update global tracker
    if (compliance_tracker_) {
        compliance_tracker_->updateComponentCompliance(board_id, new_status);
    }

    return new_status;
}

bool SensorInterfaceBoardDO254Compliance::checkDALCompliance(
    const std::string& board_id,
    HardwareDAL required_dal) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = boards_.find(board_id);
    if (it == boards_.end()) {
        return false;
    }

    // Check if board DAL meets or exceeds required DAL
    // (LEVEL_A is highest, LEVEL_E is lowest)
    return static_cast<int>(it->second.assigned_dal) <=
           static_cast<int>(required_dal);
}

std::vector<std::string> SensorInterfaceBoardDO254Compliance::validateRequirementsTraceability(
    const std::string& board_id) const {

    // Note: No mutex lock here as caller should hold it
    std::vector<std::string> issues;

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        issues.push_back("Board not found: " + board_id);
        return issues;
    }

    auto reqs_it = board_to_requirements_.find(board_id);
    if (reqs_it == board_to_requirements_.end() || reqs_it->second.empty()) {
        issues.push_back("CR-HW-02 Violation: No requirements linked to board " + board_id);
        return issues;
    }

    // Check each requirement has parent system requirement trace
    for (const auto& req_id : reqs_it->second) {
        auto req_it = requirements_.find(req_id);
        if (req_it != requirements_.end()) {
            if (req_it->second.parent_system_requirement_id.empty()) {
                issues.push_back("CR-HW-02 Violation: Requirement " + req_id +
                               " missing parent system requirement trace");
            }
        }
    }

    return issues;
}

std::vector<std::string> SensorInterfaceBoardDO254Compliance::validateDesignVerification(
    const std::string& board_id) const {

    // Note: No mutex lock here as caller should hold it
    std::vector<std::string> issues;

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        issues.push_back("Board not found: " + board_id);
        return issues;
    }

    // Check all requirements have verification results
    auto reqs_it = board_to_requirements_.find(board_id);
    if (reqs_it == board_to_requirements_.end()) {
        return issues;
    }

    for (const auto& req_id : reqs_it->second) {
        auto req_it = requirements_.find(req_id);
        if (req_it != requirements_.end() && !req_it->second.is_verified) {
            issues.push_back("CR-HW-03 Violation: Requirement " + req_id +
                           " not verified");
        }
    }

    return issues;
}

DO254ComplianceSummary SensorInterfaceBoardDO254Compliance::getComplianceSummary() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    DO254ComplianceSummary summary{};

    summary.total_boards = boards_.size();

    for (const auto& [id, board] : boards_) {
        if (board.assigned_dal == HardwareDAL::LEVEL_A) {
            summary.dal_a_boards++;
        } else if (board.assigned_dal == HardwareDAL::LEVEL_B) {
            summary.dal_b_boards++;
        }

        switch (board.compliance_status) {
            case HardwareComplianceStatus::COMPLIANT:
                summary.compliant_boards++;
                break;
            case HardwareComplianceStatus::PARTIALLY_COMPLIANT:
                summary.partially_compliant_boards++;
                break;
            case HardwareComplianceStatus::NON_COMPLIANT:
                summary.non_compliant_boards++;
                break;
            default:
                break;
        }
    }

    // Requirements statistics
    summary.total_requirements = requirements_.size();
    for (const auto& [id, req] : requirements_) {
        if (req.is_verified) {
            summary.verified_requirements++;
        } else {
            summary.pending_verification++;
        }
    }

    if (summary.total_requirements > 0) {
        summary.requirements_coverage_percent =
            (static_cast<double>(summary.verified_requirements) /
             static_cast<double>(summary.total_requirements)) * 100.0;
    }

    // Verification statistics
    summary.total_verification_activities = verification_results_.size();
    for (const auto& [id, result] : verification_results_) {
        if (result.passed) {
            summary.passed_verifications++;
        } else {
            summary.failed_verifications++;
        }
    }

    // Certification readiness
    summary.certification_ready = (summary.compliant_boards == summary.total_boards) &&
                                  (summary.verified_requirements == summary.total_requirements) &&
                                  (summary.failed_verifications == 0);

    if (summary.certification_ready) {
        summary.certification_status = "Ready for certification";
    } else {
        summary.certification_status = "Not ready - see remaining activities";

        if (summary.non_compliant_boards > 0) {
            summary.remaining_activities.push_back(
                "Address " + std::to_string(summary.non_compliant_boards) +
                " non-compliant boards");
        }
        if (summary.pending_verification > 0) {
            summary.remaining_activities.push_back(
                "Complete verification for " + std::to_string(summary.pending_verification) +
                " requirements");
        }
        if (summary.failed_verifications > 0) {
            summary.remaining_activities.push_back(
                "Resolve " + std::to_string(summary.failed_verifications) +
                " failed verifications");
        }
    }

    return summary;
}

// ============================================================================
// Certification Support
// ============================================================================

StatusCode SensorInterfaceBoardDO254Compliance::generateHardwareAccomplishmentSummary(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    const auto& board = board_it->second;

    file << "# Hardware Accomplishment Summary (HAS)\n";
    file << "## DO-254 Compliance Document\n\n";
    file << "### Board Information\n";
    file << "- Board ID: " << board.board_id << "\n";
    file << "- Board Name: " << board.board_name << "\n";
    file << "- Part Number: " << board.part_number << "\n";
    file << "- Hardware Revision: " << board.hardware_revision << "\n";
    file << "- Assigned DAL: " << dalToString(board.assigned_dal) << "\n";
    file << "- Current Phase: " << phaseToString(board.current_phase) << "\n";
    file << "- Compliance Status: " << complianceStatusToString(board.compliance_status) << "\n";
    file << "- Compliance Percentage: " << std::fixed << std::setprecision(1)
         << board.compliance_percentage << "%\n\n";

    file << "### Requirements Compliance (CR-HW-02)\n";
    file << "| Requirement ID | Title | Verified | Evidence |\n";
    file << "|---------------|-------|----------|----------|\n";

    auto board_reqs = board_to_requirements_.find(board_id);
    if (board_reqs != board_to_requirements_.end()) {
        for (const auto& req_id : board_reqs->second) {
            auto req = requirements_.find(req_id);
            if (req != requirements_.end()) {
                file << "| " << req_id
                     << " | " << req->second.title
                     << " | " << (req->second.is_verified ? "Yes" : "No")
                     << " | " << req->second.verification_evidence_id
                     << " |\n";
            }
        }
    }

    file << "\n### Verification Results (CR-HW-03)\n";
    file << "| Result ID | Method | Passed | Date |\n";
    file << "|-----------|--------|--------|------|\n";

    auto board_verifs = board_to_verifications_.find(board_id);
    if (board_verifs != board_to_verifications_.end()) {
        for (const auto& verif_id : board_verifs->second) {
            auto verif = verification_results_.find(verif_id);
            if (verif != verification_results_.end()) {
                file << "| " << verif_id
                     << " | " << verificationMethodToString(verif->second.method)
                     << " | " << (verif->second.passed ? "Yes" : "No")
                     << " | " << formatTimestamp(verif->second.execution_date)
                     << " |\n";
            }
        }
    }

    file << "\n### Requirement Traces\n";
    file << "This document satisfies the following system requirements:\n";
    file << "- SR-SIF-03: Hardware boards interfacing with sensors shall align "
            "with DO-254 guidelines\n";
    file << "- CR-HW-01: Custom hardware boards shall align with DO-254 Level A/B\n";
    file << "- CR-HW-02: Hardware requirements traceable to system requirements\n";
    file << "- CR-HW-03: Hardware design verification demonstrates compliance\n";

    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "DO254Compliance: Generated HAS for board " + board_id);

    return StatusCode::SUCCESS;
}

StatusCode SensorInterfaceBoardDO254Compliance::generateRequirementsTraceabilityMatrix(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "# Requirements Traceability Matrix\n";
    file << "## DO-254 Compliance - CR-HW-02\n\n";
    file << "| HW Req ID | System Req ID | Design Artifact | Verification | Status |\n";
    file << "|-----------|---------------|-----------------|--------------|--------|\n";

    auto board_reqs = board_to_requirements_.find(board_id);
    if (board_reqs != board_to_requirements_.end()) {
        for (const auto& req_id : board_reqs->second) {
            auto req = requirements_.find(req_id);
            if (req != requirements_.end()) {
                // Find design artifacts
                std::string artifact_ids;
                for (const auto& [art_id, art] : artifacts_) {
                    auto& impl = art.implements_requirements;
                    if (std::find(impl.begin(), impl.end(), req_id) != impl.end()) {
                        if (!artifact_ids.empty()) artifact_ids += ", ";
                        artifact_ids += art_id;
                    }
                }

                file << "| " << req_id
                     << " | " << req->second.parent_system_requirement_id
                     << " | " << artifact_ids
                     << " | " << req->second.verification_evidence_id
                     << " | " << (req->second.is_verified ? "Verified" : "Pending")
                     << " |\n";
            }
        }
    }

    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SensorInterfaceBoardDO254Compliance::generateVerificationStatusReport(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto board_it = boards_.find(board_id);
    if (board_it == boards_.end()) {
        return StatusCode::NOT_FOUND;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "# Verification Status Report\n";
    file << "## DO-254 Compliance - CR-HW-03\n\n";

    size_t total = 0, passed = 0, failed = 0;

    auto board_verifs = board_to_verifications_.find(board_id);
    if (board_verifs != board_to_verifications_.end()) {
        for (const auto& verif_id : board_verifs->second) {
            auto verif = verification_results_.find(verif_id);
            if (verif != verification_results_.end()) {
                total++;
                if (verif->second.passed) {
                    passed++;
                } else {
                    failed++;
                }
            }
        }
    }

    file << "### Summary\n";
    file << "- Total Verifications: " << total << "\n";
    file << "- Passed: " << passed << "\n";
    file << "- Failed: " << failed << "\n";
    file << "- Pass Rate: " << (total > 0 ? (100.0 * passed / total) : 0.0) << "%\n\n";

    file << "### Detailed Results\n";
    if (board_verifs != board_to_verifications_.end()) {
        for (const auto& verif_id : board_verifs->second) {
            auto verif = verification_results_.find(verif_id);
            if (verif != verification_results_.end()) {
                file << "#### " << verif_id << "\n";
                file << "- Requirement: " << verif->second.requirement_id << "\n";
                file << "- Method: " << verificationMethodToString(verif->second.method) << "\n";
                file << "- Result: " << (verif->second.passed ? "PASSED" : "FAILED") << "\n";
                if (!verif->second.passed) {
                    file << "- Deviation: " << verif->second.deviation_analysis << "\n";
                }
                file << "\n";
            }
        }
    }

    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SensorInterfaceBoardDO254Compliance::generateCertificationEvidencePackage(
    const std::string& board_id,
    const std::string& output_directory) {

    // Generate all certification documents
    auto status = generateHardwareAccomplishmentSummary(
        board_id, output_directory + "/HAS_" + board_id + ".md");
    if (status != StatusCode::SUCCESS) return status;

    status = generateRequirementsTraceabilityMatrix(
        board_id, output_directory + "/RTM_" + board_id + ".md");
    if (status != StatusCode::SUCCESS) return status;

    status = generateVerificationStatusReport(
        board_id, output_directory + "/VSR_" + board_id + ".md");
    if (status != StatusCode::SUCCESS) return status;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "DO254Compliance: Generated certification evidence package for " + board_id);

    return StatusCode::SUCCESS;
}

std::string SensorInterfaceBoardDO254Compliance::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream report;

    report << "==============================================================\n";
    report << "   DO-254 HARDWARE COMPLIANCE REPORT - SENSOR INTERFACE BOARDS\n";
    report << "   Requirements: SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03\n";
    report << "==============================================================\n\n";

    auto summary = getComplianceSummary();

    report << "OVERALL STATUS: "
           << (summary.certification_ready ? "CERTIFICATION READY" : "NOT READY") << "\n\n";

    report << "BOARD STATISTICS:\n";
    report << "  Total Boards: " << summary.total_boards << "\n";
    report << "  DAL A Boards: " << summary.dal_a_boards << "\n";
    report << "  DAL B Boards: " << summary.dal_b_boards << "\n";
    report << "  Compliant: " << summary.compliant_boards << "\n";
    report << "  Partially Compliant: " << summary.partially_compliant_boards << "\n";
    report << "  Non-Compliant: " << summary.non_compliant_boards << "\n\n";

    report << "REQUIREMENTS COVERAGE (CR-HW-02):\n";
    report << "  Total Requirements: " << summary.total_requirements << "\n";
    report << "  Verified: " << summary.verified_requirements << "\n";
    report << "  Pending: " << summary.pending_verification << "\n";
    report << "  Coverage: " << std::fixed << std::setprecision(1)
           << summary.requirements_coverage_percent << "%\n\n";

    report << "VERIFICATION STATUS (CR-HW-03):\n";
    report << "  Total Activities: " << summary.total_verification_activities << "\n";
    report << "  Passed: " << summary.passed_verifications << "\n";
    report << "  Failed: " << summary.failed_verifications << "\n\n";

    if (!summary.remaining_activities.empty()) {
        report << "REMAINING ACTIVITIES:\n";
        for (const auto& activity : summary.remaining_activities) {
            report << "  - " << activity << "\n";
        }
        report << "\n";
    }

    report << "REGISTERED BOARDS:\n";
    for (const auto& [id, board] : boards_) {
        report << "  " << id << ":\n";
        report << "    Name: " << board.board_name << "\n";
        report << "    Type: " << boardTypeToString(board.board_type) << "\n";
        report << "    DAL: " << dalToString(board.assigned_dal) << "\n";
        report << "    Status: " << complianceStatusToString(board.compliance_status) << "\n";
        report << "    Compliance: " << std::fixed << std::setprecision(1)
               << board.compliance_percentage << "%\n\n";
    }

    return report.str();
}

// ============================================================================
// Callbacks
// ============================================================================

void SensorInterfaceBoardDO254Compliance::setComplianceStatusCallback(
    std::function<void(const std::string&, HardwareComplianceStatus,
                      HardwareComplianceStatus)> callback) {
    compliance_callback_ = std::move(callback);
}

void SensorInterfaceBoardDO254Compliance::setVerificationFailureCallback(
    std::function<void(const std::string&, const std::string&,
                      const std::string&)> callback) {
    verification_failure_callback_ = std::move(callback);
}

// ============================================================================
// Helper Methods
// ============================================================================

double SensorInterfaceBoardDO254Compliance::calculateBoardCompliancePercentage(
    const std::string& board_id) const {

    auto reqs_it = board_to_requirements_.find(board_id);
    if (reqs_it == board_to_requirements_.end() || reqs_it->second.empty()) {
        return 0.0;
    }

    size_t verified_count = 0;
    for (const auto& req_id : reqs_it->second) {
        auto req_it = requirements_.find(req_id);
        if (req_it != requirements_.end() && req_it->second.is_verified) {
            verified_count++;
        }
    }

    return (static_cast<double>(verified_count) /
            static_cast<double>(reqs_it->second.size())) * 100.0;
}

std::vector<std::string> SensorInterfaceBoardDO254Compliance::getUnverifiedRequirements(
    const std::string& board_id) const {

    std::vector<std::string> result;

    auto reqs_it = board_to_requirements_.find(board_id);
    if (reqs_it != board_to_requirements_.end()) {
        for (const auto& req_id : reqs_it->second) {
            auto req_it = requirements_.find(req_id);
            if (req_it != requirements_.end() && !req_it->second.is_verified) {
                result.push_back(req_id);
            }
        }
    }
    return result;
}

std::string SensorInterfaceBoardDO254Compliance::generateUniqueId(
    const std::string& prefix) const {

    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(10000, 99999);

    auto now = std::chrono::system_clock::now();
    auto epoch = now.time_since_epoch();
    auto seconds = std::chrono::duration_cast<std::chrono::seconds>(epoch).count();

    std::ostringstream oss;
    oss << prefix << "-" << seconds << "-" << dis(gen);
    return oss.str();
}

std::string SensorInterfaceBoardDO254Compliance::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::ostringstream oss;
    oss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return oss.str();
}

std::string SensorInterfaceBoardDO254Compliance::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "Level A";
        case HardwareDAL::LEVEL_B: return "Level B";
        case HardwareDAL::LEVEL_C: return "Level C";
        case HardwareDAL::LEVEL_D: return "Level D";
        case HardwareDAL::LEVEL_E: return "Level E";
        default: return "Unknown";
    }
}

std::string SensorInterfaceBoardDO254Compliance::phaseToString(
    DO254LifecyclePhase phase) const {

    switch (phase) {
        case DO254LifecyclePhase::PLANNING: return "Planning";
        case DO254LifecyclePhase::REQUIREMENTS_CAPTURE: return "Requirements Capture";
        case DO254LifecyclePhase::CONCEPTUAL_DESIGN: return "Conceptual Design";
        case DO254LifecyclePhase::DETAILED_DESIGN: return "Detailed Design";
        case DO254LifecyclePhase::IMPLEMENTATION: return "Implementation";
        case DO254LifecyclePhase::VERIFICATION: return "Verification";
        case DO254LifecyclePhase::PRODUCTION: return "Production Transition";
        case DO254LifecyclePhase::OPERATION: return "Operation";
        default: return "Unknown";
    }
}

std::string SensorInterfaceBoardDO254Compliance::verificationMethodToString(
    DO254VerificationMethod method) const {

    switch (method) {
        case DO254VerificationMethod::ANALYSIS: return "Analysis";
        case DO254VerificationMethod::SIMULATION: return "Simulation";
        case DO254VerificationMethod::TEST: return "Test";
        case DO254VerificationMethod::INSPECTION: return "Inspection";
        case DO254VerificationMethod::REVIEW: return "Review";
        case DO254VerificationMethod::FORMAL_VERIFICATION: return "Formal Verification";
        default: return "Unknown";
    }
}

std::string SensorInterfaceBoardDO254Compliance::boardTypeToString(
    SensorInterfaceBoardType type) const {

    switch (type) {
        case SensorInterfaceBoardType::AIR_DATA_INTERFACE: return "Air Data Interface";
        case SensorInterfaceBoardType::INERTIAL_INTERFACE: return "Inertial Interface";
        case SensorInterfaceBoardType::AOA_INTERFACE: return "AoA Interface";
        case SensorInterfaceBoardType::GPS_GNSS_INTERFACE: return "GPS/GNSS Interface";
        case SensorInterfaceBoardType::RADIO_ALTIMETER_INTERFACE: return "Radio Altimeter Interface";
        case SensorInterfaceBoardType::WEATHER_RADAR_INTERFACE: return "Weather Radar Interface";
        case SensorInterfaceBoardType::MULTI_SENSOR_INTERFACE: return "Multi-Sensor Interface";
        case SensorInterfaceBoardType::ANALOG_SIGNAL_CONDITIONING: return "Analog Signal Conditioning";
        case SensorInterfaceBoardType::DIGITAL_INTERFACE_CONTROLLER: return "Digital Interface Controller";
        case SensorInterfaceBoardType::ARINC_429_INTERFACE: return "ARINC 429 Interface";
        case SensorInterfaceBoardType::CAN_INTERFACE: return "CAN Interface";
        case SensorInterfaceBoardType::CUSTOM_INTERFACE: return "Custom Interface";
        default: return "Unknown";
    }
}

std::string SensorInterfaceBoardDO254Compliance::complianceStatusToString(
    HardwareComplianceStatus status) const {

    switch (status) {
        case HardwareComplianceStatus::COMPLIANT: return "Compliant";
        case HardwareComplianceStatus::PARTIALLY_COMPLIANT: return "Partially Compliant";
        case HardwareComplianceStatus::NON_COMPLIANT: return "Non-Compliant";
        case HardwareComplianceStatus::PENDING_VERIFICATION: return "Pending Verification";
        case HardwareComplianceStatus::NOT_APPLICABLE: return "Not Applicable";
        default: return "Unknown";
    }
}

// ============================================================================
// Factory Implementation
// ============================================================================

std::unique_ptr<SensorInterfaceBoardDO254Compliance>
SensorInterfaceBoardDO254Factory::createDALACompliance() {

    auto compliance = std::make_unique<SensorInterfaceBoardDO254Compliance>();

    auto tracker = std::shared_ptr<HardwareComplianceTracker>(
        HardwareComplianceTrackerFactory::createSafetyCriticalTracker().release());
    compliance->initialize(tracker);

    return compliance;
}

std::unique_ptr<SensorInterfaceBoardDO254Compliance>
SensorInterfaceBoardDO254Factory::createDALBCompliance() {

    auto compliance = std::make_unique<SensorInterfaceBoardDO254Compliance>();

    auto tracker = std::shared_ptr<HardwareComplianceTracker>(
        HardwareComplianceTrackerFactory::createStandardTracker().release());
    compliance->initialize(tracker);

    return compliance;
}

SensorInterfaceBoardRecord SensorInterfaceBoardDO254Factory::createStandardBoardRecord(
    SensorInterfaceBoardType board_type,
    const std::string& board_id,
    const std::string& part_number) {

    SensorInterfaceBoardRecord record;
    record.board_id = board_id;
    record.part_number = part_number;
    record.board_type = board_type;
    record.compliance_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    record.current_phase = DO254LifecyclePhase::PLANNING;
    record.compliance_percentage = 0.0;
    record.do160g_qualified = false;

    // Assign default names and DAL based on board type
    switch (board_type) {
        case SensorInterfaceBoardType::AIR_DATA_INTERFACE:
            record.board_name = "Air Data Sensor Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_A;
            record.failure_condition_category = "catastrophic";
            record.dal_justification = "Loss of air data can lead to loss of aircraft control";
            break;

        case SensorInterfaceBoardType::INERTIAL_INTERFACE:
            record.board_name = "Inertial Measurement Unit Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_A;
            record.failure_condition_category = "catastrophic";
            record.dal_justification = "Loss of attitude reference can lead to spatial disorientation";
            break;

        case SensorInterfaceBoardType::AOA_INTERFACE:
            record.board_name = "Angle of Attack Sensor Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_A;
            record.failure_condition_category = "catastrophic";
            record.dal_justification = "Erroneous AoA data can lead to stall protection failure";
            break;

        case SensorInterfaceBoardType::GPS_GNSS_INTERFACE:
            record.board_name = "GPS/GNSS Receiver Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_B;
            record.failure_condition_category = "hazardous";
            record.dal_justification = "Loss of GPS affects navigation but INS provides backup";
            break;

        case SensorInterfaceBoardType::RADIO_ALTIMETER_INTERFACE:
            record.board_name = "Radio Altimeter Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_A;
            record.failure_condition_category = "catastrophic";
            record.dal_justification = "Erroneous RA data during approach can cause CFIT";
            break;

        case SensorInterfaceBoardType::WEATHER_RADAR_INTERFACE:
            record.board_name = "Weather Radar Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_B;
            record.failure_condition_category = "hazardous";
            record.dal_justification = "Loss of weather radar requires route modification";
            break;

        default:
            record.board_name = "Sensor Interface Board";
            record.assigned_dal = HardwareDAL::LEVEL_B;
            record.failure_condition_category = "hazardous";
            record.dal_justification = "Default DAL B assignment pending safety assessment";
            break;
    }

    return record;
}

void SensorInterfaceBoardDO254Factory::addStandardRequirements(
    SensorInterfaceBoardDO254Compliance& compliance,
    SensorInterfaceBoardType board_type,
    const std::string& board_id) {

    std::string prefix = "HW-" + board_id + "-";

    // Add common requirements traced to SR-SIF-03
    HardwareRequirement signal_integrity;
    signal_integrity.requirement_id = prefix + "001";
    signal_integrity.title = "Signal Integrity";
    signal_integrity.description = "The hardware shall maintain signal integrity "
                                   "with minimum 90% quality under all operating conditions";
    signal_integrity.parent_system_requirement_id = "SR-SIF-03";
    signal_integrity.dal_level = HardwareDAL::LEVEL_A;
    signal_integrity.verification_method = "Test";
    signal_integrity.acceptance_criteria = "Signal quality >= 90% in all tests";
    signal_integrity.is_verified = false;
    compliance.addRequirement(signal_integrity);
    compliance.linkRequirementToBoard(board_id, signal_integrity.requirement_id);

    HardwareRequirement timing;
    timing.requirement_id = prefix + "002";
    timing.title = "Timing Compliance";
    timing.description = "The hardware shall meet timing requirements with "
                         "maximum jitter of 50ns";
    timing.parent_system_requirement_id = "SR-SIF-03";
    timing.dal_level = HardwareDAL::LEVEL_A;
    timing.verification_method = "Test";
    timing.acceptance_criteria = "Jitter <= 50ns in all timing tests";
    timing.is_verified = false;
    compliance.addRequirement(timing);
    compliance.linkRequirementToBoard(board_id, timing.requirement_id);

    HardwareRequirement bit;
    bit.requirement_id = prefix + "003";
    bit.title = "Built-In Test";
    bit.description = "The hardware shall implement POST, CBIT, and IBIT "
                      "capabilities per DO-254";
    bit.parent_system_requirement_id = "SR-SIF-04";
    bit.dal_level = HardwareDAL::LEVEL_A;
    bit.verification_method = "Test";
    bit.acceptance_criteria = "All BIT modes execute successfully";
    bit.is_verified = false;
    compliance.addRequirement(bit);
    compliance.linkRequirementToBoard(board_id, bit.requirement_id);

    HardwareRequirement env_qual;
    env_qual.requirement_id = prefix + "004";
    env_qual.title = "Environmental Qualification";
    env_qual.description = "The hardware shall be qualified to DO-160G requirements";
    env_qual.parent_system_requirement_id = "SR-SIF-03";
    env_qual.dal_level = HardwareDAL::LEVEL_A;
    env_qual.verification_method = "Test";
    env_qual.acceptance_criteria = "Pass all DO-160G environmental tests";
    env_qual.is_verified = false;
    compliance.addRequirement(env_qual);
    compliance.linkRequirementToBoard(board_id, env_qual.requirement_id);
}

} // namespace hardware
} // namespace ap
