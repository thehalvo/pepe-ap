#include "hardware_design_review_records_generator.h"
#include "logger.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <random>
#include <cmath>

namespace ap {
namespace hardware {

// ============================================================================
// HardwareDesignReviewRecordsGenerator Implementation
// ============================================================================

HardwareDesignReviewRecordsGenerator::HardwareDesignReviewRecordsGenerator()
    : initialized_(false),
      next_review_id_(1),
      next_finding_id_(1),
      next_action_id_(1) {
}

HardwareDesignReviewRecordsGenerator::~HardwareDesignReviewRecordsGenerator() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode HardwareDesignReviewRecordsGenerator::initialize(
    const ReviewRecordsConfig& config,
    std::shared_ptr<SensorInterfaceBoardDO254Compliance> compliance) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;
    compliance_manager_ = compliance;

    // Initialize default checklist templates
    initializeDefaultChecklists();

    initialized_ = true;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "HardwareDesignReviewRecordsGenerator: Initialized for DO-254 design review "
                "records automation per CR-HW-01/CR-HW-02/CR-HW-03");

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::shutdown() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    reviews_.clear();
    findings_.clear();
    action_items_.clear();
    checklist_templates_.clear();
    board_to_reviews_.clear();
    type_to_reviews_.clear();
    review_to_findings_.clear();
    review_to_actions_.clear();

    compliance_manager_.reset();
    initialized_ = false;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "HardwareDesignReviewRecordsGenerator: Shutdown complete");

    return StatusCode::SUCCESS;
}

// ============================================================================
// Checklist Template Management
// ============================================================================

StatusCode HardwareDesignReviewRecordsGenerator::registerChecklistTemplate(
    const ReviewChecklistTemplate& checklist_template) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    checklist_templates_[checklist_template.template_id] = checklist_template;

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "Registered checklist template: " + checklist_template.template_name);

    return StatusCode::SUCCESS;
}

std::optional<ReviewChecklistTemplate> HardwareDesignReviewRecordsGenerator::getChecklistTemplate(
    HardwareDesignReviewType review_type,
    HardwareDAL dal) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::string template_key = reviewTypeToString(review_type) + "_" + dalToString(dal);

    auto it = checklist_templates_.find(template_key);
    if (it != checklist_templates_.end()) {
        return it->second;
    }

    return std::nullopt;
}

ReviewChecklistTemplate HardwareDesignReviewRecordsGenerator::generateDefaultChecklistTemplate(
    HardwareDesignReviewType review_type,
    HardwareDAL dal) {

    ReviewChecklistTemplate tmpl;
    tmpl.template_id = reviewTypeToString(review_type) + "_" + dalToString(dal);
    tmpl.review_type = review_type;
    tmpl.template_name = reviewTypeToString(review_type) + " Checklist for " + dalToString(dal);
    tmpl.version = "1.0.0";
    tmpl.minimum_dal = dal;
    tmpl.effective_date = std::chrono::system_clock::now();
    tmpl.approved_by = "DO-254 Process Owner";

    switch (review_type) {
        case HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW:
            tmpl.items = generateHRRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW:
            tmpl.items = generateHCDRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW:
            tmpl.items = generateHDDRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW:
            tmpl.items = generateHIRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW:
            tmpl.items = generateHVRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_CONFIGURATION_MGMT_REVIEW:
            tmpl.items = generateHCMRChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_PROCESS_ASSURANCE_REVIEW:
            tmpl.items = generateHPARChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_SAFETY_ASSESSMENT_REVIEW:
            tmpl.items = generateHSARChecklist(dal);
            break;
        case HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW:
            tmpl.items = generateHCRChecklist(dal);
            break;
    }

    return tmpl;
}

StatusCode HardwareDesignReviewRecordsGenerator::initializeDefaultChecklists() {
    // Generate default checklists for DAL A and DAL B
    std::vector<HardwareDAL> dals = {HardwareDAL::LEVEL_A, HardwareDAL::LEVEL_B};
    std::vector<HardwareDesignReviewType> types = {
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW,
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW,
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        HardwareDesignReviewType::HARDWARE_CONFIGURATION_MGMT_REVIEW,
        HardwareDesignReviewType::HARDWARE_PROCESS_ASSURANCE_REVIEW,
        HardwareDesignReviewType::HARDWARE_SAFETY_ASSESSMENT_REVIEW,
        HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW
    };

    for (const auto& dal : dals) {
        for (const auto& type : types) {
            auto tmpl = generateDefaultChecklistTemplate(type, dal);
            checklist_templates_[tmpl.template_id] = tmpl;
        }
    }

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Initialized " + std::to_string(checklist_templates_.size()) +
                " default review checklist templates");

    return StatusCode::SUCCESS;
}

// ============================================================================
// Review Record Creation
// ============================================================================

HardwareDesignReviewRecord HardwareDesignReviewRecordsGenerator::createReviewRecord(
    HardwareDesignReviewType review_type,
    const std::string& board_id,
    HardwareDAL dal,
    const std::string& title) {

    HardwareDesignReviewRecord record;
    record.review_id = generateUniqueId("HW-REV");
    record.review_type = review_type;
    record.status = ReviewStatus::PLANNED;
    record.board_id = board_id;
    record.dal_level = dal;
    record.title = title;
    record.description = "DO-254 " + reviewTypeToString(review_type) + " for " + board_id;
    record.purpose = "Verify compliance with DO-254 objectives for " + dalToString(dal);
    record.scope = "All hardware design artifacts for " + board_id;
    record.created_date = std::chrono::system_clock::now();
    record.modified_date = record.created_date;
    record.created_by = "HardwareDesignReviewRecordsGenerator";
    record.review_passed = false;
    record.total_checklist_items = 0;
    record.passed_items = 0;
    record.failed_items = 0;
    record.not_reviewed_items = 0;
    record.checklist_completion_rate = 0.0;

    // Set lifecycle phase based on review type
    switch (review_type) {
        case HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW:
            record.lifecycle_phase = DO254LifecyclePhase::REQUIREMENTS_CAPTURE;
            break;
        case HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW:
            record.lifecycle_phase = DO254LifecyclePhase::CONCEPTUAL_DESIGN;
            break;
        case HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW:
            record.lifecycle_phase = DO254LifecyclePhase::DETAILED_DESIGN;
            break;
        case HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW:
            record.lifecycle_phase = DO254LifecyclePhase::IMPLEMENTATION;
            break;
        case HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW:
            record.lifecycle_phase = DO254LifecyclePhase::VERIFICATION;
            break;
        default:
            record.lifecycle_phase = DO254LifecyclePhase::VERIFICATION;
            break;
    }

    return record;
}

HardwareDesignReviewRecord HardwareDesignReviewRecordsGenerator::createReviewFromTemplate(
    HardwareDesignReviewType review_type,
    const std::string& board_id,
    HardwareDAL dal,
    const std::vector<std::string>& artifact_ids,
    const std::vector<std::string>& requirement_ids) {

    auto record = createReviewRecord(
        review_type,
        board_id,
        dal,
        reviewTypeToString(review_type) + " for " + board_id);

    record.artifact_ids = artifact_ids;
    record.requirement_ids = requirement_ids;

    // Load checklist template
    std::string template_key = reviewTypeToString(review_type) + "_" + dalToString(dal);
    auto it = checklist_templates_.find(template_key);
    if (it != checklist_templates_.end()) {
        record.checklist_template_id = it->second.template_id;
        record.total_checklist_items = static_cast<int>(it->second.items.size());
        record.not_reviewed_items = record.total_checklist_items;

        // Initialize checklist results
        for (const auto& item : it->second.items) {
            ChecklistItemResult result;
            result.item_id = item.item_id;
            result.checked = false;
            result.passed = false;
            record.checklist_results.push_back(result);
        }
    }

    return record;
}

StatusCode HardwareDesignReviewRecordsGenerator::registerReviewRecord(
    const HardwareDesignReviewRecord& record) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    reviews_[record.review_id] = record;
    board_to_reviews_[record.board_id].push_back(record.review_id);
    type_to_reviews_[record.review_type].push_back(record.review_id);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Registered review record: " + record.review_id +
                " (" + reviewTypeToString(record.review_type) + ")");

    return StatusCode::SUCCESS;
}

std::optional<HardwareDesignReviewRecord> HardwareDesignReviewRecordsGenerator::getReviewRecord(
    const std::string& review_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it != reviews_.end()) {
        return it->second;
    }

    return std::nullopt;
}

std::vector<HardwareDesignReviewRecord> HardwareDesignReviewRecordsGenerator::getReviewsForBoard(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareDesignReviewRecord> result;

    auto it = board_to_reviews_.find(board_id);
    if (it != board_to_reviews_.end()) {
        for (const auto& review_id : it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end()) {
                result.push_back(review_it->second);
            }
        }
    }

    return result;
}

std::vector<HardwareDesignReviewRecord> HardwareDesignReviewRecordsGenerator::getReviewsByType(
    HardwareDesignReviewType review_type) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareDesignReviewRecord> result;

    auto it = type_to_reviews_.find(review_type);
    if (it != type_to_reviews_.end()) {
        for (const auto& review_id : it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end()) {
                result.push_back(review_it->second);
            }
        }
    }

    return result;
}

std::vector<HardwareDesignReviewRecord> HardwareDesignReviewRecordsGenerator::getReviewsByStatus(
    ReviewStatus status) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<HardwareDesignReviewRecord> result;

    for (const auto& [id, record] : reviews_) {
        if (record.status == status) {
            result.push_back(record);
        }
    }

    return result;
}

// ============================================================================
// Review Workflow
// ============================================================================

StatusCode HardwareDesignReviewRecordsGenerator::scheduleReview(
    const std::string& review_id,
    std::chrono::system_clock::time_point scheduled_date,
    const std::string& location,
    const std::string& meeting_link) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.scheduled_date = scheduled_date;
    it->second.location = location;
    it->second.meeting_link = meeting_link;
    it->second.status = ReviewStatus::SCHEDULED;
    it->second.modified_date = std::chrono::system_clock::now();

    notifyReviewStatusChange(review_id, old_status, ReviewStatus::SCHEDULED);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Scheduled review: " + review_id + " for " + formatTimestamp(scheduled_date));

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::addParticipant(
    const std::string& review_id,
    const ReviewParticipant& participant) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.participants.push_back(participant);
    it->second.modified_date = std::chrono::system_clock::now();

    if (participant.role == ReviewParticipantRole::REVIEW_LEAD) {
        it->second.review_lead_id = participant.participant_id;
    }

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "Added participant " + participant.name + " to review " + review_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::removeParticipant(
    const std::string& review_id,
    const std::string& participant_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    auto& participants = it->second.participants;
    participants.erase(
        std::remove_if(participants.begin(), participants.end(),
                       [&participant_id](const ReviewParticipant& p) {
                           return p.participant_id == participant_id;
                       }),
        participants.end());

    it->second.modified_date = std::chrono::system_clock::now();

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::setAgenda(
    const std::string& review_id,
    const std::vector<AgendaItem>& agenda) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.agenda = agenda;
    it->second.modified_date = std::chrono::system_clock::now();

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::startReview(const std::string& review_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.status = ReviewStatus::IN_PROGRESS;
    it->second.actual_start = std::chrono::system_clock::now();
    it->second.modified_date = std::chrono::system_clock::now();

    notifyReviewStatusChange(review_id, old_status, ReviewStatus::IN_PROGRESS);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Started review: " + review_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::recordChecklistResult(
    const std::string& review_id,
    const ChecklistItemResult& result) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Find and update the checklist result
    bool found = false;
    for (auto& existing : it->second.checklist_results) {
        if (existing.item_id == result.item_id) {
            existing = result;
            found = true;
            break;
        }
    }

    if (!found) {
        it->second.checklist_results.push_back(result);
    }

    // Update metrics
    updateReviewMetrics(it->second);
    it->second.modified_date = std::chrono::system_clock::now();

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::completeReview(
    const std::string& review_id,
    bool passed,
    const std::string& outcome_description,
    const std::vector<std::string>& conditions) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.actual_end = std::chrono::system_clock::now();
    it->second.review_passed = passed;
    it->second.review_outcome = outcome_description;
    it->second.conditions = conditions;
    it->second.modified_date = std::chrono::system_clock::now();

    // Determine status based on outstanding actions
    auto action_it = review_to_actions_.find(review_id);
    bool has_open_actions = false;
    if (action_it != review_to_actions_.end()) {
        for (const auto& action_id : action_it->second) {
            auto act_it = action_items_.find(action_id);
            if (act_it != action_items_.end()) {
                if (act_it->second.status == ActionItemStatus::OPEN ||
                    act_it->second.status == ActionItemStatus::IN_PROGRESS) {
                    has_open_actions = true;
                    break;
                }
            }
        }
    }

    if (has_open_actions) {
        it->second.status = ReviewStatus::PENDING_ACTION;
    } else if (passed) {
        it->second.status = ReviewStatus::CLOSED;
    } else {
        it->second.status = ReviewStatus::PENDING_ACTION;
    }

    notifyReviewStatusChange(review_id, old_status, it->second.status);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Completed review: " + review_id +
                " (passed=" + (passed ? "true" : "false") + ")");

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::approveReview(
    const std::string& review_id,
    const std::string& approver_id,
    const std::string& comments) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.approved_by = approver_id;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.approval_comments = comments;
    it->second.modified_date = std::chrono::system_clock::now();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Approved review: " + review_id + " by " + approver_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::closeReview(const std::string& review_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.status = ReviewStatus::CLOSED;
    it->second.modified_date = std::chrono::system_clock::now();

    notifyReviewStatusChange(review_id, old_status, ReviewStatus::CLOSED);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Closed review: " + review_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::cancelReview(
    const std::string& review_id,
    const std::string& reason) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.status = ReviewStatus::CANCELLED;
    it->second.review_outcome = "CANCELLED: " + reason;
    it->second.modified_date = std::chrono::system_clock::now();

    notifyReviewStatusChange(review_id, old_status, ReviewStatus::CANCELLED);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Cancelled review: " + review_id + " (" + reason + ")");

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::updateReviewStatus(
    const std::string& review_id,
    ReviewStatus status) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    ReviewStatus old_status = it->second.status;
    it->second.status = status;
    it->second.modified_date = std::chrono::system_clock::now();

    notifyReviewStatusChange(review_id, old_status, status);

    return StatusCode::SUCCESS;
}

// ============================================================================
// Findings Management
// ============================================================================

std::string HardwareDesignReviewRecordsGenerator::createFinding(
    const std::string& review_id,
    FindingSeverity severity,
    const std::string& title,
    const std::string& description,
    const std::string& identified_by) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    ReviewFinding finding;
    finding.finding_id = generateUniqueId("HW-FND");
    finding.review_id = review_id;
    finding.severity = severity;
    finding.status = FindingStatus::OPEN;
    finding.title = title;
    finding.description = description;
    finding.identified_by = identified_by;
    finding.identified_date = std::chrono::system_clock::now();

    findings_[finding.finding_id] = finding;
    review_to_findings_[review_id].push_back(finding.finding_id);

    // Update review record
    auto review_it = reviews_.find(review_id);
    if (review_it != reviews_.end()) {
        review_it->second.finding_ids.push_back(finding.finding_id);
        review_it->second.modified_date = std::chrono::system_clock::now();
    }

    notifyNewFinding(review_id, finding);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Created finding: " + finding.finding_id + " (" +
                findingSeverityToString(severity) + ": " + title + ")");

    return finding.finding_id;
}

std::optional<ReviewFinding> HardwareDesignReviewRecordsGenerator::getFinding(
    const std::string& finding_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it != findings_.end()) {
        return it->second;
    }

    return std::nullopt;
}

std::vector<ReviewFinding> HardwareDesignReviewRecordsGenerator::getFindingsForReview(
    const std::string& review_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewFinding> result;

    auto it = review_to_findings_.find(review_id);
    if (it != review_to_findings_.end()) {
        for (const auto& finding_id : it->second) {
            auto finding_it = findings_.find(finding_id);
            if (finding_it != findings_.end()) {
                result.push_back(finding_it->second);
            }
        }
    }

    return result;
}

std::vector<ReviewFinding> HardwareDesignReviewRecordsGenerator::getOpenFindingsForBoard(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewFinding> result;

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto findings_it = review_to_findings_.find(review_id);
            if (findings_it != review_to_findings_.end()) {
                for (const auto& finding_id : findings_it->second) {
                    auto finding_it = findings_.find(finding_id);
                    if (finding_it != findings_.end()) {
                        if (finding_it->second.status == FindingStatus::OPEN ||
                            finding_it->second.status == FindingStatus::IN_PROGRESS) {
                            result.push_back(finding_it->second);
                        }
                    }
                }
            }
        }
    }

    return result;
}

StatusCode HardwareDesignReviewRecordsGenerator::assignFinding(
    const std::string& finding_id,
    const std::string& assigned_to,
    std::chrono::system_clock::time_point due_date) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it == findings_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.assigned_to = assigned_to;
    it->second.due_date = due_date;
    it->second.status = FindingStatus::IN_PROGRESS;

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "Assigned finding " + finding_id + " to " + assigned_to);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::resolveFinding(
    const std::string& finding_id,
    const std::string& resolution_description,
    const std::string& resolution_evidence) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it == findings_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.resolution_description = resolution_description;
    it->second.resolution_evidence = resolution_evidence;
    it->second.resolution_date = std::chrono::system_clock::now();
    it->second.status = FindingStatus::RESOLVED;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Resolved finding: " + finding_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::verifyFindingResolution(
    const std::string& finding_id,
    const std::string& verified_by) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it == findings_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.verified_by = verified_by;
    it->second.verification_date = std::chrono::system_clock::now();
    it->second.status = FindingStatus::VERIFIED;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Verified finding resolution: " + finding_id + " by " + verified_by);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::deferFinding(
    const std::string& finding_id,
    const std::string& justification) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it == findings_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.resolution_description = "DEFERRED: " + justification;
    it->second.status = FindingStatus::DEFERRED;

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Deferred finding: " + finding_id + " (" + justification + ")");

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::updateFindingStatus(
    const std::string& finding_id,
    FindingStatus status) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = findings_.find(finding_id);
    if (it == findings_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.status = status;

    return StatusCode::SUCCESS;
}

// ============================================================================
// Action Items Management
// ============================================================================

std::string HardwareDesignReviewRecordsGenerator::createActionItem(
    const std::string& review_id,
    const std::string& title,
    const std::string& description,
    const std::string& assigned_to,
    std::chrono::system_clock::time_point due_date,
    int priority,
    const std::string& finding_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    ReviewActionItem action;
    action.action_id = generateUniqueId("HW-ACT");
    action.review_id = review_id;
    action.finding_id = finding_id;
    action.status = ActionItemStatus::OPEN;
    action.title = title;
    action.description = description;
    action.assigned_to = assigned_to;
    action.due_date = due_date;
    action.priority = priority;

    action_items_[action.action_id] = action;
    review_to_actions_[review_id].push_back(action.action_id);

    // Update review record
    auto review_it = reviews_.find(review_id);
    if (review_it != reviews_.end()) {
        review_it->second.action_item_ids.push_back(action.action_id);
        review_it->second.modified_date = std::chrono::system_clock::now();
    }

    // Link to finding if specified
    if (!finding_id.empty()) {
        auto finding_it = findings_.find(finding_id);
        if (finding_it != findings_.end()) {
            finding_it->second.action_item_ids.push_back(action.action_id);
        }
    }

    notifyActionItemUpdate(action.action_id, ActionItemStatus::OPEN);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Created action item: " + action.action_id + " (" + title + ")");

    return action.action_id;
}

std::optional<ReviewActionItem> HardwareDesignReviewRecordsGenerator::getActionItem(
    const std::string& action_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = action_items_.find(action_id);
    if (it != action_items_.end()) {
        return it->second;
    }

    return std::nullopt;
}

std::vector<ReviewActionItem> HardwareDesignReviewRecordsGenerator::getActionItemsForReview(
    const std::string& review_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewActionItem> result;

    auto it = review_to_actions_.find(review_id);
    if (it != review_to_actions_.end()) {
        for (const auto& action_id : it->second) {
            auto action_it = action_items_.find(action_id);
            if (action_it != action_items_.end()) {
                result.push_back(action_it->second);
            }
        }
    }

    return result;
}

std::vector<ReviewActionItem> HardwareDesignReviewRecordsGenerator::getOpenActionItemsForBoard(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewActionItem> result;

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto actions_it = review_to_actions_.find(review_id);
            if (actions_it != review_to_actions_.end()) {
                for (const auto& action_id : actions_it->second) {
                    auto action_it = action_items_.find(action_id);
                    if (action_it != action_items_.end()) {
                        if (action_it->second.status == ActionItemStatus::OPEN ||
                            action_it->second.status == ActionItemStatus::IN_PROGRESS ||
                            action_it->second.status == ActionItemStatus::OVERDUE) {
                            result.push_back(action_it->second);
                        }
                    }
                }
            }
        }
    }

    return result;
}

std::vector<ReviewActionItem> HardwareDesignReviewRecordsGenerator::getOverdueActionItems() const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewActionItem> result;
    auto now = std::chrono::system_clock::now();

    for (const auto& [id, action] : action_items_) {
        if ((action.status == ActionItemStatus::OPEN ||
             action.status == ActionItemStatus::IN_PROGRESS) &&
            action.due_date < now) {
            result.push_back(action);
        }
    }

    return result;
}

StatusCode HardwareDesignReviewRecordsGenerator::completeActionItem(
    const std::string& action_id,
    const std::string& completion_evidence) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = action_items_.find(action_id);
    if (it == action_items_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.completion_evidence = completion_evidence;
    it->second.completion_date = std::chrono::system_clock::now();
    it->second.status = ActionItemStatus::COMPLETED;

    notifyActionItemUpdate(action_id, ActionItemStatus::COMPLETED);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Completed action item: " + action_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::verifyActionItemCompletion(
    const std::string& action_id,
    const std::string& verified_by) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = action_items_.find(action_id);
    if (it == action_items_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.verified_by = verified_by;
    it->second.verification_date = std::chrono::system_clock::now();
    it->second.status = ActionItemStatus::VERIFIED;

    notifyActionItemUpdate(action_id, ActionItemStatus::VERIFIED);

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Verified action item: " + action_id + " by " + verified_by);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::updateActionItemStatus(
    const std::string& action_id,
    ActionItemStatus status) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = action_items_.find(action_id);
    if (it == action_items_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.status = status;
    notifyActionItemUpdate(action_id, status);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::addActionItemNote(
    const std::string& action_id,
    const std::string& note) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = action_items_.find(action_id);
    if (it == action_items_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.notes.push_back(formatTimestamp(std::chrono::system_clock::now()) + ": " + note);

    return StatusCode::SUCCESS;
}

// ============================================================================
// Meeting Minutes
// ============================================================================

StatusCode HardwareDesignReviewRecordsGenerator::addDiscussionNote(
    const std::string& review_id,
    const std::string& note) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.discussion_notes.push_back(note);
    it->second.modified_date = std::chrono::system_clock::now();

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::recordDecision(
    const std::string& review_id,
    const std::string& decision) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.decisions.push_back(decision);
    it->second.modified_date = std::chrono::system_clock::now();

    AP_LOG_DEBUG(Subsystem::HARDWARE_INTERFACE,
                 "Recorded decision for review " + review_id + ": " + decision);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::setMinutesSummary(
    const std::string& review_id,
    const std::string& summary) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.minutes_summary = summary;
    it->second.modified_date = std::chrono::system_clock::now();

    return StatusCode::SUCCESS;
}

// ============================================================================
// Report Generation
// ============================================================================

StatusCode HardwareDesignReviewRecordsGenerator::generateReviewRecordReport(
    const std::string& review_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::string content;
    if (output_path.find(".json") != std::string::npos) {
        content = generateReviewRecordJson(it->second);
    } else {
        content = generateReviewRecordHtml(it->second);
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Generated review record report: " + output_path);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateMeetingMinutes(
    const std::string& review_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::string content = generateMeetingMinutesHtml(it->second);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Generated meeting minutes: " + output_path);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateFindingsReport(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewFinding> all_findings;

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto findings_it = review_to_findings_.find(review_id);
            if (findings_it != review_to_findings_.end()) {
                for (const auto& finding_id : findings_it->second) {
                    auto finding_it = findings_.find(finding_id);
                    if (finding_it != findings_.end()) {
                        all_findings.push_back(finding_it->second);
                    }
                }
            }
        }
    }

    std::string content = generateFindingsJson(all_findings);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Generated findings report: " + output_path);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateActionItemsReport(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ReviewActionItem> all_actions;

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto actions_it = review_to_actions_.find(review_id);
            if (actions_it != review_to_actions_.end()) {
                for (const auto& action_id : actions_it->second) {
                    auto action_it = action_items_.find(action_id);
                    if (action_it != action_items_.end()) {
                        all_actions.push_back(action_it->second);
                    }
                }
            }
        }
    }

    std::string content = generateActionItemsJson(all_actions);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Generated action items report: " + output_path);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateChecklistReport(
    const std::string& review_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::string content = generateChecklistJson(it->second);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Generated checklist report: " + output_path);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateReviewStatusSummary(
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream json;
    json << "{\n";
    json << "  \"report_title\": \"Hardware Design Review Status Summary\",\n";
    json << "  \"generated_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";
    json << "  \"standard\": \"DO-254\",\n";
    json << "  \"requirements_addressed\": [\"CR-HW-01\", \"CR-HW-02\", \"CR-HW-03\"],\n";
    json << "  \"summary\": {\n";
    json << "    \"total_reviews\": " << reviews_.size() << ",\n";

    int closed = 0, in_progress = 0, planned = 0, pending = 0;
    for (const auto& [id, review] : reviews_) {
        switch (review.status) {
            case ReviewStatus::CLOSED: closed++; break;
            case ReviewStatus::IN_PROGRESS: in_progress++; break;
            case ReviewStatus::PLANNED:
            case ReviewStatus::SCHEDULED: planned++; break;
            case ReviewStatus::PENDING_ACTION: pending++; break;
            default: break;
        }
    }

    json << "    \"closed_reviews\": " << closed << ",\n";
    json << "    \"in_progress_reviews\": " << in_progress << ",\n";
    json << "    \"planned_reviews\": " << planned << ",\n";
    json << "    \"pending_action_reviews\": " << pending << ",\n";
    json << "    \"total_findings\": " << findings_.size() << ",\n";
    json << "    \"open_findings\": " << getOpenFindingsForBoard("").size() << ",\n";
    json << "    \"total_action_items\": " << action_items_.size() << ",\n";
    json << "    \"overdue_action_items\": " << getOverdueActionItems().size() << "\n";
    json << "  },\n";

    json << "  \"reviews_by_type\": {\n";
    bool first = true;
    for (const auto& [type, ids] : type_to_reviews_) {
        if (!first) json << ",\n";
        json << "    \"" << reviewTypeToString(type) << "\": " << ids.size();
        first = false;
    }
    json << "\n  },\n";

    json << "  \"reviews\": [\n";
    first = true;
    for (const auto& [id, review] : reviews_) {
        if (!first) json << ",\n";
        json << "    {\n";
        json << "      \"review_id\": \"" << review.review_id << "\",\n";
        json << "      \"type\": \"" << reviewTypeToString(review.review_type) << "\",\n";
        json << "      \"board_id\": \"" << review.board_id << "\",\n";
        json << "      \"status\": \"" << reviewStatusToString(review.status) << "\",\n";
        json << "      \"dal_level\": \"" << dalToString(review.dal_level) << "\",\n";
        json << "      \"passed\": " << (review.review_passed ? "true" : "false") << ",\n";
        json << "      \"checklist_completion\": " << std::fixed << std::setprecision(1)
             << review.checklist_completion_rate << "\n";
        json << "    }";
        first = false;
    }
    json << "\n  ]\n";
    json << "}\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << json.str();
    file.close();

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE, "Generated review status summary: " + output_path);

    return StatusCode::SUCCESS;
}

// ============================================================================
// Certification Evidence Generation
// ============================================================================

StatusCode HardwareDesignReviewRecordsGenerator::generateCertificationEvidence(
    const std::string& board_id,
    const std::string& output_directory) {

    // Generate DO-254 review summary
    generateDO254ReviewSummary(board_id, output_directory + "/do254_review_summary.json");

    // Generate review traceability matrix
    generateReviewTraceabilityMatrix(board_id, output_directory + "/review_traceability_matrix.json");

    // Generate findings report
    generateFindingsReport(board_id, output_directory + "/hardware_findings.json");

    // Generate action items report
    generateActionItemsReport(board_id, output_directory + "/hardware_action_items.json");

    // Generate individual review reports
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end()) {
                std::string filename = output_directory + "/review_" + review_id + ".json";
                std::ofstream file(filename);
                if (file.is_open()) {
                    file << generateReviewRecordJson(review_it->second);
                    file.close();
                }
            }
        }
    }

    AP_LOG_INFO(Subsystem::HARDWARE_INTERFACE,
                "Generated certification evidence package for board " + board_id);

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateDO254ReviewSummary(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream json;
    json << "{\n";
    json << "  \"document_title\": \"DO-254 Hardware Design Review Summary\",\n";
    json << "  \"board_id\": \"" << board_id << "\",\n";
    json << "  \"generated_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";
    json << "  \"compliance_standard\": \"DO-254 Design Assurance Guidance for Airborne Electronic Hardware\",\n";
    json << "  \"requirements_addressed\": [\n";
    json << "    {\"id\": \"CR-HW-01\", \"description\": \"Custom hardware boards shall align with DO-254 guidelines\"},\n";
    json << "    {\"id\": \"CR-HW-02\", \"description\": \"Hardware requirements shall be traceable to system requirements\"},\n";
    json << "    {\"id\": \"CR-HW-03\", \"description\": \"Hardware design verification shall demonstrate compliance\"}\n";
    json << "  ],\n";

    auto board_it = board_to_reviews_.find(board_id);
    int total_reviews = 0;
    int passed_reviews = 0;
    int total_findings = 0;
    int open_findings = 0;
    int total_actions = 0;
    int open_actions = 0;

    if (board_it != board_to_reviews_.end()) {
        total_reviews = static_cast<int>(board_it->second.size());
        for (const auto& review_id : board_it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end() && review_it->second.review_passed) {
                passed_reviews++;
            }

            auto findings_it = review_to_findings_.find(review_id);
            if (findings_it != review_to_findings_.end()) {
                total_findings += static_cast<int>(findings_it->second.size());
                for (const auto& finding_id : findings_it->second) {
                    auto finding_it = findings_.find(finding_id);
                    if (finding_it != findings_.end() &&
                        (finding_it->second.status == FindingStatus::OPEN ||
                         finding_it->second.status == FindingStatus::IN_PROGRESS)) {
                        open_findings++;
                    }
                }
            }

            auto actions_it = review_to_actions_.find(review_id);
            if (actions_it != review_to_actions_.end()) {
                total_actions += static_cast<int>(actions_it->second.size());
                for (const auto& action_id : actions_it->second) {
                    auto action_it = action_items_.find(action_id);
                    if (action_it != action_items_.end() &&
                        (action_it->second.status == ActionItemStatus::OPEN ||
                         action_it->second.status == ActionItemStatus::IN_PROGRESS)) {
                        open_actions++;
                    }
                }
            }
        }
    }

    json << "  \"summary_metrics\": {\n";
    json << "    \"total_reviews_required\": 9,\n";
    json << "    \"total_reviews_completed\": " << passed_reviews << ",\n";
    json << "    \"review_completion_rate\": " << std::fixed << std::setprecision(1)
         << (total_reviews > 0 ? (100.0 * passed_reviews / total_reviews) : 0.0) << ",\n";
    json << "    \"total_findings_identified\": " << total_findings << ",\n";
    json << "    \"findings_open\": " << open_findings << ",\n";
    json << "    \"findings_closure_rate\": " << std::fixed << std::setprecision(1)
         << (total_findings > 0 ? (100.0 * (total_findings - open_findings) / total_findings) : 100.0) << ",\n";
    json << "    \"total_action_items\": " << total_actions << ",\n";
    json << "    \"action_items_open\": " << open_actions << ",\n";
    json << "    \"action_items_closure_rate\": " << std::fixed << std::setprecision(1)
         << (total_actions > 0 ? (100.0 * (total_actions - open_actions) / total_actions) : 100.0) << "\n";
    json << "  },\n";

    json << "  \"certification_readiness\": {\n";
    json << "    \"all_reviews_passed\": " << (passed_reviews == total_reviews && total_reviews > 0 ? "true" : "false") << ",\n";
    json << "    \"no_open_critical_findings\": " << (open_findings == 0 ? "true" : "false") << ",\n";
    json << "    \"no_overdue_actions\": " << (getOverdueActionItems().empty() ? "true" : "false") << ",\n";
    json << "    \"certification_ready\": "
         << (passed_reviews == total_reviews && open_findings == 0 && getOverdueActionItems().empty() ? "true" : "false") << "\n";
    json << "  },\n";

    json << "  \"reviews\": [\n";
    bool first = true;
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end()) {
                if (!first) json << ",\n";
                json << "    {\n";
                json << "      \"review_id\": \"" << review_it->second.review_id << "\",\n";
                json << "      \"review_type\": \"" << reviewTypeToString(review_it->second.review_type) << "\",\n";
                json << "      \"status\": \"" << reviewStatusToString(review_it->second.status) << "\",\n";
                json << "      \"passed\": " << (review_it->second.review_passed ? "true" : "false") << ",\n";
                json << "      \"dal_level\": \"" << dalToString(review_it->second.dal_level) << "\",\n";
                json << "      \"checklist_completion\": " << std::fixed << std::setprecision(1)
                     << review_it->second.checklist_completion_rate << ",\n";
                json << "      \"findings_count\": " << review_it->second.finding_ids.size() << ",\n";
                json << "      \"action_items_count\": " << review_it->second.action_item_ids.size() << "\n";
                json << "    }";
                first = false;
            }
        }
    }
    json << "\n  ]\n";
    json << "}\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << json.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode HardwareDesignReviewRecordsGenerator::generateReviewTraceabilityMatrix(
    const std::string& board_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream json;
    json << "{\n";
    json << "  \"document_title\": \"Hardware Design Review Traceability Matrix\",\n";
    json << "  \"board_id\": \"" << board_id << "\",\n";
    json << "  \"generated_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";
    json << "  \"purpose\": \"Demonstrates traceability from system requirements through design reviews per CR-HW-02\",\n";
    json << "  \"traceability_entries\": [\n";

    bool first = true;
    auto board_it = board_to_reviews_.find(board_id);
    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end()) {
                for (const auto& req_id : review_it->second.requirement_ids) {
                    if (!first) json << ",\n";
                    json << "    {\n";
                    json << "      \"requirement_id\": \"" << req_id << "\",\n";
                    json << "      \"review_id\": \"" << review_id << "\",\n";
                    json << "      \"review_type\": \"" << reviewTypeToString(review_it->second.review_type) << "\",\n";
                    json << "      \"review_status\": \"" << reviewStatusToString(review_it->second.status) << "\",\n";
                    json << "      \"verified\": " << (review_it->second.review_passed ? "true" : "false") << "\n";
                    json << "    }";
                    first = false;
                }
            }
        }
    }
    json << "\n  ]\n";
    json << "}\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::INVALID_PARAMETER;
    }

    file << json.str();
    file.close();

    return StatusCode::SUCCESS;
}

std::string HardwareDesignReviewRecordsGenerator::generateReviewMetricsReport(
    const std::string& board_id) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream report;
    report << "Hardware Design Review Metrics Report for Board: " << board_id << "\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n";
    report << "====================================================================\n\n";

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it == board_to_reviews_.end()) {
        report << "No reviews found for this board.\n";
        return report.str();
    }

    int total = static_cast<int>(board_it->second.size());
    int passed = 0;
    int findings_total = 0;
    int findings_open = 0;
    int actions_total = 0;
    int actions_open = 0;

    for (const auto& review_id : board_it->second) {
        auto review_it = reviews_.find(review_id);
        if (review_it != reviews_.end()) {
            if (review_it->second.review_passed) passed++;

            auto findings_it = review_to_findings_.find(review_id);
            if (findings_it != review_to_findings_.end()) {
                findings_total += static_cast<int>(findings_it->second.size());
                for (const auto& fid : findings_it->second) {
                    auto fit = findings_.find(fid);
                    if (fit != findings_.end() &&
                        (fit->second.status == FindingStatus::OPEN ||
                         fit->second.status == FindingStatus::IN_PROGRESS)) {
                        findings_open++;
                    }
                }
            }

            auto actions_it = review_to_actions_.find(review_id);
            if (actions_it != review_to_actions_.end()) {
                actions_total += static_cast<int>(actions_it->second.size());
                for (const auto& aid : actions_it->second) {
                    auto ait = action_items_.find(aid);
                    if (ait != action_items_.end() &&
                        (ait->second.status == ActionItemStatus::OPEN ||
                         ait->second.status == ActionItemStatus::IN_PROGRESS)) {
                        actions_open++;
                    }
                }
            }
        }
    }

    report << "Review Summary:\n";
    report << "  Total Reviews: " << total << "\n";
    report << "  Passed Reviews: " << passed << "\n";
    report << "  Pass Rate: " << std::fixed << std::setprecision(1)
           << (total > 0 ? (100.0 * passed / total) : 0.0) << "%\n\n";

    report << "Findings Summary:\n";
    report << "  Total Findings: " << findings_total << "\n";
    report << "  Open Findings: " << findings_open << "\n";
    report << "  Closure Rate: " << std::fixed << std::setprecision(1)
           << (findings_total > 0 ? (100.0 * (findings_total - findings_open) / findings_total) : 100.0) << "%\n\n";

    report << "Action Items Summary:\n";
    report << "  Total Action Items: " << actions_total << "\n";
    report << "  Open Action Items: " << actions_open << "\n";
    report << "  Closure Rate: " << std::fixed << std::setprecision(1)
           << (actions_total > 0 ? (100.0 * (actions_total - actions_open) / actions_total) : 100.0) << "%\n";

    return report.str();
}

// ============================================================================
// Validation
// ============================================================================

std::vector<std::string> HardwareDesignReviewRecordsGenerator::validateReviewCompleteness(
    const std::string& review_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<std::string> issues;

    auto it = reviews_.find(review_id);
    if (it == reviews_.end()) {
        issues.push_back("Review not found: " + review_id);
        return issues;
    }

    const auto& review = it->second;

    // Check participants
    if (review.participants.empty()) {
        issues.push_back("No participants recorded for review");
    }

    bool has_lead = false;
    bool has_qa = false;
    for (const auto& p : review.participants) {
        if (p.role == ReviewParticipantRole::REVIEW_LEAD) has_lead = true;
        if (p.role == ReviewParticipantRole::QUALITY_ASSURANCE) has_qa = true;
    }

    if (!has_lead) {
        issues.push_back("No review lead assigned");
    }

    if (config_.require_qa_attendance && !has_qa) {
        issues.push_back("QA representative required but not present");
    }

    // Check checklist completion
    if (config_.require_all_checklist_items) {
        for (const auto& result : review.checklist_results) {
            if (!result.checked) {
                issues.push_back("Checklist item not reviewed: " + result.item_id);
            }
        }
    }

    // Check for unresolved critical findings
    auto findings_it = review_to_findings_.find(review_id);
    if (findings_it != review_to_findings_.end()) {
        for (const auto& finding_id : findings_it->second) {
            auto finding_it = findings_.find(finding_id);
            if (finding_it != findings_.end()) {
                if (finding_it->second.severity == FindingSeverity::CRITICAL &&
                    finding_it->second.status != FindingStatus::VERIFIED) {
                    issues.push_back("Unresolved critical finding: " + finding_id);
                }
            }
        }
    }

    // Check signatures
    if (config_.require_lead_signature && review.approved_by.empty()) {
        issues.push_back("Review approval signature required");
    }

    return issues;
}

std::vector<std::string> HardwareDesignReviewRecordsGenerator::validateRequiredReviews(
    const std::string& board_id,
    HardwareDAL dal) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<std::string> missing_reviews;

    auto required_types = HardwareDesignReviewRecordsFactory::getRequiredReviewTypes(dal);

    auto board_it = board_to_reviews_.find(board_id);
    std::set<HardwareDesignReviewType> completed_types;

    if (board_it != board_to_reviews_.end()) {
        for (const auto& review_id : board_it->second) {
            auto review_it = reviews_.find(review_id);
            if (review_it != reviews_.end() &&
                review_it->second.status == ReviewStatus::CLOSED &&
                review_it->second.review_passed) {
                completed_types.insert(review_it->second.review_type);
            }
        }
    }

    for (const auto& required : required_types) {
        if (completed_types.find(required) == completed_types.end()) {
            missing_reviews.push_back(reviewTypeToString(required) + " not completed or not passed");
        }
    }

    return missing_reviews;
}

bool HardwareDesignReviewRecordsGenerator::isBoardCertificationReady(
    const std::string& board_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto board_it = board_to_reviews_.find(board_id);
    if (board_it == board_to_reviews_.end()) {
        return false;
    }

    // Check all reviews passed
    for (const auto& review_id : board_it->second) {
        auto review_it = reviews_.find(review_id);
        if (review_it == reviews_.end() ||
            review_it->second.status != ReviewStatus::CLOSED ||
            !review_it->second.review_passed) {
            return false;
        }
    }

    // Check no open findings
    for (const auto& review_id : board_it->second) {
        auto findings_it = review_to_findings_.find(review_id);
        if (findings_it != review_to_findings_.end()) {
            for (const auto& finding_id : findings_it->second) {
                auto finding_it = findings_.find(finding_id);
                if (finding_it != findings_.end()) {
                    if (finding_it->second.status != FindingStatus::VERIFIED &&
                        finding_it->second.status != FindingStatus::DEFERRED &&
                        finding_it->second.status != FindingStatus::REJECTED) {
                        return false;
                    }
                }
            }
        }
    }

    return true;
}

// ============================================================================
// Callbacks
// ============================================================================

void HardwareDesignReviewRecordsGenerator::setReviewStatusCallback(
    std::function<void(const std::string&, ReviewStatus, ReviewStatus)> callback) {
    review_status_callback_ = callback;
}

void HardwareDesignReviewRecordsGenerator::setFindingCallback(
    std::function<void(const std::string&, const ReviewFinding&)> callback) {
    finding_callback_ = callback;
}

void HardwareDesignReviewRecordsGenerator::setActionItemCallback(
    std::function<void(const std::string&, ActionItemStatus)> callback) {
    action_item_callback_ = callback;
}

// ============================================================================
// Helper Methods
// ============================================================================

std::string HardwareDesignReviewRecordsGenerator::generateUniqueId(const std::string& prefix) {
    std::ostringstream id;
    id << prefix << "-" << std::setfill('0') << std::setw(6);

    if (prefix == "HW-REV") {
        id << next_review_id_++;
    } else if (prefix == "HW-FND") {
        id << next_finding_id_++;
    } else if (prefix == "HW-ACT") {
        id << next_action_id_++;
    } else {
        static int generic_counter = 1;
        id << generic_counter++;
    }

    return id.str();
}

std::string HardwareDesignReviewRecordsGenerator::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {
    auto time = std::chrono::system_clock::to_time_t(tp);
    std::ostringstream ss;
    ss << std::put_time(std::gmtime(&time), "%Y-%m-%dT%H:%M:%SZ");
    return ss.str();
}

std::string HardwareDesignReviewRecordsGenerator::reviewTypeToString(
    HardwareDesignReviewType type) const {
    switch (type) {
        case HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW:
            return "HARDWARE_REQUIREMENTS_REVIEW";
        case HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW:
            return "HARDWARE_CONCEPTUAL_DESIGN_REVIEW";
        case HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW:
            return "HARDWARE_DETAILED_DESIGN_REVIEW";
        case HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW:
            return "HARDWARE_IMPLEMENTATION_REVIEW";
        case HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW:
            return "HARDWARE_VERIFICATION_REVIEW";
        case HardwareDesignReviewType::HARDWARE_CONFIGURATION_MGMT_REVIEW:
            return "HARDWARE_CONFIGURATION_MGMT_REVIEW";
        case HardwareDesignReviewType::HARDWARE_PROCESS_ASSURANCE_REVIEW:
            return "HARDWARE_PROCESS_ASSURANCE_REVIEW";
        case HardwareDesignReviewType::HARDWARE_SAFETY_ASSESSMENT_REVIEW:
            return "HARDWARE_SAFETY_ASSESSMENT_REVIEW";
        case HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW:
            return "HARDWARE_CERTIFICATION_REVIEW";
        default:
            return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::reviewStatusToString(ReviewStatus status) const {
    switch (status) {
        case ReviewStatus::PLANNED: return "PLANNED";
        case ReviewStatus::SCHEDULED: return "SCHEDULED";
        case ReviewStatus::IN_PROGRESS: return "IN_PROGRESS";
        case ReviewStatus::PENDING_ACTION: return "PENDING_ACTION";
        case ReviewStatus::CLOSED: return "CLOSED";
        case ReviewStatus::CANCELLED: return "CANCELLED";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::findingSeverityToString(
    FindingSeverity severity) const {
    switch (severity) {
        case FindingSeverity::CRITICAL: return "CRITICAL";
        case FindingSeverity::MAJOR: return "MAJOR";
        case FindingSeverity::MINOR: return "MINOR";
        case FindingSeverity::OBSERVATION: return "OBSERVATION";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::findingStatusToString(
    FindingStatus status) const {
    switch (status) {
        case FindingStatus::OPEN: return "OPEN";
        case FindingStatus::IN_PROGRESS: return "IN_PROGRESS";
        case FindingStatus::RESOLVED: return "RESOLVED";
        case FindingStatus::VERIFIED: return "VERIFIED";
        case FindingStatus::DEFERRED: return "DEFERRED";
        case FindingStatus::REJECTED: return "REJECTED";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::actionStatusToString(
    ActionItemStatus status) const {
    switch (status) {
        case ActionItemStatus::OPEN: return "OPEN";
        case ActionItemStatus::IN_PROGRESS: return "IN_PROGRESS";
        case ActionItemStatus::COMPLETED: return "COMPLETED";
        case ActionItemStatus::VERIFIED: return "VERIFIED";
        case ActionItemStatus::OVERDUE: return "OVERDUE";
        case ActionItemStatus::CANCELLED: return "CANCELLED";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::participantRoleToString(
    ReviewParticipantRole role) const {
    switch (role) {
        case ReviewParticipantRole::REVIEW_LEAD: return "REVIEW_LEAD";
        case ReviewParticipantRole::PRESENTER: return "PRESENTER";
        case ReviewParticipantRole::REVIEWER: return "REVIEWER";
        case ReviewParticipantRole::SCRIBE: return "SCRIBE";
        case ReviewParticipantRole::OBSERVER: return "OBSERVER";
        case ReviewParticipantRole::QUALITY_ASSURANCE: return "QUALITY_ASSURANCE";
        case ReviewParticipantRole::CERTIFICATION_LIAISON: return "CERTIFICATION_LIAISON";
        case ReviewParticipantRole::CUSTOMER_REPRESENTATIVE: return "CUSTOMER_REPRESENTATIVE";
        case ReviewParticipantRole::SUBJECT_MATTER_EXPERT: return "SUBJECT_MATTER_EXPERT";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "DAL_A";
        case HardwareDAL::LEVEL_B: return "DAL_B";
        case HardwareDAL::LEVEL_C: return "DAL_C";
        case HardwareDAL::LEVEL_D: return "DAL_D";
        case HardwareDAL::LEVEL_E: return "DAL_E";
        default: return "UNKNOWN";
    }
}

std::string HardwareDesignReviewRecordsGenerator::phaseToString(DO254LifecyclePhase phase) const {
    switch (phase) {
        case DO254LifecyclePhase::PLANNING: return "PLANNING";
        case DO254LifecyclePhase::REQUIREMENTS_CAPTURE: return "REQUIREMENTS_CAPTURE";
        case DO254LifecyclePhase::CONCEPTUAL_DESIGN: return "CONCEPTUAL_DESIGN";
        case DO254LifecyclePhase::DETAILED_DESIGN: return "DETAILED_DESIGN";
        case DO254LifecyclePhase::IMPLEMENTATION: return "IMPLEMENTATION";
        case DO254LifecyclePhase::VERIFICATION: return "VERIFICATION";
        case DO254LifecyclePhase::PRODUCTION: return "PRODUCTION";
        case DO254LifecyclePhase::OPERATION: return "OPERATION";
        default: return "UNKNOWN";
    }
}

void HardwareDesignReviewRecordsGenerator::updateReviewMetrics(HardwareDesignReviewRecord& record) {
    record.passed_items = 0;
    record.failed_items = 0;
    record.not_reviewed_items = 0;

    for (const auto& result : record.checklist_results) {
        if (!result.checked) {
            record.not_reviewed_items++;
        } else if (result.passed) {
            record.passed_items++;
        } else {
            record.failed_items++;
        }
    }

    record.total_checklist_items = static_cast<int>(record.checklist_results.size());
    if (record.total_checklist_items > 0) {
        record.checklist_completion_rate = 100.0 *
            (record.total_checklist_items - record.not_reviewed_items) /
            record.total_checklist_items;
    } else {
        record.checklist_completion_rate = 0.0;
    }
}

void HardwareDesignReviewRecordsGenerator::notifyReviewStatusChange(
    const std::string& review_id,
    ReviewStatus old_status,
    ReviewStatus new_status) {
    if (review_status_callback_) {
        review_status_callback_(review_id, old_status, new_status);
    }
}

void HardwareDesignReviewRecordsGenerator::notifyNewFinding(
    const std::string& review_id,
    const ReviewFinding& finding) {
    if (finding_callback_) {
        finding_callback_(review_id, finding);
    }
}

void HardwareDesignReviewRecordsGenerator::notifyActionItemUpdate(
    const std::string& action_id,
    ActionItemStatus status) {
    if (action_item_callback_) {
        action_item_callback_(action_id, status);
    }
}

// ============================================================================
// Checklist Generation Helpers
// ============================================================================

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHRRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    // Requirements completeness
    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Requirements Completeness",
        "All system requirements allocated to hardware are captured",
        "Every system requirement with hardware allocation has corresponding hardware requirement",
        "Review system requirements document and verify all hardware allocated items are addressed",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.2",
        "CR-HW-02"
    });

    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Requirements Traceability",
        "Hardware requirements traced to system requirements",
        "Bidirectional traceability established from hardware to system requirements",
        "Verify traceability matrix shows all links between hardware and system requirements",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.2.1",
        "CR-HW-02"
    });

    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Requirements Correctness",
        "Hardware requirements accurately reflect system requirements intent",
        "Technical review confirms requirements correctly interpret system level needs",
        "Compare hardware requirements against system requirements for accuracy",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.2.2",
        "CR-HW-03"
    });

    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Requirements Consistency",
        "No conflicting or contradictory requirements exist",
        "All requirements reviewed for conflicts and inconsistencies",
        "Cross reference requirements to identify potential conflicts",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.2.3",
        ""
    });

    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Requirements Testability",
        "All requirements are verifiable",
        "Each requirement has defined verification method and criteria",
        "Review each requirement for clear pass/fail criteria",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.2.4",
        "CR-HW-03"
    });

    // Safety requirements
    items.push_back({
        "HRR-" + std::to_string(seq++),
        "Safety Requirements Coverage",
        "All safety requirements from SSA are addressed",
        "Each safety requirement has corresponding hardware requirement",
        "Compare SSA safety requirements with hardware requirements",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.2.5",
        "CR-HW-01"
    });

    if (dal == HardwareDAL::LEVEL_A) {
        items.push_back({
            "HRR-" + std::to_string(seq++),
            "Derived Requirements Identification",
            "All derived requirements identified and marked",
            "Derived requirements flagged and rationale documented",
            "Review requirements for derived status and documentation",
            {"DAL_A"},
            true,
            "DO-254 Section 5.2.6",
            ""
        });
    }

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHCDRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HCDR-" + std::to_string(seq++),
        "Architecture Definition",
        "Hardware architecture adequately defined",
        "Block diagrams and architecture documents complete and consistent",
        "Review architecture documentation for completeness",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.3.1",
        ""
    });

    items.push_back({
        "HCDR-" + std::to_string(seq++),
        "Requirements Allocation",
        "All requirements allocated to design elements",
        "Each hardware requirement mapped to specific design element",
        "Verify allocation matrix completeness",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.3.2",
        "CR-HW-02"
    });

    items.push_back({
        "HCDR-" + std::to_string(seq++),
        "Interface Definition",
        "All external and internal interfaces defined",
        "Interface control documents complete with signal definitions",
        "Review ICD for completeness and consistency",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.3.3",
        ""
    });

    items.push_back({
        "HCDR-" + std::to_string(seq++),
        "Technology Selection",
        "Component and technology selections justified",
        "Selection rationale documented for key components",
        "Review technology selection documentation",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.3.4",
        "CR-HW-01"
    });

    items.push_back({
        "HCDR-" + std::to_string(seq++),
        "Safety Architecture",
        "Safety mechanisms defined in architecture",
        "Redundancy and fault detection mechanisms identified",
        "Verify safety mechanisms address SSA requirements",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.3.5",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHDDRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "Schematic Completeness",
        "Schematics complete for all design elements",
        "All functional blocks have complete schematics",
        "Review schematics against design requirements",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.4.1",
        ""
    });

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "Component Selection",
        "All components specified with qualified parts",
        "BOM complete with manufacturer part numbers and specifications",
        "Verify BOM against approved parts list",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.4.2",
        ""
    });

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "HDL Design Review",
        "FPGA/ASIC HDL code reviewed for correctness",
        "HDL code meets coding standards and functional requirements",
        "Review HDL against design requirements and coding standards",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.4.3",
        ""
    });

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "Timing Analysis",
        "Timing analysis shows adequate margins",
        "All timing paths meet requirements with margin",
        "Review timing analysis reports for violations",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.4.4",
        ""
    });

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "PCB Layout Rules",
        "PCB layout rules defined and appropriate",
        "Design rules meet signal integrity and EMC requirements",
        "Review design rules against application requirements",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.4.5",
        ""
    });

    items.push_back({
        "HDDR-" + std::to_string(seq++),
        "Power Analysis",
        "Power consumption analysis complete",
        "All power rails analyzed for budget and decoupling",
        "Review power analysis documentation",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.4.6",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHIRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HIR-" + std::to_string(seq++),
        "Build Documentation",
        "Manufacturing documentation complete",
        "Assembly drawings, BOM, and test procedures available",
        "Review manufacturing documentation package",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.5.1",
        ""
    });

    items.push_back({
        "HIR-" + std::to_string(seq++),
        "FPGA Bitstream Verification",
        "FPGA configuration verified against design",
        "Bitstream matches approved HDL with correct checksum",
        "Verify bitstream checksum and version",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 5.5.2",
        ""
    });

    items.push_back({
        "HIR-" + std::to_string(seq++),
        "Board Inspection",
        "Fabricated boards inspected for defects",
        "Visual and AOI inspection completed with no defects",
        "Review inspection reports",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.5.3",
        ""
    });

    items.push_back({
        "HIR-" + std::to_string(seq++),
        "BOM Verification",
        "Actual components match BOM",
        "As built configuration matches approved BOM",
        "Compare as built records to BOM",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 5.5.4",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHVRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HVR-" + std::to_string(seq++),
        "Test Coverage",
        "All requirements have corresponding tests",
        "Test traceability matrix shows 100% requirement coverage",
        "Review test traceability matrix for gaps",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 6.1",
        "CR-HW-03"
    });

    items.push_back({
        "HVR-" + std::to_string(seq++),
        "Test Results Review",
        "All tests executed with passing results",
        "No test failures or failures have acceptable resolution",
        "Review test results summary",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 6.2",
        "CR-HW-03"
    });

    items.push_back({
        "HVR-" + std::to_string(seq++),
        "Analysis Coverage",
        "Required analyses completed",
        "All analyses identified in verification plan completed",
        "Review analysis documentation",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 6.3",
        ""
    });

    items.push_back({
        "HVR-" + std::to_string(seq++),
        "Problem Reports Closed",
        "All verification problem reports resolved",
        "No open critical or major problem reports",
        "Review problem report status",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 6.4",
        ""
    });

    if (dal == HardwareDAL::LEVEL_A) {
        items.push_back({
            "HVR-" + std::to_string(seq++),
            "Independence Verification",
            "Verification independence requirements met",
            "Independent verification activities documented",
            "Review verification independence records",
            {"DAL_A"},
            true,
            "DO-254 Section 6.5",
            ""
        });
    }

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHCMRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HCMR-" + std::to_string(seq++),
        "Baseline Establishment",
        "Configuration baselines properly established",
        "Design, verification, and production baselines documented",
        "Review baseline documentation",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 7.1",
        ""
    });

    items.push_back({
        "HCMR-" + std::to_string(seq++),
        "Change Control",
        "Changes properly controlled and documented",
        "All changes have approved change requests",
        "Review change control records",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 7.2",
        ""
    });

    items.push_back({
        "HCMR-" + std::to_string(seq++),
        "Traceability Maintenance",
        "Traceability maintained through changes",
        "Traceability data current with baseline",
        "Verify traceability data accuracy",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 7.3",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHPARChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HPAR-" + std::to_string(seq++),
        "Process Compliance",
        "Development processes followed per PHAC",
        "All planned process activities completed",
        "Review process compliance evidence",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 8.1",
        ""
    });

    items.push_back({
        "HPAR-" + std::to_string(seq++),
        "Process Deviations",
        "Any process deviations documented and approved",
        "Deviation requests approved with rationale",
        "Review deviation records",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254 Section 8.2",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHSARChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HSAR-" + std::to_string(seq++),
        "FMEA Completion",
        "FMEA completed and documented",
        "All failure modes identified and analyzed",
        "Review FMEA documentation",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254/ARP4761",
        ""
    });

    items.push_back({
        "HSAR-" + std::to_string(seq++),
        "Safety Requirements Verification",
        "All safety requirements verified",
        "Test evidence shows safety requirements met",
        "Review safety verification matrix",
        {"DAL_A", "DAL_B"},
        true,
        "DO-254/ARP4761",
        ""
    });

    return items;
}

std::vector<ReviewChecklistItem> HardwareDesignReviewRecordsGenerator::generateHCRChecklist(
    HardwareDAL dal) {
    std::vector<ReviewChecklistItem> items;
    int seq = 1;

    items.push_back({
        "HCR-" + std::to_string(seq++),
        "All Reviews Complete",
        "All required design reviews completed",
        "HRR, HCDR, HDDR, HIR, HVR all closed",
        "Review list of completed reviews",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 9.1",
        ""
    });

    items.push_back({
        "HCR-" + std::to_string(seq++),
        "Documentation Complete",
        "All certification documentation ready",
        "HAS, PHAC compliance matrix, verification reports complete",
        "Review certification documentation package",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 9.2",
        ""
    });

    items.push_back({
        "HCR-" + std::to_string(seq++),
        "Open Items Resolved",
        "No blocking open items remain",
        "All critical and major findings closed",
        "Review open items list",
        {"DAL_A", "DAL_B", "DAL_C"},
        true,
        "DO-254 Section 9.3",
        ""
    });

    return items;
}

// ============================================================================
// Report Generation Helpers
// ============================================================================

std::string HardwareDesignReviewRecordsGenerator::generateReviewRecordJson(
    const HardwareDesignReviewRecord& record) const {

    std::ostringstream json;
    json << "{\n";
    json << "  \"review_id\": \"" << record.review_id << "\",\n";
    json << "  \"review_type\": \"" << reviewTypeToString(record.review_type) << "\",\n";
    json << "  \"status\": \"" << reviewStatusToString(record.status) << "\",\n";
    json << "  \"board_id\": \"" << record.board_id << "\",\n";
    json << "  \"dal_level\": \"" << dalToString(record.dal_level) << "\",\n";
    json << "  \"title\": \"" << record.title << "\",\n";
    json << "  \"description\": \"" << record.description << "\",\n";
    json << "  \"purpose\": \"" << record.purpose << "\",\n";
    json << "  \"scope\": \"" << record.scope << "\",\n";
    json << "  \"lifecycle_phase\": \"" << phaseToString(record.lifecycle_phase) << "\",\n";
    json << "  \"created_date\": \"" << formatTimestamp(record.created_date) << "\",\n";
    json << "  \"scheduled_date\": \"" << formatTimestamp(record.scheduled_date) << "\",\n";
    json << "  \"location\": \"" << record.location << "\",\n";

    json << "  \"participants\": [\n";
    for (size_t i = 0; i < record.participants.size(); ++i) {
        const auto& p = record.participants[i];
        json << "    {\n";
        json << "      \"id\": \"" << p.participant_id << "\",\n";
        json << "      \"name\": \"" << p.name << "\",\n";
        json << "      \"role\": \"" << participantRoleToString(p.role) << "\",\n";
        json << "      \"organization\": \"" << p.organization << "\"\n";
        json << "    }";
        if (i < record.participants.size() - 1) json << ",";
        json << "\n";
    }
    json << "  ],\n";

    json << "  \"checklist_metrics\": {\n";
    json << "    \"total_items\": " << record.total_checklist_items << ",\n";
    json << "    \"passed_items\": " << record.passed_items << ",\n";
    json << "    \"failed_items\": " << record.failed_items << ",\n";
    json << "    \"not_reviewed\": " << record.not_reviewed_items << ",\n";
    json << "    \"completion_rate\": " << std::fixed << std::setprecision(1)
         << record.checklist_completion_rate << "\n";
    json << "  },\n";

    json << "  \"review_passed\": " << (record.review_passed ? "true" : "false") << ",\n";
    json << "  \"review_outcome\": \"" << record.review_outcome << "\",\n";
    json << "  \"approved_by\": \"" << record.approved_by << "\",\n";
    json << "  \"approval_date\": \"" << formatTimestamp(record.approval_date) << "\",\n";
    json << "  \"findings_count\": " << record.finding_ids.size() << ",\n";
    json << "  \"action_items_count\": " << record.action_item_ids.size() << "\n";
    json << "}\n";

    return json.str();
}

std::string HardwareDesignReviewRecordsGenerator::generateReviewRecordHtml(
    const HardwareDesignReviewRecord& record) const {

    std::ostringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Hardware Design Review Record: " << record.review_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1 { color: #333; }\n";
    html << "h2 { color: #666; border-bottom: 1px solid #ccc; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #4472C4; color: white; }\n";
    html << ".passed { color: green; font-weight: bold; }\n";
    html << ".failed { color: red; font-weight: bold; }\n";
    html << ".pending { color: orange; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>Hardware Design Review Record</h1>\n";
    html << "<p><strong>Review ID:</strong> " << record.review_id << "</p>\n";
    html << "<p><strong>Review Type:</strong> " << reviewTypeToString(record.review_type) << "</p>\n";
    html << "<p><strong>Board:</strong> " << record.board_id << "</p>\n";
    html << "<p><strong>DAL Level:</strong> " << dalToString(record.dal_level) << "</p>\n";
    html << "<p><strong>Status:</strong> " << reviewStatusToString(record.status) << "</p>\n";
    html << "<p><strong>Generated:</strong> " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";

    html << "<h2>Review Details</h2>\n";
    html << "<p><strong>Title:</strong> " << record.title << "</p>\n";
    html << "<p><strong>Purpose:</strong> " << record.purpose << "</p>\n";
    html << "<p><strong>Scope:</strong> " << record.scope << "</p>\n";
    html << "<p><strong>Location:</strong> " << record.location << "</p>\n";

    html << "<h2>Participants</h2>\n";
    html << "<table>\n<tr><th>Name</th><th>Role</th><th>Organization</th></tr>\n";
    for (const auto& p : record.participants) {
        html << "<tr><td>" << p.name << "</td><td>" << participantRoleToString(p.role)
             << "</td><td>" << p.organization << "</td></tr>\n";
    }
    html << "</table>\n";

    html << "<h2>Checklist Summary</h2>\n";
    html << "<p><strong>Completion Rate:</strong> " << std::fixed << std::setprecision(1)
         << record.checklist_completion_rate << "%</p>\n";
    html << "<p><strong>Passed:</strong> " << record.passed_items << " / "
         << record.total_checklist_items << "</p>\n";
    html << "<p><strong>Failed:</strong> " << record.failed_items << "</p>\n";

    html << "<h2>Review Outcome</h2>\n";
    html << "<p class=\"" << (record.review_passed ? "passed" : "failed") << "\">"
         << (record.review_passed ? "PASSED" : "NOT PASSED") << "</p>\n";
    if (!record.review_outcome.empty()) {
        html << "<p>" << record.review_outcome << "</p>\n";
    }

    if (!record.approved_by.empty()) {
        html << "<h2>Approval</h2>\n";
        html << "<p><strong>Approved By:</strong> " << record.approved_by << "</p>\n";
        html << "<p><strong>Date:</strong> " << formatTimestamp(record.approval_date) << "</p>\n";
    }

    html << "<hr>\n<p><em>DO-254 Requirements Addressed: CR-HW-01, CR-HW-02, CR-HW-03</em></p>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

std::string HardwareDesignReviewRecordsGenerator::generateFindingsJson(
    const std::vector<ReviewFinding>& findings_list) const {

    std::ostringstream json;
    json << "{\n";
    json << "  \"report_title\": \"Hardware Design Review Findings\",\n";
    json << "  \"generated_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";
    json << "  \"total_findings\": " << findings_list.size() << ",\n";
    json << "  \"findings\": [\n";

    for (size_t i = 0; i < findings_list.size(); ++i) {
        const auto& f = findings_list[i];
        json << "    {\n";
        json << "      \"finding_id\": \"" << f.finding_id << "\",\n";
        json << "      \"review_id\": \"" << f.review_id << "\",\n";
        json << "      \"severity\": \"" << findingSeverityToString(f.severity) << "\",\n";
        json << "      \"status\": \"" << findingStatusToString(f.status) << "\",\n";
        json << "      \"title\": \"" << f.title << "\",\n";
        json << "      \"description\": \"" << f.description << "\",\n";
        json << "      \"identified_by\": \"" << f.identified_by << "\",\n";
        json << "      \"identified_date\": \"" << formatTimestamp(f.identified_date) << "\",\n";
        json << "      \"assigned_to\": \"" << f.assigned_to << "\",\n";
        json << "      \"resolution\": \"" << f.resolution_description << "\"\n";
        json << "    }";
        if (i < findings_list.size() - 1) json << ",";
        json << "\n";
    }

    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string HardwareDesignReviewRecordsGenerator::generateActionItemsJson(
    const std::vector<ReviewActionItem>& items) const {

    std::ostringstream json;
    json << "{\n";
    json << "  \"report_title\": \"Hardware Design Review Action Items\",\n";
    json << "  \"generated_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";
    json << "  \"total_action_items\": " << items.size() << ",\n";
    json << "  \"action_items\": [\n";

    for (size_t i = 0; i < items.size(); ++i) {
        const auto& a = items[i];
        json << "    {\n";
        json << "      \"action_id\": \"" << a.action_id << "\",\n";
        json << "      \"review_id\": \"" << a.review_id << "\",\n";
        json << "      \"status\": \"" << actionStatusToString(a.status) << "\",\n";
        json << "      \"title\": \"" << a.title << "\",\n";
        json << "      \"description\": \"" << a.description << "\",\n";
        json << "      \"assigned_to\": \"" << a.assigned_to << "\",\n";
        json << "      \"due_date\": \"" << formatTimestamp(a.due_date) << "\",\n";
        json << "      \"priority\": " << a.priority << "\n";
        json << "    }";
        if (i < items.size() - 1) json << ",";
        json << "\n";
    }

    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string HardwareDesignReviewRecordsGenerator::generateChecklistJson(
    const HardwareDesignReviewRecord& record) const {

    std::ostringstream json;
    json << "{\n";
    json << "  \"review_id\": \"" << record.review_id << "\",\n";
    json << "  \"checklist_template_id\": \"" << record.checklist_template_id << "\",\n";
    json << "  \"completion_rate\": " << std::fixed << std::setprecision(1)
         << record.checklist_completion_rate << ",\n";
    json << "  \"results\": [\n";

    for (size_t i = 0; i < record.checklist_results.size(); ++i) {
        const auto& r = record.checklist_results[i];
        json << "    {\n";
        json << "      \"item_id\": \"" << r.item_id << "\",\n";
        json << "      \"checked\": " << (r.checked ? "true" : "false") << ",\n";
        json << "      \"passed\": " << (r.passed ? "true" : "false") << ",\n";
        json << "      \"reviewer_id\": \"" << r.reviewer_id << "\",\n";
        json << "      \"comments\": \"" << r.comments << "\"\n";
        json << "    }";
        if (i < record.checklist_results.size() - 1) json << ",";
        json << "\n";
    }

    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string HardwareDesignReviewRecordsGenerator::generateMeetingMinutesHtml(
    const HardwareDesignReviewRecord& record) const {

    std::ostringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Meeting Minutes: " << record.review_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1 { color: #333; }\n";
    html << "h2 { color: #666; }\n";
    html << "ul { margin: 10px 0; }\n";
    html << ".section { margin: 20px 0; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>Meeting Minutes</h1>\n";
    html << "<p><strong>Meeting:</strong> " << record.title << "</p>\n";
    html << "<p><strong>Date:</strong> " << formatTimestamp(record.actual_start) << "</p>\n";
    html << "<p><strong>Location:</strong> " << record.location << "</p>\n";

    html << "<div class=\"section\">\n<h2>Attendees</h2>\n<ul>\n";
    for (const auto& p : record.participants) {
        html << "<li>" << p.name << " (" << participantRoleToString(p.role) << ")</li>\n";
    }
    html << "</ul>\n</div>\n";

    if (!record.agenda.empty()) {
        html << "<div class=\"section\">\n<h2>Agenda</h2>\n<ol>\n";
        for (const auto& a : record.agenda) {
            html << "<li>" << a.topic << " (" << a.duration_minutes << " min)</li>\n";
        }
        html << "</ol>\n</div>\n";
    }

    if (!record.minutes_summary.empty()) {
        html << "<div class=\"section\">\n<h2>Summary</h2>\n";
        html << "<p>" << record.minutes_summary << "</p>\n</div>\n";
    }

    if (!record.discussion_notes.empty()) {
        html << "<div class=\"section\">\n<h2>Discussion</h2>\n<ul>\n";
        for (const auto& note : record.discussion_notes) {
            html << "<li>" << note << "</li>\n";
        }
        html << "</ul>\n</div>\n";
    }

    if (!record.decisions.empty()) {
        html << "<div class=\"section\">\n<h2>Decisions</h2>\n<ul>\n";
        for (const auto& d : record.decisions) {
            html << "<li>" << d << "</li>\n";
        }
        html << "</ul>\n</div>\n";
    }

    html << "<div class=\"section\">\n<h2>Outcome</h2>\n";
    html << "<p><strong>Result:</strong> " << (record.review_passed ? "PASSED" : "NOT PASSED") << "</p>\n";
    html << "<p>" << record.review_outcome << "</p>\n</div>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

// ============================================================================
// Factory Implementation
// ============================================================================

std::unique_ptr<HardwareDesignReviewRecordsGenerator>
HardwareDesignReviewRecordsFactory::createDALAGenerator(const std::string& output_directory) {

    auto generator = std::make_unique<HardwareDesignReviewRecordsGenerator>();

    ReviewRecordsConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_compliance = true;
    config.require_all_checklist_items = true;
    config.require_lead_signature = true;
    config.require_qa_attendance = true;
    config.require_findings_resolution = true;

    generator->initialize(config, nullptr);

    return generator;
}

std::unique_ptr<HardwareDesignReviewRecordsGenerator>
HardwareDesignReviewRecordsFactory::createDALBGenerator(const std::string& output_directory) {

    auto generator = std::make_unique<HardwareDesignReviewRecordsGenerator>();

    ReviewRecordsConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_compliance = true;
    config.require_all_checklist_items = true;
    config.require_lead_signature = true;
    config.require_qa_attendance = false;
    config.require_findings_resolution = true;

    generator->initialize(config, nullptr);

    return generator;
}

std::vector<HardwareDesignReviewType>
HardwareDesignReviewRecordsFactory::getRequiredReviewTypes(HardwareDAL dal) {

    std::vector<HardwareDesignReviewType> types;

    // All DALs require these core reviews
    types.push_back(HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW);
    types.push_back(HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW);
    types.push_back(HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW);
    types.push_back(HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW);
    types.push_back(HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW);

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        types.push_back(HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW);
        types.push_back(HardwareDesignReviewType::HARDWARE_CONFIGURATION_MGMT_REVIEW);
        types.push_back(HardwareDesignReviewType::HARDWARE_PROCESS_ASSURANCE_REVIEW);
        types.push_back(HardwareDesignReviewType::HARDWARE_SAFETY_ASSESSMENT_REVIEW);
    }

    return types;
}

std::vector<ReviewParticipantRole>
HardwareDesignReviewRecordsFactory::getRequiredParticipantRoles(
    HardwareDesignReviewType review_type,
    HardwareDAL dal) {

    std::vector<ReviewParticipantRole> roles;

    // All reviews require these
    roles.push_back(ReviewParticipantRole::REVIEW_LEAD);
    roles.push_back(ReviewParticipantRole::PRESENTER);
    roles.push_back(ReviewParticipantRole::REVIEWER);
    roles.push_back(ReviewParticipantRole::SCRIBE);

    if (dal == HardwareDAL::LEVEL_A) {
        roles.push_back(ReviewParticipantRole::QUALITY_ASSURANCE);
    }

    if (review_type == HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW) {
        roles.push_back(ReviewParticipantRole::CERTIFICATION_LIAISON);
    }

    if (review_type == HardwareDesignReviewType::HARDWARE_SAFETY_ASSESSMENT_REVIEW) {
        roles.push_back(ReviewParticipantRole::SUBJECT_MATTER_EXPERT);
    }

    return roles;
}

} // namespace hardware
} // namespace ap
