#ifndef HARDWARE_DESIGN_REVIEW_RECORDS_GENERATOR_H
#define HARDWARE_DESIGN_REVIEW_RECORDS_GENERATOR_H

/**
 * @file hardware_design_review_records_generator.h
 * @brief DO-254 Hardware Design Review Records Automation
 *
 * This component implements automated generation of hardware design review
 * records per DO-254 Design Assurance Guidance for Airborne Electronic Hardware.
 * Hardware design reviews are critical verification activities that ensure
 * design correctness and compliance with requirements at each lifecycle phase.
 *
 * DO-254 Review Types Implemented:
 * - Hardware Requirements Review (HRR): Verifies completeness and correctness
 *   of hardware requirements derived from system requirements
 * - Hardware Conceptual Design Review (HCDR): Reviews high level design
 *   architecture and allocation of requirements to design elements
 * - Hardware Detailed Design Review (HDDR): Reviews detailed design including
 *   schematics, HDL, and PCB layouts prior to implementation
 * - Hardware Implementation Review (HIR): Reviews implementation artifacts
 *   including fabricated boards and programmed devices
 * - Hardware Verification Review (HVR): Reviews verification results and
 *   coverage of requirements
 * - Hardware Configuration Management Review (HCMR): Reviews configuration
 *   baselines and change control
 * - Hardware Process Assurance Review (HPAR): Reviews process compliance
 *
 * Requirements Addressed:
 * - [CR-HW-01]: Custom hardware boards shall align with DO-254 guidelines
 * - [CR-HW-02]: Hardware requirements shall be traceable to system requirements
 * - [CR-HW-03]: Hardware design verification shall demonstrate compliance
 * - [VR-FCC-02]: Structural coverage analysis per DO-178C DAL A/B guidelines
 * - [VR-FCC-05]: Requirements traceability shall be maintained
 *
 * Reference Standards:
 * - DO-254 Design Assurance Guidance for Airborne Electronic Hardware
 * - DO-178C Software Considerations in Airborne Systems (for process alignment)
 * - ARP4754A Guidelines for Development of Civil Aircraft and Systems
 */

#include "hardware_compliance_tracker.h"
#include "sensor_interface_board_do254_compliance.h"
#include "ap_types.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <mutex>
#include <functional>
#include <optional>
#include <set>

namespace ap {
namespace hardware {

/**
 * @brief DO-254 hardware design review type
 */
enum class HardwareDesignReviewType {
    HARDWARE_REQUIREMENTS_REVIEW,       ///< HRR: Requirements completeness and correctness
    HARDWARE_CONCEPTUAL_DESIGN_REVIEW,  ///< HCDR: High level design architecture
    HARDWARE_DETAILED_DESIGN_REVIEW,    ///< HDDR: Detailed design prior to implementation
    HARDWARE_IMPLEMENTATION_REVIEW,     ///< HIR: Implementation artifacts review
    HARDWARE_VERIFICATION_REVIEW,       ///< HVR: Verification results and coverage
    HARDWARE_CONFIGURATION_MGMT_REVIEW, ///< HCMR: Configuration baselines and change control
    HARDWARE_PROCESS_ASSURANCE_REVIEW,  ///< HPAR: Process compliance review
    HARDWARE_SAFETY_ASSESSMENT_REVIEW,  ///< HSAR: Safety assessment artifacts review
    HARDWARE_CERTIFICATION_REVIEW       ///< HCR: Final certification readiness review
};

/**
 * @brief Review status tracking
 */
enum class ReviewStatus {
    PLANNED,        ///< Review is planned but not started
    SCHEDULED,      ///< Review meeting scheduled
    IN_PROGRESS,    ///< Review currently in progress
    PENDING_ACTION, ///< Review complete, action items pending
    CLOSED,         ///< Review closed with all actions resolved
    CANCELLED       ///< Review cancelled
};

/**
 * @brief Review finding severity classification
 */
enum class FindingSeverity {
    CRITICAL,   ///< Prevents certification, must be resolved before proceeding
    MAJOR,      ///< Significant issue requiring resolution before baseline
    MINOR,      ///< Should be addressed but does not block progress
    OBSERVATION ///< Recommendation for improvement, not required
};

/**
 * @brief Review finding status
 */
enum class FindingStatus {
    OPEN,           ///< Finding identified, not yet addressed
    IN_PROGRESS,    ///< Resolution in progress
    RESOLVED,       ///< Resolution implemented
    VERIFIED,       ///< Resolution verified by reviewer
    DEFERRED,       ///< Deferred to future release with justification
    REJECTED        ///< Finding rejected with rationale
};

/**
 * @brief Review action item status
 */
enum class ActionItemStatus {
    OPEN,       ///< Action item assigned but not started
    IN_PROGRESS,///< Work in progress
    COMPLETED,  ///< Action completed
    VERIFIED,   ///< Completion verified
    OVERDUE,    ///< Past due date
    CANCELLED   ///< Cancelled with justification
};

/**
 * @brief Review participant role
 */
enum class ReviewParticipantRole {
    REVIEW_LEAD,            ///< Conducts and facilitates the review
    PRESENTER,              ///< Presents the design or artifact under review
    REVIEWER,               ///< Technical reviewer providing findings
    SCRIBE,                 ///< Records meeting minutes and action items
    OBSERVER,               ///< Attends for information only
    QUALITY_ASSURANCE,      ///< QA oversight representative
    CERTIFICATION_LIAISON,  ///< DER or certification authority interface
    CUSTOMER_REPRESENTATIVE,///< Customer or program representative
    SUBJECT_MATTER_EXPERT   ///< Domain expert consultant
};

/**
 * @brief Review checklist item definition
 */
struct ReviewChecklistItem {
    std::string item_id;                    ///< Unique checklist item ID
    std::string category;                   ///< Category grouping
    std::string description;                ///< What to check
    std::string acceptance_criteria;        ///< How to determine pass/fail
    std::string guidance;                   ///< Guidance for reviewers
    std::vector<std::string> applicable_dals; ///< DAL levels where applicable
    bool mandatory;                         ///< Required for review closure
    std::string reference_standard;         ///< DO-254 section or other standard reference
    std::string linked_requirement_id;      ///< Link to system requirement
};

/**
 * @brief Completed checklist item result
 */
struct ChecklistItemResult {
    std::string item_id;                    ///< Reference to checklist item
    bool checked;                           ///< Item was reviewed
    bool passed;                            ///< Item passed criteria
    std::string reviewer_id;                ///< Who reviewed this item
    std::string comments;                   ///< Reviewer comments
    std::chrono::system_clock::time_point review_timestamp;
    std::vector<std::string> finding_ids;   ///< Findings raised for this item
};

/**
 * @brief Review participant record
 */
struct ReviewParticipant {
    std::string participant_id;             ///< Personnel identifier
    std::string name;                       ///< Full name
    std::string organization;               ///< Company or department
    std::string title;                      ///< Job title
    ReviewParticipantRole role;             ///< Role in this review
    std::string email;                      ///< Contact email
    bool attendance_confirmed;              ///< Confirmed attendance
    std::chrono::system_clock::time_point confirmation_date;
    std::string signature;                  ///< Digital signature or reference
    std::chrono::system_clock::time_point signature_date;
};

/**
 * @brief Review finding record
 */
struct ReviewFinding {
    std::string finding_id;                 ///< Unique finding identifier
    std::string review_id;                  ///< Parent review reference
    FindingSeverity severity;               ///< Finding severity
    FindingStatus status;                   ///< Current status
    std::string title;                      ///< Short title
    std::string description;                ///< Detailed description
    std::string affected_artifact;          ///< What artifact is affected
    std::string requirement_impact;         ///< Impact on requirements
    std::string identified_by;              ///< Who found it
    std::chrono::system_clock::time_point identified_date;
    std::string assigned_to;                ///< Who is responsible for resolution
    std::chrono::system_clock::time_point due_date;
    std::string resolution_description;     ///< How it was resolved
    std::string resolution_evidence;        ///< Evidence of resolution
    std::string verified_by;                ///< Who verified the resolution
    std::chrono::system_clock::time_point resolution_date;
    std::chrono::system_clock::time_point verification_date;
    std::string checklist_item_id;          ///< Related checklist item
    std::vector<std::string> action_item_ids; ///< Related action items
};

/**
 * @brief Review action item record
 */
struct ReviewActionItem {
    std::string action_id;                  ///< Unique action item ID
    std::string review_id;                  ///< Parent review reference
    std::string finding_id;                 ///< Related finding (if any)
    ActionItemStatus status;                ///< Current status
    std::string title;                      ///< Short title
    std::string description;                ///< What needs to be done
    std::string assigned_to;                ///< Personnel ID responsible
    std::chrono::system_clock::time_point due_date;
    int priority;                           ///< Priority (1=highest)
    std::string completion_criteria;        ///< How to verify completion
    std::string completion_evidence;        ///< Evidence of completion
    std::string verified_by;                ///< Who verified completion
    std::chrono::system_clock::time_point completion_date;
    std::chrono::system_clock::time_point verification_date;
    std::vector<std::string> notes;         ///< Progress notes
};

/**
 * @brief Review meeting agenda item
 */
struct AgendaItem {
    int sequence;                           ///< Order in agenda
    std::string topic;                      ///< Discussion topic
    int duration_minutes;                   ///< Allocated time
    std::string presenter_id;               ///< Who presents
    std::string artifacts_to_review;        ///< What to review
    std::vector<std::string> discussion_points; ///< Key points to cover
};

/**
 * @brief Complete hardware design review record
 */
struct HardwareDesignReviewRecord {
    // Review identification
    std::string review_id;                  ///< Unique review identifier
    HardwareDesignReviewType review_type;   ///< Type of review
    ReviewStatus status;                    ///< Current status
    std::string board_id;                   ///< Board being reviewed
    HardwareDAL dal_level;                  ///< DAL level for review criteria

    // Review metadata
    std::string title;                      ///< Review title
    std::string description;                ///< Review description
    std::string purpose;                    ///< Objective of the review
    std::string scope;                      ///< What is in/out of scope
    DO254LifecyclePhase lifecycle_phase;    ///< Current lifecycle phase

    // Scheduling
    std::chrono::system_clock::time_point planned_date;
    std::chrono::system_clock::time_point scheduled_date;
    std::chrono::system_clock::time_point actual_start;
    std::chrono::system_clock::time_point actual_end;
    std::string location;                   ///< Meeting location or "Virtual"
    std::string meeting_link;               ///< Video conference link if virtual

    // Participants
    std::vector<ReviewParticipant> participants;
    std::string review_lead_id;             ///< Review lead personnel ID

    // Artifacts under review
    std::vector<std::string> artifact_ids;  ///< Design artifacts being reviewed
    std::vector<std::string> requirement_ids; ///< Requirements traced to review
    std::string baseline_id;                ///< Configuration baseline under review

    // Agenda and minutes
    std::vector<AgendaItem> agenda;         ///< Meeting agenda
    std::string minutes_summary;            ///< Executive summary of minutes
    std::vector<std::string> discussion_notes; ///< Detailed discussion notes
    std::vector<std::string> decisions;     ///< Decisions made

    // Checklist
    std::string checklist_template_id;      ///< Checklist template used
    std::vector<ChecklistItemResult> checklist_results; ///< Checklist completion

    // Findings and actions
    std::vector<std::string> finding_ids;   ///< Findings from this review
    std::vector<std::string> action_item_ids; ///< Action items from this review

    // Metrics
    int total_checklist_items;              ///< Total checklist items
    int passed_items;                       ///< Items that passed
    int failed_items;                       ///< Items that failed
    int not_reviewed_items;                 ///< Items not yet reviewed
    double checklist_completion_rate;       ///< Percentage complete

    // Review outcome
    bool review_passed;                     ///< Overall review passed
    std::string review_outcome;             ///< Outcome description
    std::vector<std::string> conditions;    ///< Conditions for proceeding
    std::string next_steps;                 ///< Recommended next steps

    // Approvals
    std::string approved_by;                ///< Final approver
    std::chrono::system_clock::time_point approval_date;
    std::string approval_comments;          ///< Approval comments

    // Timestamps
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string created_by;
    std::string modified_by;
};

/**
 * @brief Review checklist template for a review type
 */
struct ReviewChecklistTemplate {
    std::string template_id;                ///< Template identifier
    HardwareDesignReviewType review_type;   ///< Review type this applies to
    std::string template_name;              ///< Template name
    std::string version;                    ///< Template version
    HardwareDAL minimum_dal;                ///< Minimum DAL for full checklist
    std::vector<ReviewChecklistItem> items; ///< Checklist items
    std::chrono::system_clock::time_point effective_date;
    std::string approved_by;                ///< Template approver
};

/**
 * @brief Configuration for review records generation
 */
struct ReviewRecordsConfig {
    // Output settings
    std::string output_directory;           ///< Base output directory
    std::string review_records_subdirectory = "review_records";
    std::string findings_subdirectory = "findings";
    std::string checklists_subdirectory = "checklists";

    // DAL requirements
    HardwareDAL minimum_dal = HardwareDAL::LEVEL_B;
    bool enforce_dal_compliance = true;

    // Review requirements
    bool require_all_checklist_items = true;
    bool require_lead_signature = true;
    bool require_qa_attendance = true;
    bool require_findings_resolution = true;
    int finding_resolution_days = 30;       ///< Default days to resolve findings

    // Output formats
    bool generate_json = true;
    bool generate_pdf = false;
    bool generate_html = true;
};

/**
 * @brief Hardware Design Review Records Generator
 *
 * This class provides automated generation of hardware design review records
 * per DO-254 requirements. It supports all standard DO-254 review types with
 * DAL specific checklists, finding and action item tracking, and certification
 * evidence generation.
 *
 * Implements requirements:
 * - CR-HW-01: DO-254 compliance for custom hardware boards
 * - CR-HW-02: Hardware requirements traceability
 * - CR-HW-03: Hardware design verification demonstration
 */
class HardwareDesignReviewRecordsGenerator {
public:
    HardwareDesignReviewRecordsGenerator();
    ~HardwareDesignReviewRecordsGenerator();

    /**
     * @brief Initialize the review records generator
     * @param config Generator configuration
     * @param compliance Optional compliance manager for integration
     * @return Status code
     */
    StatusCode initialize(
        const ReviewRecordsConfig& config,
        std::shared_ptr<SensorInterfaceBoardDO254Compliance> compliance = nullptr);

    /**
     * @brief Shutdown the generator
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Checklist Template Management
    // =========================================================================

    /**
     * @brief Register a review checklist template
     * @param checklist_template Template to register
     * @return Status code
     */
    StatusCode registerChecklistTemplate(const ReviewChecklistTemplate& checklist_template);

    /**
     * @brief Get checklist template for review type and DAL
     * @param review_type Review type
     * @param dal DAL level
     * @return Checklist template if found
     */
    std::optional<ReviewChecklistTemplate> getChecklistTemplate(
        HardwareDesignReviewType review_type,
        HardwareDAL dal) const;

    /**
     * @brief Generate default checklist template for review type
     * @param review_type Review type
     * @param dal DAL level
     * @return Generated checklist template
     */
    ReviewChecklistTemplate generateDefaultChecklistTemplate(
        HardwareDesignReviewType review_type,
        HardwareDAL dal);

    /**
     * @brief Initialize all default checklist templates
     * @return Status code
     */
    StatusCode initializeDefaultChecklists();

    // =========================================================================
    // Review Record Creation
    // =========================================================================

    /**
     * @brief Create a new hardware design review record
     * @param review_type Type of review
     * @param board_id Board being reviewed
     * @param dal DAL level
     * @param title Review title
     * @return Created review record
     */
    HardwareDesignReviewRecord createReviewRecord(
        HardwareDesignReviewType review_type,
        const std::string& board_id,
        HardwareDAL dal,
        const std::string& title);

    /**
     * @brief Create review record from template
     * @param review_type Review type
     * @param board_id Board being reviewed
     * @param dal DAL level
     * @param artifact_ids Artifacts to review
     * @param requirement_ids Requirements traced to review
     * @return Created review record with checklist
     */
    HardwareDesignReviewRecord createReviewFromTemplate(
        HardwareDesignReviewType review_type,
        const std::string& board_id,
        HardwareDAL dal,
        const std::vector<std::string>& artifact_ids,
        const std::vector<std::string>& requirement_ids);

    /**
     * @brief Register a review record
     * @param record Review record to register
     * @return Status code
     */
    StatusCode registerReviewRecord(const HardwareDesignReviewRecord& record);

    /**
     * @brief Get review record by ID
     * @param review_id Review identifier
     * @return Review record if found
     */
    std::optional<HardwareDesignReviewRecord> getReviewRecord(
        const std::string& review_id) const;

    /**
     * @brief Get reviews for a board
     * @param board_id Board identifier
     * @return Vector of review records
     */
    std::vector<HardwareDesignReviewRecord> getReviewsForBoard(
        const std::string& board_id) const;

    /**
     * @brief Get reviews by type
     * @param review_type Review type
     * @return Vector of review records
     */
    std::vector<HardwareDesignReviewRecord> getReviewsByType(
        HardwareDesignReviewType review_type) const;

    /**
     * @brief Get reviews by status
     * @param status Review status
     * @return Vector of review records
     */
    std::vector<HardwareDesignReviewRecord> getReviewsByStatus(
        ReviewStatus status) const;

    // =========================================================================
    // Review Workflow
    // =========================================================================

    /**
     * @brief Schedule a review
     * @param review_id Review identifier
     * @param scheduled_date Scheduled date/time
     * @param location Meeting location
     * @param meeting_link Video link if virtual
     * @return Status code
     */
    StatusCode scheduleReview(
        const std::string& review_id,
        std::chrono::system_clock::time_point scheduled_date,
        const std::string& location,
        const std::string& meeting_link = "");

    /**
     * @brief Add participant to review
     * @param review_id Review identifier
     * @param participant Participant record
     * @return Status code
     */
    StatusCode addParticipant(
        const std::string& review_id,
        const ReviewParticipant& participant);

    /**
     * @brief Remove participant from review
     * @param review_id Review identifier
     * @param participant_id Participant ID to remove
     * @return Status code
     */
    StatusCode removeParticipant(
        const std::string& review_id,
        const std::string& participant_id);

    /**
     * @brief Set agenda for review
     * @param review_id Review identifier
     * @param agenda Agenda items
     * @return Status code
     */
    StatusCode setAgenda(
        const std::string& review_id,
        const std::vector<AgendaItem>& agenda);

    /**
     * @brief Start a review meeting
     * @param review_id Review identifier
     * @return Status code
     */
    StatusCode startReview(const std::string& review_id);

    /**
     * @brief Record checklist item result
     * @param review_id Review identifier
     * @param result Checklist item result
     * @return Status code
     */
    StatusCode recordChecklistResult(
        const std::string& review_id,
        const ChecklistItemResult& result);

    /**
     * @brief Complete a review
     * @param review_id Review identifier
     * @param passed Whether review passed
     * @param outcome_description Outcome description
     * @param conditions Conditions for proceeding
     * @return Status code
     */
    StatusCode completeReview(
        const std::string& review_id,
        bool passed,
        const std::string& outcome_description,
        const std::vector<std::string>& conditions);

    /**
     * @brief Approve a review
     * @param review_id Review identifier
     * @param approver_id Approver personnel ID
     * @param comments Approval comments
     * @return Status code
     */
    StatusCode approveReview(
        const std::string& review_id,
        const std::string& approver_id,
        const std::string& comments);

    /**
     * @brief Close a review after all actions resolved
     * @param review_id Review identifier
     * @return Status code
     */
    StatusCode closeReview(const std::string& review_id);

    /**
     * @brief Cancel a review
     * @param review_id Review identifier
     * @param reason Cancellation reason
     * @return Status code
     */
    StatusCode cancelReview(
        const std::string& review_id,
        const std::string& reason);

    /**
     * @brief Update review status
     * @param review_id Review identifier
     * @param status New status
     * @return Status code
     */
    StatusCode updateReviewStatus(
        const std::string& review_id,
        ReviewStatus status);

    // =========================================================================
    // Findings Management
    // =========================================================================

    /**
     * @brief Create a review finding
     * @param review_id Review identifier
     * @param severity Finding severity
     * @param title Finding title
     * @param description Finding description
     * @param identified_by Personnel ID who found it
     * @return Finding ID
     */
    std::string createFinding(
        const std::string& review_id,
        FindingSeverity severity,
        const std::string& title,
        const std::string& description,
        const std::string& identified_by);

    /**
     * @brief Get finding by ID
     * @param finding_id Finding identifier
     * @return Finding record if found
     */
    std::optional<ReviewFinding> getFinding(const std::string& finding_id) const;

    /**
     * @brief Get findings for a review
     * @param review_id Review identifier
     * @return Vector of findings
     */
    std::vector<ReviewFinding> getFindingsForReview(
        const std::string& review_id) const;

    /**
     * @brief Get open findings for a board
     * @param board_id Board identifier
     * @return Vector of open findings
     */
    std::vector<ReviewFinding> getOpenFindingsForBoard(
        const std::string& board_id) const;

    /**
     * @brief Assign finding to personnel
     * @param finding_id Finding identifier
     * @param assigned_to Personnel ID
     * @param due_date Resolution due date
     * @return Status code
     */
    StatusCode assignFinding(
        const std::string& finding_id,
        const std::string& assigned_to,
        std::chrono::system_clock::time_point due_date);

    /**
     * @brief Resolve a finding
     * @param finding_id Finding identifier
     * @param resolution_description How it was resolved
     * @param resolution_evidence Evidence of resolution
     * @return Status code
     */
    StatusCode resolveFinding(
        const std::string& finding_id,
        const std::string& resolution_description,
        const std::string& resolution_evidence);

    /**
     * @brief Verify finding resolution
     * @param finding_id Finding identifier
     * @param verified_by Verifier personnel ID
     * @return Status code
     */
    StatusCode verifyFindingResolution(
        const std::string& finding_id,
        const std::string& verified_by);

    /**
     * @brief Defer a finding
     * @param finding_id Finding identifier
     * @param justification Justification for deferral
     * @return Status code
     */
    StatusCode deferFinding(
        const std::string& finding_id,
        const std::string& justification);

    /**
     * @brief Update finding status
     * @param finding_id Finding identifier
     * @param status New status
     * @return Status code
     */
    StatusCode updateFindingStatus(
        const std::string& finding_id,
        FindingStatus status);

    // =========================================================================
    // Action Items Management
    // =========================================================================

    /**
     * @brief Create an action item
     * @param review_id Review identifier
     * @param title Action title
     * @param description Action description
     * @param assigned_to Personnel ID responsible
     * @param due_date Due date
     * @param priority Priority (1=highest)
     * @param finding_id Related finding ID (optional)
     * @return Action item ID
     */
    std::string createActionItem(
        const std::string& review_id,
        const std::string& title,
        const std::string& description,
        const std::string& assigned_to,
        std::chrono::system_clock::time_point due_date,
        int priority = 2,
        const std::string& finding_id = "");

    /**
     * @brief Get action item by ID
     * @param action_id Action identifier
     * @return Action item if found
     */
    std::optional<ReviewActionItem> getActionItem(const std::string& action_id) const;

    /**
     * @brief Get action items for a review
     * @param review_id Review identifier
     * @return Vector of action items
     */
    std::vector<ReviewActionItem> getActionItemsForReview(
        const std::string& review_id) const;

    /**
     * @brief Get open action items for a board
     * @param board_id Board identifier
     * @return Vector of open action items
     */
    std::vector<ReviewActionItem> getOpenActionItemsForBoard(
        const std::string& board_id) const;

    /**
     * @brief Get overdue action items
     * @return Vector of overdue action items
     */
    std::vector<ReviewActionItem> getOverdueActionItems() const;

    /**
     * @brief Complete an action item
     * @param action_id Action identifier
     * @param completion_evidence Evidence of completion
     * @return Status code
     */
    StatusCode completeActionItem(
        const std::string& action_id,
        const std::string& completion_evidence);

    /**
     * @brief Verify action item completion
     * @param action_id Action identifier
     * @param verified_by Verifier personnel ID
     * @return Status code
     */
    StatusCode verifyActionItemCompletion(
        const std::string& action_id,
        const std::string& verified_by);

    /**
     * @brief Update action item status
     * @param action_id Action identifier
     * @param status New status
     * @return Status code
     */
    StatusCode updateActionItemStatus(
        const std::string& action_id,
        ActionItemStatus status);

    /**
     * @brief Add note to action item
     * @param action_id Action identifier
     * @param note Note text
     * @return Status code
     */
    StatusCode addActionItemNote(
        const std::string& action_id,
        const std::string& note);

    // =========================================================================
    // Meeting Minutes
    // =========================================================================

    /**
     * @brief Add discussion note to review
     * @param review_id Review identifier
     * @param note Discussion note
     * @return Status code
     */
    StatusCode addDiscussionNote(
        const std::string& review_id,
        const std::string& note);

    /**
     * @brief Record decision in review
     * @param review_id Review identifier
     * @param decision Decision text
     * @return Status code
     */
    StatusCode recordDecision(
        const std::string& review_id,
        const std::string& decision);

    /**
     * @brief Set minutes summary
     * @param review_id Review identifier
     * @param summary Executive summary
     * @return Status code
     */
    StatusCode setMinutesSummary(
        const std::string& review_id,
        const std::string& summary);

    // =========================================================================
    // Report Generation
    // =========================================================================

    /**
     * @brief Generate review record report
     * @param review_id Review identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateReviewRecordReport(
        const std::string& review_id,
        const std::string& output_path);

    /**
     * @brief Generate meeting minutes report
     * @param review_id Review identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateMeetingMinutes(
        const std::string& review_id,
        const std::string& output_path);

    /**
     * @brief Generate findings report for a board
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateFindingsReport(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate action items report for a board
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateActionItemsReport(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate review checklist report
     * @param review_id Review identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateChecklistReport(
        const std::string& review_id,
        const std::string& output_path);

    /**
     * @brief Generate review status summary for all boards
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateReviewStatusSummary(const std::string& output_path);

    // =========================================================================
    // Certification Evidence Generation
    // =========================================================================

    /**
     * @brief Generate certification evidence package for board reviews
     * @param board_id Board identifier
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateCertificationEvidence(
        const std::string& board_id,
        const std::string& output_directory);

    /**
     * @brief Generate DO-254 review summary for certification
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateDO254ReviewSummary(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate review traceability matrix
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateReviewTraceabilityMatrix(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate review metrics report
     * @param board_id Board identifier
     * @return Metrics string
     */
    std::string generateReviewMetricsReport(const std::string& board_id);

    // =========================================================================
    // Validation
    // =========================================================================

    /**
     * @brief Validate review completeness
     * @param review_id Review identifier
     * @return Vector of validation issues
     */
    std::vector<std::string> validateReviewCompleteness(
        const std::string& review_id) const;

    /**
     * @brief Validate board has required reviews
     * @param board_id Board identifier
     * @param dal DAL level
     * @return Vector of missing or incomplete reviews
     */
    std::vector<std::string> validateRequiredReviews(
        const std::string& board_id,
        HardwareDAL dal) const;

    /**
     * @brief Check if board is ready for certification based on reviews
     * @param board_id Board identifier
     * @return true if all required reviews complete and passed
     */
    bool isBoardCertificationReady(const std::string& board_id) const;

    // =========================================================================
    // Callbacks
    // =========================================================================

    /**
     * @brief Set callback for review status changes
     * @param callback Function called on status change
     */
    void setReviewStatusCallback(
        std::function<void(const std::string& review_id,
                          ReviewStatus old_status,
                          ReviewStatus new_status)> callback);

    /**
     * @brief Set callback for new findings
     * @param callback Function called on new finding
     */
    void setFindingCallback(
        std::function<void(const std::string& review_id,
                          const ReviewFinding& finding)> callback);

    /**
     * @brief Set callback for action item updates
     * @param callback Function called on action item update
     */
    void setActionItemCallback(
        std::function<void(const std::string& action_id,
                          ActionItemStatus status)> callback);

private:
    // Initialization state
    bool initialized_;
    ReviewRecordsConfig config_;
    std::shared_ptr<SensorInterfaceBoardDO254Compliance> compliance_manager_;

    // Data storage
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, HardwareDesignReviewRecord> reviews_;
    std::unordered_map<std::string, ReviewFinding> findings_;
    std::unordered_map<std::string, ReviewActionItem> action_items_;
    std::unordered_map<std::string, ReviewChecklistTemplate> checklist_templates_;

    // Index mappings
    std::unordered_map<std::string, std::vector<std::string>> board_to_reviews_;
    std::unordered_map<HardwareDesignReviewType, std::vector<std::string>> type_to_reviews_;
    std::unordered_map<std::string, std::vector<std::string>> review_to_findings_;
    std::unordered_map<std::string, std::vector<std::string>> review_to_actions_;

    // ID counters
    int next_review_id_;
    int next_finding_id_;
    int next_action_id_;

    // Callbacks
    std::function<void(const std::string&, ReviewStatus, ReviewStatus)> review_status_callback_;
    std::function<void(const std::string&, const ReviewFinding&)> finding_callback_;
    std::function<void(const std::string&, ActionItemStatus)> action_item_callback_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix);
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string reviewTypeToString(HardwareDesignReviewType type) const;
    std::string reviewStatusToString(ReviewStatus status) const;
    std::string findingSeverityToString(FindingSeverity severity) const;
    std::string findingStatusToString(FindingStatus status) const;
    std::string actionStatusToString(ActionItemStatus status) const;
    std::string participantRoleToString(ReviewParticipantRole role) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string phaseToString(DO254LifecyclePhase phase) const;

    // Checklist generation helpers
    std::vector<ReviewChecklistItem> generateHRRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHCDRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHDDRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHIRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHVRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHCMRChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHPARChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHSARChecklist(HardwareDAL dal);
    std::vector<ReviewChecklistItem> generateHCRChecklist(HardwareDAL dal);

    // Report generation helpers
    std::string generateReviewRecordJson(const HardwareDesignReviewRecord& record) const;
    std::string generateReviewRecordHtml(const HardwareDesignReviewRecord& record) const;
    std::string generateFindingsJson(const std::vector<ReviewFinding>& findings_list) const;
    std::string generateActionItemsJson(const std::vector<ReviewActionItem>& items) const;
    std::string generateChecklistJson(const HardwareDesignReviewRecord& record) const;
    std::string generateMeetingMinutesHtml(const HardwareDesignReviewRecord& record) const;

    // Validation helpers
    bool validateRequiredParticipants(const HardwareDesignReviewRecord& record) const;
    bool validateChecklistCompletion(const HardwareDesignReviewRecord& record) const;
    bool validateSignatures(const HardwareDesignReviewRecord& record) const;

    // Notification helpers
    void notifyReviewStatusChange(const std::string& review_id,
                                   ReviewStatus old_status,
                                   ReviewStatus new_status);
    void notifyNewFinding(const std::string& review_id, const ReviewFinding& finding);
    void notifyActionItemUpdate(const std::string& action_id, ActionItemStatus status);

    // Metrics calculation
    void updateReviewMetrics(HardwareDesignReviewRecord& record);
};

/**
 * @brief Factory for creating review records generators
 */
class HardwareDesignReviewRecordsFactory {
public:
    /**
     * @brief Create generator for DAL A hardware reviews
     * @param output_directory Output directory
     * @return Configured generator
     */
    static std::unique_ptr<HardwareDesignReviewRecordsGenerator> createDALAGenerator(
        const std::string& output_directory);

    /**
     * @brief Create generator for DAL B hardware reviews
     * @param output_directory Output directory
     * @return Configured generator
     */
    static std::unique_ptr<HardwareDesignReviewRecordsGenerator> createDALBGenerator(
        const std::string& output_directory);

    /**
     * @brief Get required review types for DAL level
     * @param dal DAL level
     * @return Vector of required review types
     */
    static std::vector<HardwareDesignReviewType> getRequiredReviewTypes(HardwareDAL dal);

    /**
     * @brief Create standard participant list for review type
     * @param review_type Review type
     * @param dal DAL level
     * @return Vector of required participant roles
     */
    static std::vector<ReviewParticipantRole> getRequiredParticipantRoles(
        HardwareDesignReviewType review_type,
        HardwareDAL dal);
};

} // namespace hardware
} // namespace ap

#endif // HARDWARE_DESIGN_REVIEW_RECORDS_GENERATOR_H
