#include <gtest/gtest.h>
#include "hardware_design_review_records_generator.h"
#include <chrono>
#include <thread>

using namespace ap;
using namespace ap::hardware;

class HardwareDesignReviewRecordsGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        generator_ = std::make_unique<HardwareDesignReviewRecordsGenerator>();

        ReviewRecordsConfig config;
        config.output_directory = "/tmp/review_records_test";
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.enforce_dal_compliance = true;
        config.require_all_checklist_items = true;
        config.require_lead_signature = true;
        config.require_qa_attendance = false;

        ASSERT_EQ(generator_->initialize(config, nullptr), StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (generator_) {
            generator_->shutdown();
        }
    }

    std::unique_ptr<HardwareDesignReviewRecordsGenerator> generator_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, InitializationSuccess) {
    // Already initialized in SetUp, verify state
    auto templates = generator_->getChecklistTemplate(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        HardwareDAL::LEVEL_A);
    EXPECT_TRUE(templates.has_value());
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, DoubleInitializationFails) {
    ReviewRecordsConfig config;
    config.output_directory = "/tmp/test";

    EXPECT_EQ(generator_->initialize(config, nullptr), StatusCode::ALREADY_INITIALIZED);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ShutdownAndReinitialize) {
    EXPECT_EQ(generator_->shutdown(), StatusCode::SUCCESS);

    ReviewRecordsConfig config;
    config.output_directory = "/tmp/test";
    EXPECT_EQ(generator_->initialize(config, nullptr), StatusCode::SUCCESS);
}

// ============================================================================
// Checklist Template Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, DefaultChecklistTemplatesGenerated) {
    // Verify all review types have templates for DAL A and DAL B
    std::vector<HardwareDesignReviewType> types = {
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW,
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW,
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW
    };

    for (const auto& type : types) {
        auto tmpl_a = generator_->getChecklistTemplate(type, HardwareDAL::LEVEL_A);
        EXPECT_TRUE(tmpl_a.has_value()) << "Missing DAL A template for review type";

        auto tmpl_b = generator_->getChecklistTemplate(type, HardwareDAL::LEVEL_B);
        EXPECT_TRUE(tmpl_b.has_value()) << "Missing DAL B template for review type";
    }
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ChecklistTemplateHasItems) {
    auto tmpl = generator_->getChecklistTemplate(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        HardwareDAL::LEVEL_A);

    ASSERT_TRUE(tmpl.has_value());
    EXPECT_GT(tmpl->items.size(), 0);

    // Verify first item has required fields
    const auto& first_item = tmpl->items[0];
    EXPECT_FALSE(first_item.item_id.empty());
    EXPECT_FALSE(first_item.category.empty());
    EXPECT_FALSE(first_item.description.empty());
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CustomChecklistTemplateRegistration) {
    ReviewChecklistTemplate custom;
    custom.template_id = "CUSTOM_TEST_TEMPLATE";
    custom.review_type = HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW;
    custom.template_name = "Custom Test Template";
    custom.version = "1.0.0";
    custom.minimum_dal = HardwareDAL::LEVEL_C;

    ReviewChecklistItem item;
    item.item_id = "CUSTOM-001";
    item.category = "Test";
    item.description = "Custom test item";
    item.mandatory = true;
    custom.items.push_back(item);

    EXPECT_EQ(generator_->registerChecklistTemplate(custom), StatusCode::SUCCESS);
}

// ============================================================================
// Review Record Creation Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CreateReviewRecord) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-001",
        HardwareDAL::LEVEL_A,
        "HRR for Air Data Interface Board");

    EXPECT_FALSE(record.review_id.empty());
    EXPECT_EQ(record.review_type, HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW);
    EXPECT_EQ(record.board_id, "BOARD-001");
    EXPECT_EQ(record.dal_level, HardwareDAL::LEVEL_A);
    EXPECT_EQ(record.status, ReviewStatus::PLANNED);
    EXPECT_FALSE(record.review_passed);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CreateReviewFromTemplate) {
    std::vector<std::string> artifacts = {"SCH-001", "HDL-001"};
    std::vector<std::string> requirements = {"CR-HW-01", "CR-HW-02"};

    auto record = generator_->createReviewFromTemplate(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-002",
        HardwareDAL::LEVEL_B,
        artifacts,
        requirements);

    EXPECT_FALSE(record.review_id.empty());
    EXPECT_EQ(record.artifact_ids.size(), 2);
    EXPECT_EQ(record.requirement_ids.size(), 2);
    EXPECT_GT(record.total_checklist_items, 0);
    EXPECT_EQ(record.not_reviewed_items, record.total_checklist_items);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, RegisterAndRetrieveReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        "BOARD-003",
        HardwareDAL::LEVEL_A,
        "HVR Test");

    EXPECT_EQ(generator_->registerReviewRecord(record), StatusCode::SUCCESS);

    auto retrieved = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->board_id, "BOARD-003");
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GetReviewsForBoard) {
    auto record1 = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-004",
        HardwareDAL::LEVEL_B,
        "HRR");
    generator_->registerReviewRecord(record1);

    auto record2 = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-004",
        HardwareDAL::LEVEL_B,
        "HDDR");
    generator_->registerReviewRecord(record2);

    auto reviews = generator_->getReviewsForBoard("BOARD-004");
    EXPECT_EQ(reviews.size(), 2);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GetReviewsByType) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW,
        "BOARD-005",
        HardwareDAL::LEVEL_A,
        "HIR Test");
    generator_->registerReviewRecord(record);

    auto reviews = generator_->getReviewsByType(
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW);
    EXPECT_GE(reviews.size(), 1);
}

// ============================================================================
// Review Workflow Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ReviewWorkflowScheduleToStart) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-006",
        HardwareDAL::LEVEL_B,
        "Workflow Test");
    generator_->registerReviewRecord(record);

    auto scheduled_date = std::chrono::system_clock::now() + std::chrono::hours(24);
    EXPECT_EQ(generator_->scheduleReview(record.review_id, scheduled_date,
              "Conference Room A", ""), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->status, ReviewStatus::SCHEDULED);
    EXPECT_EQ(updated->location, "Conference Room A");

    EXPECT_EQ(generator_->startReview(record.review_id), StatusCode::SUCCESS);

    updated = generator_->getReviewRecord(record.review_id);
    EXPECT_EQ(updated->status, ReviewStatus::IN_PROGRESS);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, AddParticipantToReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW,
        "BOARD-007",
        HardwareDAL::LEVEL_A,
        "Participant Test");
    generator_->registerReviewRecord(record);

    ReviewParticipant lead;
    lead.participant_id = "ENG-001";
    lead.name = "John Smith";
    lead.organization = "Hardware Engineering";
    lead.role = ReviewParticipantRole::REVIEW_LEAD;

    EXPECT_EQ(generator_->addParticipant(record.review_id, lead), StatusCode::SUCCESS);

    ReviewParticipant reviewer;
    reviewer.participant_id = "ENG-002";
    reviewer.name = "Jane Doe";
    reviewer.organization = "Systems Engineering";
    reviewer.role = ReviewParticipantRole::REVIEWER;

    EXPECT_EQ(generator_->addParticipant(record.review_id, reviewer), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->participants.size(), 2);
    EXPECT_EQ(updated->review_lead_id, "ENG-001");
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CompleteReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-008",
        HardwareDAL::LEVEL_B,
        "Complete Test");
    generator_->registerReviewRecord(record);
    generator_->startReview(record.review_id);

    std::vector<std::string> conditions = {"All action items must be closed"};
    EXPECT_EQ(generator_->completeReview(record.review_id, true,
              "Review passed with minor findings", conditions), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_TRUE(updated->review_passed);
    EXPECT_EQ(updated->conditions.size(), 1);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ApproveAndCloseReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        "BOARD-009",
        HardwareDAL::LEVEL_A,
        "Approve Test");
    generator_->registerReviewRecord(record);
    generator_->startReview(record.review_id);
    generator_->completeReview(record.review_id, true, "Passed", {});

    EXPECT_EQ(generator_->approveReview(record.review_id, "MANAGER-001",
              "Approved for certification"), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->approved_by, "MANAGER-001");

    EXPECT_EQ(generator_->closeReview(record.review_id), StatusCode::SUCCESS);

    updated = generator_->getReviewRecord(record.review_id);
    EXPECT_EQ(updated->status, ReviewStatus::CLOSED);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CancelReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-010",
        HardwareDAL::LEVEL_B,
        "Cancel Test");
    generator_->registerReviewRecord(record);

    EXPECT_EQ(generator_->cancelReview(record.review_id,
              "Design changes required"), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->status, ReviewStatus::CANCELLED);
}

// ============================================================================
// Findings Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CreateFinding) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-011",
        HardwareDAL::LEVEL_A,
        "Finding Test");
    generator_->registerReviewRecord(record);

    std::string finding_id = generator_->createFinding(
        record.review_id,
        FindingSeverity::MAJOR,
        "Missing decoupling capacitors",
        "Several ICs lack proper decoupling capacitors near power pins",
        "ENG-003");

    EXPECT_FALSE(finding_id.empty());

    auto finding = generator_->getFinding(finding_id);
    ASSERT_TRUE(finding.has_value());
    EXPECT_EQ(finding->severity, FindingSeverity::MAJOR);
    EXPECT_EQ(finding->status, FindingStatus::OPEN);
    EXPECT_EQ(finding->title, "Missing decoupling capacitors");
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FindingWorkflow) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW,
        "BOARD-012",
        HardwareDAL::LEVEL_B,
        "Finding Workflow Test");
    generator_->registerReviewRecord(record);

    std::string finding_id = generator_->createFinding(
        record.review_id,
        FindingSeverity::CRITICAL,
        "Incorrect component value",
        "R5 has incorrect resistance value",
        "ENG-004");

    // Assign finding
    auto due_date = std::chrono::system_clock::now() + std::chrono::hours(72);
    EXPECT_EQ(generator_->assignFinding(finding_id, "ENG-005", due_date),
              StatusCode::SUCCESS);

    auto finding = generator_->getFinding(finding_id);
    EXPECT_EQ(finding->status, FindingStatus::IN_PROGRESS);
    EXPECT_EQ(finding->assigned_to, "ENG-005");

    // Resolve finding
    EXPECT_EQ(generator_->resolveFinding(finding_id,
              "Updated R5 to correct 10k value", "ECO-001"), StatusCode::SUCCESS);

    finding = generator_->getFinding(finding_id);
    EXPECT_EQ(finding->status, FindingStatus::RESOLVED);

    // Verify resolution
    EXPECT_EQ(generator_->verifyFindingResolution(finding_id, "ENG-006"),
              StatusCode::SUCCESS);

    finding = generator_->getFinding(finding_id);
    EXPECT_EQ(finding->status, FindingStatus::VERIFIED);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GetFindingsForReview) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        "BOARD-013",
        HardwareDAL::LEVEL_A,
        "Multiple Findings Test");
    generator_->registerReviewRecord(record);

    generator_->createFinding(record.review_id, FindingSeverity::MAJOR,
                             "Finding 1", "Description 1", "ENG-001");
    generator_->createFinding(record.review_id, FindingSeverity::MINOR,
                             "Finding 2", "Description 2", "ENG-002");
    generator_->createFinding(record.review_id, FindingSeverity::OBSERVATION,
                             "Finding 3", "Description 3", "ENG-003");

    auto findings = generator_->getFindingsForReview(record.review_id);
    EXPECT_EQ(findings.size(), 3);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GetOpenFindingsForBoard) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-014",
        HardwareDAL::LEVEL_B,
        "Open Findings Test");
    generator_->registerReviewRecord(record);

    std::string fid1 = generator_->createFinding(record.review_id, FindingSeverity::MAJOR,
                                                  "Open Finding", "Desc", "ENG-001");
    std::string fid2 = generator_->createFinding(record.review_id, FindingSeverity::MINOR,
                                                  "Resolved Finding", "Desc", "ENG-002");

    // Resolve one finding
    auto due = std::chrono::system_clock::now();
    generator_->assignFinding(fid2, "ENG-003", due);
    generator_->resolveFinding(fid2, "Fixed", "Evidence");
    generator_->verifyFindingResolution(fid2, "ENG-004");

    auto open_findings = generator_->getOpenFindingsForBoard("BOARD-014");
    EXPECT_EQ(open_findings.size(), 1);
    EXPECT_EQ(open_findings[0].finding_id, fid1);
}

// ============================================================================
// Action Items Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CreateActionItem) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-015",
        HardwareDAL::LEVEL_A,
        "Action Item Test");
    generator_->registerReviewRecord(record);

    auto due_date = std::chrono::system_clock::now() + std::chrono::hours(168);
    std::string action_id = generator_->createActionItem(
        record.review_id,
        "Update requirements traceability matrix",
        "Add missing links between HW-REQ-005 and SR-SIF-03",
        "ENG-007",
        due_date,
        1);

    EXPECT_FALSE(action_id.empty());

    auto action = generator_->getActionItem(action_id);
    ASSERT_TRUE(action.has_value());
    EXPECT_EQ(action->status, ActionItemStatus::OPEN);
    EXPECT_EQ(action->priority, 1);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ActionItemWorkflow) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_CONCEPTUAL_DESIGN_REVIEW,
        "BOARD-016",
        HardwareDAL::LEVEL_B,
        "Action Workflow Test");
    generator_->registerReviewRecord(record);

    auto due_date = std::chrono::system_clock::now() + std::chrono::hours(48);
    std::string action_id = generator_->createActionItem(
        record.review_id,
        "Review interface specification",
        "Verify ARINC 429 interface timing",
        "ENG-008",
        due_date,
        2);

    // Complete action
    EXPECT_EQ(generator_->completeActionItem(action_id, "ICD-REV-001"),
              StatusCode::SUCCESS);

    auto action = generator_->getActionItem(action_id);
    EXPECT_EQ(action->status, ActionItemStatus::COMPLETED);

    // Verify completion
    EXPECT_EQ(generator_->verifyActionItemCompletion(action_id, "ENG-009"),
              StatusCode::SUCCESS);

    action = generator_->getActionItem(action_id);
    EXPECT_EQ(action->status, ActionItemStatus::VERIFIED);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, AddActionItemNote) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        "BOARD-017",
        HardwareDAL::LEVEL_A,
        "Note Test");
    generator_->registerReviewRecord(record);

    auto due_date = std::chrono::system_clock::now() + std::chrono::hours(24);
    std::string action_id = generator_->createActionItem(
        record.review_id, "Test action", "Description", "ENG-010", due_date, 3);

    EXPECT_EQ(generator_->addActionItemNote(action_id, "Started analysis"),
              StatusCode::SUCCESS);
    EXPECT_EQ(generator_->addActionItemNote(action_id, "Analysis 50% complete"),
              StatusCode::SUCCESS);

    auto action = generator_->getActionItem(action_id);
    EXPECT_EQ(action->notes.size(), 2);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GetOverdueActionItems) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_IMPLEMENTATION_REVIEW,
        "BOARD-018",
        HardwareDAL::LEVEL_B,
        "Overdue Test");
    generator_->registerReviewRecord(record);

    // Create action with past due date
    auto past_due = std::chrono::system_clock::now() - std::chrono::hours(24);
    generator_->createActionItem(
        record.review_id, "Overdue action", "Should be overdue", "ENG-011",
        past_due, 1);

    auto overdue = generator_->getOverdueActionItems();
    EXPECT_GE(overdue.size(), 1);
}

// ============================================================================
// Meeting Minutes Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, RecordMeetingMinutes) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-019",
        HardwareDAL::LEVEL_A,
        "Minutes Test");
    generator_->registerReviewRecord(record);

    EXPECT_EQ(generator_->addDiscussionNote(record.review_id,
              "Discussed schematic review findings"), StatusCode::SUCCESS);
    EXPECT_EQ(generator_->addDiscussionNote(record.review_id,
              "Reviewed HDL module structure"), StatusCode::SUCCESS);

    EXPECT_EQ(generator_->recordDecision(record.review_id,
              "Approved design with conditions"), StatusCode::SUCCESS);

    EXPECT_EQ(generator_->setMinutesSummary(record.review_id,
              "HDDR completed successfully with 3 minor findings"), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->discussion_notes.size(), 2);
    EXPECT_EQ(updated->decisions.size(), 1);
    EXPECT_FALSE(updated->minutes_summary.empty());
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, SetAgenda) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-020",
        HardwareDAL::LEVEL_B,
        "Agenda Test");
    generator_->registerReviewRecord(record);

    std::vector<AgendaItem> agenda;

    AgendaItem item1;
    item1.sequence = 1;
    item1.topic = "Introduction and objectives";
    item1.duration_minutes = 10;
    item1.presenter_id = "ENG-012";
    agenda.push_back(item1);

    AgendaItem item2;
    item2.sequence = 2;
    item2.topic = "Requirements walkthrough";
    item2.duration_minutes = 60;
    item2.presenter_id = "ENG-013";
    agenda.push_back(item2);

    EXPECT_EQ(generator_->setAgenda(record.review_id, agenda), StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->agenda.size(), 2);
}

// ============================================================================
// Checklist Recording Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, RecordChecklistResults) {
    auto record = generator_->createReviewFromTemplate(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-021",
        HardwareDAL::LEVEL_A,
        {"REQ-001"},
        {"CR-HW-01"});
    generator_->registerReviewRecord(record);

    ASSERT_GT(record.checklist_results.size(), 0);

    ChecklistItemResult result;
    result.item_id = record.checklist_results[0].item_id;
    result.checked = true;
    result.passed = true;
    result.reviewer_id = "ENG-014";
    result.comments = "Requirements complete and traceable";
    result.review_timestamp = std::chrono::system_clock::now();

    EXPECT_EQ(generator_->recordChecklistResult(record.review_id, result),
              StatusCode::SUCCESS);

    auto updated = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(updated.has_value());
    EXPECT_EQ(updated->passed_items, 1);
    EXPECT_GT(updated->checklist_completion_rate, 0.0);
}

// ============================================================================
// Validation Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ValidateReviewCompleteness) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_VERIFICATION_REVIEW,
        "BOARD-022",
        HardwareDAL::LEVEL_A,
        "Validation Test");
    generator_->registerReviewRecord(record);

    // Incomplete review should have validation issues
    auto issues = generator_->validateReviewCompleteness(record.review_id);
    EXPECT_GT(issues.size(), 0);  // Should have issues (no participants, no lead, etc.)
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ValidateRequiredReviews) {
    // Register some reviews for a board
    auto hrr = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-023",
        HardwareDAL::LEVEL_A,
        "HRR");
    generator_->registerReviewRecord(hrr);
    generator_->completeReview(hrr.review_id, true, "Passed", {});
    generator_->closeReview(hrr.review_id);

    // Board should have missing reviews for DAL A
    auto missing = generator_->validateRequiredReviews("BOARD-023", HardwareDAL::LEVEL_A);
    EXPECT_GT(missing.size(), 0);  // Missing other required reviews
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CertificationReadiness) {
    // Board with incomplete reviews should not be certification ready
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-024",
        HardwareDAL::LEVEL_B,
        "Cert Ready Test");
    generator_->registerReviewRecord(record);

    EXPECT_FALSE(generator_->isBoardCertificationReady("BOARD-024"));
}

// ============================================================================
// Report Generation Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, GenerateReviewMetricsReport) {
    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-025",
        HardwareDAL::LEVEL_A,
        "Metrics Test");
    generator_->registerReviewRecord(record);

    generator_->createFinding(record.review_id, FindingSeverity::MAJOR,
                             "Test Finding", "Description", "ENG-015");

    std::string report = generator_->generateReviewMetricsReport("BOARD-025");
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("BOARD-025"), std::string::npos);
}

// ============================================================================
// Factory Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FactoryCreateDALAGenerator) {
    auto dal_a_generator = HardwareDesignReviewRecordsFactory::createDALAGenerator("/tmp/dal_a");
    EXPECT_NE(dal_a_generator, nullptr);
    dal_a_generator->shutdown();
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FactoryCreateDALBGenerator) {
    auto dal_b_generator = HardwareDesignReviewRecordsFactory::createDALBGenerator("/tmp/dal_b");
    EXPECT_NE(dal_b_generator, nullptr);
    dal_b_generator->shutdown();
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FactoryGetRequiredReviewTypes) {
    auto dal_a_types = HardwareDesignReviewRecordsFactory::getRequiredReviewTypes(
        HardwareDAL::LEVEL_A);
    EXPECT_GE(dal_a_types.size(), 5);  // Core reviews

    auto dal_c_types = HardwareDesignReviewRecordsFactory::getRequiredReviewTypes(
        HardwareDAL::LEVEL_C);
    EXPECT_LE(dal_c_types.size(), dal_a_types.size());  // DAL C has fewer required reviews
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FactoryGetRequiredParticipantRoles) {
    auto roles_a = HardwareDesignReviewRecordsFactory::getRequiredParticipantRoles(
        HardwareDesignReviewType::HARDWARE_CERTIFICATION_REVIEW,
        HardwareDAL::LEVEL_A);

    // Should include QA and certification liaison for DAL A cert review
    bool has_qa = false;
    bool has_cert = false;
    for (const auto& role : roles_a) {
        if (role == ReviewParticipantRole::QUALITY_ASSURANCE) has_qa = true;
        if (role == ReviewParticipantRole::CERTIFICATION_LIAISON) has_cert = true;
    }
    EXPECT_TRUE(has_qa);
    EXPECT_TRUE(has_cert);
}

// ============================================================================
// Callback Tests
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, ReviewStatusCallback) {
    bool callback_triggered = false;
    std::string callback_review_id;
    ReviewStatus callback_new_status;

    generator_->setReviewStatusCallback(
        [&](const std::string& review_id, ReviewStatus old_status, ReviewStatus new_status) {
            callback_triggered = true;
            callback_review_id = review_id;
            callback_new_status = new_status;
        });

    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-026",
        HardwareDAL::LEVEL_B,
        "Callback Test");
    generator_->registerReviewRecord(record);

    auto scheduled_date = std::chrono::system_clock::now();
    generator_->scheduleReview(record.review_id, scheduled_date, "Room A", "");

    EXPECT_TRUE(callback_triggered);
    EXPECT_EQ(callback_review_id, record.review_id);
    EXPECT_EQ(callback_new_status, ReviewStatus::SCHEDULED);
}

TEST_F(HardwareDesignReviewRecordsGeneratorTest, FindingCallback) {
    bool callback_triggered = false;
    FindingSeverity callback_severity;

    generator_->setFindingCallback(
        [&](const std::string& review_id, const ReviewFinding& finding) {
            callback_triggered = true;
            callback_severity = finding.severity;
        });

    auto record = generator_->createReviewRecord(
        HardwareDesignReviewType::HARDWARE_DETAILED_DESIGN_REVIEW,
        "BOARD-027",
        HardwareDAL::LEVEL_A,
        "Finding Callback Test");
    generator_->registerReviewRecord(record);

    generator_->createFinding(record.review_id, FindingSeverity::CRITICAL,
                             "Critical Issue", "Description", "ENG-016");

    EXPECT_TRUE(callback_triggered);
    EXPECT_EQ(callback_severity, FindingSeverity::CRITICAL);
}

// ============================================================================
// Integration Test
// ============================================================================

TEST_F(HardwareDesignReviewRecordsGeneratorTest, CompleteReviewLifecycle) {
    // Create review from template
    auto record = generator_->createReviewFromTemplate(
        HardwareDesignReviewType::HARDWARE_REQUIREMENTS_REVIEW,
        "BOARD-INTEGRATION",
        HardwareDAL::LEVEL_A,
        {"DOC-001", "DOC-002"},
        {"CR-HW-01", "CR-HW-02", "CR-HW-03"});
    ASSERT_EQ(generator_->registerReviewRecord(record), StatusCode::SUCCESS);

    // Add participants
    ReviewParticipant lead;
    lead.participant_id = "LEAD-001";
    lead.name = "Review Lead";
    lead.organization = "Hardware Team";
    lead.role = ReviewParticipantRole::REVIEW_LEAD;
    generator_->addParticipant(record.review_id, lead);

    ReviewParticipant qa;
    qa.participant_id = "QA-001";
    qa.name = "QA Engineer";
    qa.organization = "Quality Assurance";
    qa.role = ReviewParticipantRole::QUALITY_ASSURANCE;
    generator_->addParticipant(record.review_id, qa);

    // Schedule and start
    auto scheduled = std::chrono::system_clock::now();
    generator_->scheduleReview(record.review_id, scheduled, "Main Conference Room", "");
    generator_->startReview(record.review_id);

    // Record some checklist results
    if (!record.checklist_results.empty()) {
        ChecklistItemResult result;
        result.item_id = record.checklist_results[0].item_id;
        result.checked = true;
        result.passed = true;
        result.reviewer_id = "LEAD-001";
        result.comments = "Verified complete";
        result.review_timestamp = std::chrono::system_clock::now();
        generator_->recordChecklistResult(record.review_id, result);
    }

    // Create finding
    std::string finding_id = generator_->createFinding(
        record.review_id,
        FindingSeverity::MINOR,
        "Minor documentation issue",
        "Section 3.2 needs clarification",
        "LEAD-001");

    // Create action item
    auto due = std::chrono::system_clock::now() + std::chrono::hours(168);
    std::string action_id = generator_->createActionItem(
        record.review_id,
        "Update section 3.2",
        "Add clarification per review discussion",
        "DOC-AUTHOR",
        due,
        2,
        finding_id);

    // Record discussion and decisions
    generator_->addDiscussionNote(record.review_id, "Reviewed all requirements for completeness");
    generator_->recordDecision(record.review_id, "Requirements approved with one minor action");
    generator_->setMinutesSummary(record.review_id, "HRR completed successfully");

    // Resolve finding and action
    auto action_due = std::chrono::system_clock::now();
    generator_->assignFinding(finding_id, "DOC-AUTHOR", action_due);
    generator_->resolveFinding(finding_id, "Section 3.2 updated", "DOC-REV-001");
    generator_->verifyFindingResolution(finding_id, "LEAD-001");
    generator_->completeActionItem(action_id, "DOC-REV-001");
    generator_->verifyActionItemCompletion(action_id, "QA-001");

    // Complete and approve review
    generator_->completeReview(record.review_id, true,
                              "Review passed with all findings resolved", {});
    generator_->approveReview(record.review_id, "LEAD-001", "Approved for baselining");
    generator_->closeReview(record.review_id);

    // Verify final state
    auto final_record = generator_->getReviewRecord(record.review_id);
    ASSERT_TRUE(final_record.has_value());
    EXPECT_EQ(final_record->status, ReviewStatus::CLOSED);
    EXPECT_TRUE(final_record->review_passed);
    EXPECT_EQ(final_record->participants.size(), 2);
    EXPECT_EQ(final_record->finding_ids.size(), 1);
    EXPECT_EQ(final_record->action_item_ids.size(), 1);

    // Verify finding is resolved
    auto final_finding = generator_->getFinding(finding_id);
    ASSERT_TRUE(final_finding.has_value());
    EXPECT_EQ(final_finding->status, FindingStatus::VERIFIED);

    // Verify action is complete
    auto final_action = generator_->getActionItem(action_id);
    ASSERT_TRUE(final_action.has_value());
    EXPECT_EQ(final_action->status, ActionItemStatus::VERIFIED);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
