/**
 * @file test_sensor_interface_board_do254_compliance.cpp
 * @brief Unit tests for DO-254 Hardware Compliance Framework (SR-SIF-02/SR-SIF-03)
 *
 * Tests the SensorInterfaceBoardDO254Compliance class which implements
 * DO-254 hardware compliance tracking for sensor interface boards per:
 * - SR-SIF-03: Hardware boards interfacing with sensors shall align with
 *              DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-01: Custom hardware boards shall align with DO-254 Level A/B
 * - CR-HW-02: Hardware requirements traceable to system requirements
 * - CR-HW-03: Hardware design verification demonstrates compliance
 */

#include <gtest/gtest.h>
#include "sensor_interface_board_do254_compliance.h"
#include "hardware_compliance_tracker.h"

namespace ap {
namespace hardware {
namespace test {

class SensorInterfaceBoardDO254ComplianceTest : public ::testing::Test {
protected:
    void SetUp() override {
        compliance_ = std::make_unique<SensorInterfaceBoardDO254Compliance>();
        tracker_ = HardwareComplianceTrackerFactory::createSafetyCriticalTracker();
        compliance_->initialize(tracker_);
    }

    void TearDown() override {
        compliance_->shutdown();
    }

    std::unique_ptr<SensorInterfaceBoardDO254Compliance> compliance_;
    std::shared_ptr<HardwareComplianceTracker> tracker_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, InitializationSucceeds) {
    auto new_compliance = std::make_unique<SensorInterfaceBoardDO254Compliance>();
    auto new_tracker = HardwareComplianceTrackerFactory::createSafetyCriticalTracker();

    auto status = new_compliance->initialize(new_tracker);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    new_compliance->shutdown();
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, InitializationWithNullTrackerFails) {
    auto new_compliance = std::make_unique<SensorInterfaceBoardDO254Compliance>();

    auto status = new_compliance->initialize(nullptr);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, DoubleInitializationReturnsAlreadyInitialized) {
    auto status = compliance_->initialize(tracker_);
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

// ============================================================================
// Board Registration Tests (SR-SIF-03)
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, RegisterBoardSucceeds) {
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_name = "Air Data Interface Board";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.part_number = "PN-12345";
    record.assigned_dal = HardwareDAL::LEVEL_A;
    record.compliance_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    record.current_phase = DO254LifecyclePhase::PLANNING;

    auto status = compliance_->registerBoard(record);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = compliance_->getBoardRecord("SIB-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->board_id, "SIB-001");
    EXPECT_EQ(retrieved->assigned_dal, HardwareDAL::LEVEL_A);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, RegisterBoardWithEmptyIdFails) {
    SensorInterfaceBoardRecord record;
    record.board_id = "";

    auto status = compliance_->registerBoard(record);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, RegisterDuplicateBoardFails) {
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;

    auto status = compliance_->registerBoard(record);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = compliance_->registerBoard(record);
    EXPECT_EQ(status, StatusCode::ALREADY_EXISTS);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, UnregisterBoardSucceeds) {
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;

    compliance_->registerBoard(record);

    auto status = compliance_->unregisterBoard("SIB-001");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = compliance_->getBoardRecord("SIB-001");
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, GetBoardsByDAL) {
    // Register DAL A board
    SensorInterfaceBoardRecord dal_a_board;
    dal_a_board.board_id = "SIB-001";
    dal_a_board.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    dal_a_board.assigned_dal = HardwareDAL::LEVEL_A;
    compliance_->registerBoard(dal_a_board);

    // Register DAL B board
    SensorInterfaceBoardRecord dal_b_board;
    dal_b_board.board_id = "SIB-002";
    dal_b_board.board_type = SensorInterfaceBoardType::GPS_GNSS_INTERFACE;
    dal_b_board.assigned_dal = HardwareDAL::LEVEL_B;
    compliance_->registerBoard(dal_b_board);

    auto dal_a_boards = compliance_->getBoardsByDAL(HardwareDAL::LEVEL_A);
    EXPECT_EQ(dal_a_boards.size(), 1);
    EXPECT_EQ(dal_a_boards[0].board_id, "SIB-001");

    auto dal_b_boards = compliance_->getBoardsByDAL(HardwareDAL::LEVEL_B);
    EXPECT_EQ(dal_b_boards.size(), 1);
    EXPECT_EQ(dal_b_boards[0].board_id, "SIB-002");
}

// ============================================================================
// Requirements Management Tests (CR-HW-02)
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, AddRequirementSucceeds) {
    HardwareRequirement req;
    req.requirement_id = "HW-SIB-001";
    req.title = "Signal Integrity";
    req.description = "Maintain 90% signal quality";
    req.parent_system_requirement_id = "SR-SIF-03";
    req.dal_level = HardwareDAL::LEVEL_A;
    req.is_verified = false;

    auto status = compliance_->addRequirement(req);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = compliance_->getRequirement("HW-SIB-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->parent_system_requirement_id, "SR-SIF-03");
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, LinkRequirementToBoard) {
    // Register board
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;
    compliance_->registerBoard(record);

    // Add requirement
    HardwareRequirement req;
    req.requirement_id = "HW-SIB-001";
    req.parent_system_requirement_id = "SR-SIF-03";
    compliance_->addRequirement(req);

    // Link requirement to board
    auto status = compliance_->linkRequirementToBoard("SIB-001", "HW-SIB-001");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto board_reqs = compliance_->getBoardRequirements("SIB-001");
    EXPECT_EQ(board_reqs.size(), 1);
    EXPECT_EQ(board_reqs[0].requirement_id, "HW-SIB-001");
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, GetRequirementsByParentSystemRequirement) {
    // Add requirements traced to SR-SIF-03
    HardwareRequirement req1;
    req1.requirement_id = "HW-001";
    req1.parent_system_requirement_id = "SR-SIF-03";
    compliance_->addRequirement(req1);

    HardwareRequirement req2;
    req2.requirement_id = "HW-002";
    req2.parent_system_requirement_id = "SR-SIF-03";
    compliance_->addRequirement(req2);

    HardwareRequirement req3;
    req3.requirement_id = "HW-003";
    req3.parent_system_requirement_id = "SR-SIF-04";
    compliance_->addRequirement(req3);

    auto sr_sif_03_reqs = compliance_->getRequirementsByParent("SR-SIF-03");
    EXPECT_EQ(sr_sif_03_reqs.size(), 2);
}

// ============================================================================
// Verification Management Tests (CR-HW-03)
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, AddVerificationResultSucceeds) {
    HardwareVerificationResult result;
    result.result_id = "VR-001";
    result.requirement_id = "HW-SIB-001";
    result.method = DO254VerificationMethod::TEST;
    result.passed = true;
    result.execution_date = std::chrono::system_clock::now();

    // First add the requirement
    HardwareRequirement req;
    req.requirement_id = "HW-SIB-001";
    compliance_->addRequirement(req);

    auto status = compliance_->addVerificationResult(result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = compliance_->getVerificationResult("VR-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->passed);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, VerificationUpdatesRequirementStatus) {
    // Add requirement
    HardwareRequirement req;
    req.requirement_id = "HW-SIB-001";
    req.is_verified = false;
    compliance_->addRequirement(req);

    // Add passing verification result
    HardwareVerificationResult result;
    result.result_id = "VR-001";
    result.requirement_id = "HW-SIB-001";
    result.passed = true;
    compliance_->addVerificationResult(result);

    // Check requirement is now verified
    auto retrieved_req = compliance_->getRequirement("HW-SIB-001");
    ASSERT_TRUE(retrieved_req.has_value());
    EXPECT_TRUE(retrieved_req->is_verified);
}

// ============================================================================
// Compliance Assessment Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, AssessBoardComplianceWithFullCoverage) {
    // Register board
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;
    record.compliance_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    compliance_->registerBoard(record);

    // Add requirement with traceability
    HardwareRequirement req;
    req.requirement_id = "HW-001";
    req.parent_system_requirement_id = "SR-SIF-03";
    req.is_verified = false;
    compliance_->addRequirement(req);
    compliance_->linkRequirementToBoard("SIB-001", "HW-001");

    // Add passing verification
    HardwareVerificationResult result;
    result.result_id = "VR-001";
    result.requirement_id = "HW-001";
    result.passed = true;
    compliance_->addVerificationResult(result);

    // Assess compliance
    auto status = compliance_->assessBoardCompliance("SIB-001");
    EXPECT_EQ(status, HardwareComplianceStatus::COMPLIANT);

    auto board = compliance_->getBoardRecord("SIB-001");
    ASSERT_TRUE(board.has_value());
    EXPECT_EQ(board->compliance_percentage, 100.0);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, CheckDALCompliance) {
    // Register DAL A board
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.assigned_dal = HardwareDAL::LEVEL_A;
    compliance_->registerBoard(record);

    // Should meet DAL A requirement
    EXPECT_TRUE(compliance_->checkDALCompliance("SIB-001", HardwareDAL::LEVEL_A));

    // Should also meet lower DAL requirements (B, C, D, E)
    EXPECT_TRUE(compliance_->checkDALCompliance("SIB-001", HardwareDAL::LEVEL_B));
    EXPECT_TRUE(compliance_->checkDALCompliance("SIB-001", HardwareDAL::LEVEL_C));
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, ValidateRequirementsTraceability_CR_HW_02) {
    // Register board with requirement that has parent trace
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    compliance_->registerBoard(record);

    HardwareRequirement req_with_trace;
    req_with_trace.requirement_id = "HW-001";
    req_with_trace.parent_system_requirement_id = "SR-SIF-03";
    compliance_->addRequirement(req_with_trace);
    compliance_->linkRequirementToBoard("SIB-001", "HW-001");

    auto issues = compliance_->validateRequirementsTraceability("SIB-001");
    EXPECT_TRUE(issues.empty());

    // Add requirement without parent trace
    HardwareRequirement req_without_trace;
    req_without_trace.requirement_id = "HW-002";
    req_without_trace.parent_system_requirement_id = "";  // Missing trace!
    compliance_->addRequirement(req_without_trace);
    compliance_->linkRequirementToBoard("SIB-001", "HW-002");

    issues = compliance_->validateRequirementsTraceability("SIB-001");
    EXPECT_FALSE(issues.empty());
    EXPECT_TRUE(issues[0].find("CR-HW-02") != std::string::npos);
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, ValidateDesignVerification_CR_HW_03) {
    // Register board
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    compliance_->registerBoard(record);

    // Add unverified requirement
    HardwareRequirement req;
    req.requirement_id = "HW-001";
    req.parent_system_requirement_id = "SR-SIF-03";
    req.is_verified = false;
    compliance_->addRequirement(req);
    compliance_->linkRequirementToBoard("SIB-001", "HW-001");

    auto issues = compliance_->validateDesignVerification("SIB-001");
    EXPECT_FALSE(issues.empty());
    EXPECT_TRUE(issues[0].find("CR-HW-03") != std::string::npos);
}

// ============================================================================
// Compliance Summary Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, GetComplianceSummary) {
    // Register DAL A board
    SensorInterfaceBoardRecord dal_a;
    dal_a.board_id = "SIB-001";
    dal_a.assigned_dal = HardwareDAL::LEVEL_A;
    dal_a.compliance_status = HardwareComplianceStatus::COMPLIANT;
    compliance_->registerBoard(dal_a);

    // Register DAL B board
    SensorInterfaceBoardRecord dal_b;
    dal_b.board_id = "SIB-002";
    dal_b.assigned_dal = HardwareDAL::LEVEL_B;
    dal_b.compliance_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    compliance_->registerBoard(dal_b);

    auto summary = compliance_->getComplianceSummary();

    EXPECT_EQ(summary.total_boards, 2);
    EXPECT_EQ(summary.dal_a_boards, 1);
    EXPECT_EQ(summary.dal_b_boards, 1);
    EXPECT_EQ(summary.compliant_boards, 1);
}

// ============================================================================
// Factory Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, FactoryCreatesDALACompliance) {
    auto dal_a_compliance = SensorInterfaceBoardDO254Factory::createDALACompliance();
    ASSERT_NE(dal_a_compliance, nullptr);
    dal_a_compliance->shutdown();
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, FactoryCreatesDALBCompliance) {
    auto dal_b_compliance = SensorInterfaceBoardDO254Factory::createDALBCompliance();
    ASSERT_NE(dal_b_compliance, nullptr);
    dal_b_compliance->shutdown();
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, FactoryCreatesStandardBoardRecord) {
    auto record = SensorInterfaceBoardDO254Factory::createStandardBoardRecord(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "SIB-ADC-001",
        "PN-12345");

    EXPECT_EQ(record.board_id, "SIB-ADC-001");
    EXPECT_EQ(record.board_type, SensorInterfaceBoardType::AIR_DATA_INTERFACE);
    EXPECT_EQ(record.assigned_dal, HardwareDAL::LEVEL_A);  // Air data is DAL A
    EXPECT_FALSE(record.dal_justification.empty());
}

TEST_F(SensorInterfaceBoardDO254ComplianceTest, FactoryAddsStandardRequirements) {
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;
    compliance_->registerBoard(record);

    SensorInterfaceBoardDO254Factory::addStandardRequirements(
        *compliance_,
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "SIB-001");

    auto reqs = compliance_->getBoardRequirements("SIB-001");
    EXPECT_GE(reqs.size(), 4);  // At least 4 standard requirements

    // Verify requirements are traced to SR-SIF-03
    bool has_sr_sif_03_trace = false;
    for (const auto& req : reqs) {
        if (req.parent_system_requirement_id == "SR-SIF-03") {
            has_sr_sif_03_trace = true;
            break;
        }
    }
    EXPECT_TRUE(has_sr_sif_03_trace);
}

// ============================================================================
// Lifecycle Phase Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, UpdateBoardPhase) {
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.current_phase = DO254LifecyclePhase::PLANNING;
    compliance_->registerBoard(record);

    auto status = compliance_->updateBoardPhase("SIB-001",
                                                DO254LifecyclePhase::DETAILED_DESIGN);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto board = compliance_->getBoardRecord("SIB-001");
    ASSERT_TRUE(board.has_value());
    EXPECT_EQ(board->current_phase, DO254LifecyclePhase::DETAILED_DESIGN);
}

// ============================================================================
// Report Generation Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, GenerateComplianceReport) {
    // Setup test data
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.board_name = "Test Board";
    record.board_type = SensorInterfaceBoardType::AIR_DATA_INTERFACE;
    record.assigned_dal = HardwareDAL::LEVEL_A;
    record.compliance_status = HardwareComplianceStatus::COMPLIANT;
    record.compliance_percentage = 100.0;
    compliance_->registerBoard(record);

    std::string report = compliance_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("DO-254") != std::string::npos);
    EXPECT_TRUE(report.find("SR-SIF-03") != std::string::npos);
    EXPECT_TRUE(report.find("SIB-001") != std::string::npos);
    EXPECT_TRUE(report.find("Level A") != std::string::npos);
}

// ============================================================================
// Callback Tests
// ============================================================================

TEST_F(SensorInterfaceBoardDO254ComplianceTest, ComplianceStatusCallback) {
    bool callback_called = false;
    std::string callback_board_id;
    HardwareComplianceStatus old_status, new_status;

    compliance_->setComplianceStatusCallback(
        [&](const std::string& id, HardwareComplianceStatus old_s,
            HardwareComplianceStatus new_s) {
            callback_called = true;
            callback_board_id = id;
            old_status = old_s;
            new_status = new_s;
        });

    // Register board and trigger compliance assessment
    SensorInterfaceBoardRecord record;
    record.board_id = "SIB-001";
    record.compliance_status = HardwareComplianceStatus::NON_COMPLIANT;
    compliance_->registerBoard(record);

    // Add verified requirement to change compliance
    HardwareRequirement req;
    req.requirement_id = "HW-001";
    req.parent_system_requirement_id = "SR-SIF-03";
    compliance_->addRequirement(req);
    compliance_->linkRequirementToBoard("SIB-001", "HW-001");

    HardwareVerificationResult result;
    result.result_id = "VR-001";
    result.requirement_id = "HW-001";
    result.passed = true;
    compliance_->addVerificationResult(result);

    compliance_->assessBoardCompliance("SIB-001");

    EXPECT_TRUE(callback_called);
    EXPECT_EQ(callback_board_id, "SIB-001");
}

} // namespace test
} // namespace hardware
} // namespace ap
