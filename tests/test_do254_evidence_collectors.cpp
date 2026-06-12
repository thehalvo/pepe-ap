#include <gtest/gtest.h>
#include "do254_requirements_phase_evidence_collector.h"
#include "do254_detailed_design_phase_evidence_collector.h"
#include "do254_coverage_analysis_evidence_collector.h"
#include "hardware_evidence_aggregator.h"
#include <memory>
#include <filesystem>

namespace ap {
namespace hardware {
namespace evidence {
namespace test {

/**
 * @brief Test fixture for RequirementsPhaseEvidenceCollector tests
 *
 * Tests requirements phase evidence collection for DO-254 compliance per:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 */
class RequirementsPhaseEvidenceCollectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        collector_ = std::make_unique<RequirementsPhaseEvidenceCollector>();

        RequirementsPhaseCollectorConfig config;
        config.output_directory = "/tmp/req_evidence_test";
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.enforce_dal_requirements = true;
        config.require_bidirectional_traceability = true;
        config.require_derived_requirement_rationale = true;
        config.require_safety_impact_assessment = false;
        config.minimum_reviews_per_hrd = 1;
        config.generate_html_reports = true;
        config.generate_json_summaries = true;

        auto status = collector_->initialize(config);
        ASSERT_EQ(status, StatusCode::OK);
    }

    void TearDown() override {
        if (collector_) {
            collector_->shutdown();
        }
    }

    std::unique_ptr<RequirementsPhaseEvidenceCollector> collector_;
};

TEST_F(RequirementsPhaseEvidenceCollectorTest, InitializationSuccess) {
    collector_->shutdown();

    RequirementsPhaseCollectorConfig config;
    config.output_directory = "/tmp/req_evidence_test";
    auto status = collector_->initialize(config);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, RegisterPHACDocument) {
    PHACDocumentRecord phac;
    phac.document_id = "PHAC-001";
    phac.document_title = "Plan for Hardware Aspects of Certification";
    phac.version = "1.0";
    phac.author = "Test Author";
    phac.assigned_dal = HardwareDAL::LEVEL_B;
    phac.system_overview = "System overview content";
    phac.certification_basis = "DO-254";
    phac.hardware_overview = "Hardware overview content";
    phac.hardware_design_lifecycle = "Lifecycle description";
    phac.hardware_verification_approach = "Verification approach";
    phac.hardware_configuration_management = "CM approach";
    phac.status = "DRAFT";
    phac.approved = false;

    auto status = collector_->registerPHACDocument(phac);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getPHACDocument("PHAC-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->document_title, "Plan for Hardware Aspects of Certification");
    EXPECT_EQ(retrieved->assigned_dal, HardwareDAL::LEVEL_B);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, UpdatePHACStatus) {
    PHACDocumentRecord phac;
    phac.document_id = "PHAC-002";
    phac.document_title = "PHAC Document";
    phac.assigned_dal = HardwareDAL::LEVEL_A;
    phac.status = "DRAFT";
    phac.approved = false;

    collector_->registerPHACDocument(phac);
    auto status = collector_->updatePHACStatus("PHAC-002", true, "Approver Name");
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getPHACDocument("PHAC-002");
    EXPECT_TRUE(retrieved->approved);
    EXPECT_EQ(retrieved->status, "APPROVED");
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, RegisterHardwareRequirement) {
    HardwareRequirementRecord req;
    req.requirement_id = "HW-REQ-001";
    req.requirement_text = "The hardware shall process sensor data at 50 Hz";
    req.requirement_type = HardwareRequirementType::FUNCTIONAL;
    req.dal_level = HardwareDAL::LEVEL_B;
    req.source_system_requirement_id = "SYS-REQ-100";
    req.traceability_rationale = "Derived from system timing requirement";
    req.is_derived = false;
    req.verification_method = "Test";
    req.acceptance_criteria = "Processing rate verified by measurement";
    req.validation_status = RequirementValidationStatus::NOT_VALIDATED;

    auto status = collector_->registerHardwareRequirement(req);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getHardwareRequirement("HW-REQ-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->requirement_type, HardwareRequirementType::FUNCTIONAL);
    EXPECT_EQ(retrieved->source_system_requirement_id, "SYS-REQ-100");
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, RegisterTraceabilityLink) {
    SystemToHardwareTraceabilityLink link;
    link.link_id = "TRACE-001";
    link.system_requirement_id = "SYS-REQ-100";
    link.system_requirement_text = "System shall process data in real time";
    link.hardware_requirement_id = "HW-REQ-001";
    link.hardware_requirement_text = "Hardware shall process at 50 Hz";
    link.traceability_type = "ALLOCATION";
    link.allocation_rationale = "Timing requirement allocated to hardware";
    link.bidirectional_verified = true;

    auto status = collector_->registerTraceabilityLink(link);
    EXPECT_EQ(status, StatusCode::OK);

    auto links = collector_->getTraceabilityLinksForRequirement("HW-REQ-001");
    EXPECT_EQ(links.size(), 1);
    EXPECT_EQ(links[0].system_requirement_id, "SYS-REQ-100");
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, CalculateTraceabilityCoverage) {
    HardwareRequirementRecord req1;
    req1.requirement_id = "HW-REQ-010";
    req1.is_derived = false;
    req1.requirement_type = HardwareRequirementType::FUNCTIONAL;
    collector_->registerHardwareRequirement(req1);

    HardwareRequirementRecord req2;
    req2.requirement_id = "HW-REQ-011";
    req2.is_derived = false;
    req2.requirement_type = HardwareRequirementType::PERFORMANCE;
    collector_->registerHardwareRequirement(req2);

    SystemToHardwareTraceabilityLink link;
    link.link_id = "TRACE-010";
    link.hardware_requirement_id = "HW-REQ-010";
    link.system_requirement_id = "SYS-010";
    collector_->registerTraceabilityLink(link);

    double coverage = collector_->calculateTraceabilityCoverage("");
    EXPECT_EQ(coverage, 50.0);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, GetUntraceableRequirements) {
    HardwareRequirementRecord req;
    req.requirement_id = "HW-REQ-UNTRACED";
    req.is_derived = false;
    req.requirement_type = HardwareRequirementType::INTERFACE;
    collector_->registerHardwareRequirement(req);

    auto untraced = collector_->getUntraceableRequirements();
    EXPECT_GE(untraced.size(), 1);

    bool found = std::find(untraced.begin(), untraced.end(), "HW-REQ-UNTRACED") != untraced.end();
    EXPECT_TRUE(found);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, RecordRequirementsReview) {
    RequirementsReviewRecord review;
    review.review_id = "REV-001";
    review.review_type = "HRD Review";
    review.review_date = std::chrono::system_clock::now();
    review.review_lead = "Review Lead";
    review.reviewers = {"Reviewer 1", "Reviewer 2"};
    review.document_id = "HRD-001";
    review.overall_disposition = "APPROVED";
    review.total_findings = 2;
    review.critical_findings = 0;
    review.major_findings = 1;
    review.minor_findings = 1;

    auto status = collector_->recordRequirementsReview(review);
    EXPECT_EQ(status, StatusCode::OK);

    auto reviews = collector_->getReviewsForDocument("HRD-001");
    EXPECT_EQ(reviews.size(), 1);
    EXPECT_EQ(reviews[0].total_findings, 2);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, GenerateEvidenceSummary) {
    PHACDocumentRecord phac;
    phac.document_id = "PHAC-SUM";
    phac.approved = true;
    phac.assigned_dal = HardwareDAL::LEVEL_B;
    collector_->registerPHACDocument(phac);

    auto summary = collector_->generateEvidenceSummary("TEST-COMP");
    EXPECT_EQ(summary.component_id, "TEST-COMP");
    EXPECT_TRUE(summary.phac_approved);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, FactoryDALACollector) {
    auto dal_a_collector = RequirementsPhaseEvidenceCollectorFactory::createDALACollector("/tmp/dal_a_test");
    EXPECT_NE(dal_a_collector, nullptr);
}

TEST_F(RequirementsPhaseEvidenceCollectorTest, FactoryDALBCollector) {
    auto dal_b_collector = RequirementsPhaseEvidenceCollectorFactory::createDALBCollector("/tmp/dal_b_test");
    EXPECT_NE(dal_b_collector, nullptr);
}

/**
 * @brief Test fixture for DetailedDesignPhaseEvidenceCollector tests
 */
class DetailedDesignPhaseEvidenceCollectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        collector_ = std::make_unique<DetailedDesignPhaseEvidenceCollector>();

        DetailedDesignPhaseCollectorConfig config;
        config.output_directory = "/tmp/design_evidence_test";
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.enforce_dal_requirements = true;
        config.require_design_traceability = true;
        config.require_hdl_reviews = true;
        config.minimum_design_reviews = 1;
        config.generate_html_reports = true;

        auto status = collector_->initialize(config);
        ASSERT_EQ(status, StatusCode::OK);
    }

    void TearDown() override {
        if (collector_) {
            collector_->shutdown();
        }
    }

    std::unique_ptr<DetailedDesignPhaseEvidenceCollector> collector_;
};

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, InitializationSuccess) {
    collector_->shutdown();

    DetailedDesignPhaseCollectorConfig config;
    config.output_directory = "/tmp/design_evidence_test";
    auto status = collector_->initialize(config);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, RegisterArchitectureSpec) {
    HardwareArchitectureSpec has;
    has.document_id = "HAS-001";
    has.document_title = "Hardware Architecture Specification";
    has.version = "1.0";
    has.component_id = "COMP-001";
    has.dal_level = HardwareDAL::LEVEL_B;
    has.system_context = "System context description";
    has.hardware_overview = "Hardware overview";
    has.functional_blocks = {"Block A", "Block B"};
    has.interfaces = {"Interface 1", "Interface 2"};
    has.requirements_coverage_percent = 100.0;
    has.status = "DRAFT";
    has.approved = false;

    auto status = collector_->registerArchitectureSpec(has);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getArchitectureSpec("HAS-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->component_id, "COMP-001");
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, RegisterHDLArtifact) {
    HDLCodeArtifact artifact;
    artifact.artifact_id = "HDL-001";
    artifact.file_path = "/path/to/sensor_interface.vhd";
    artifact.file_name = "sensor_interface.vhd";
    artifact.module_name = "sensor_interface";
    artifact.language = HDLLanguage::VHDL_2008;
    artifact.version = "1.0";
    artifact.lines_of_code = 500;
    artifact.comment_lines = 100;
    artifact.dal_level = HardwareDAL::LEVEL_B;
    artifact.input_port_count = 10;
    artifact.output_port_count = 8;
    artifact.process_count = 5;
    artifact.traceability_status = DesignTraceabilityStatus::NOT_TRACED;
    artifact.peer_reviewed = false;
    artifact.synthesizable = true;

    auto status = collector_->registerHDLArtifact(artifact);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getHDLArtifact("HDL-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->module_name, "sensor_interface");
    EXPECT_EQ(retrieved->lines_of_code, 500);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, UpdateHDLReviewStatus) {
    HDLCodeArtifact artifact;
    artifact.artifact_id = "HDL-002";
    artifact.module_name = "arinc429_rx";
    artifact.peer_reviewed = false;
    collector_->registerHDLArtifact(artifact);

    auto status = collector_->updateHDLReviewStatus("HDL-002", true, "John Doe", "Code review passed");
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getHDLArtifact("HDL-002");
    EXPECT_TRUE(retrieved->peer_reviewed);
    EXPECT_EQ(retrieved->reviewer, "John Doe");
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, LinkHDLToRequirement) {
    HDLCodeArtifact artifact;
    artifact.artifact_id = "HDL-003";
    artifact.module_name = "test_module";
    artifact.traceability_status = DesignTraceabilityStatus::NOT_TRACED;
    collector_->registerHDLArtifact(artifact);

    auto status = collector_->linkHDLToRequirement("HDL-003", "HW-REQ-100");
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getHDLArtifact("HDL-003");
    EXPECT_EQ(retrieved->traceability_status, DesignTraceabilityStatus::FULLY_TRACED);
    EXPECT_EQ(retrieved->traced_requirements.size(), 1);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, RecordDesignReview) {
    DesignReviewRecord review;
    review.review_id = "DREV-001";
    review.review_type = DesignReviewType::HARDWARE_DESIGN_REVIEW;
    review.review_date = std::chrono::system_clock::now();
    review.review_lead = "Lead Reviewer";
    review.design_document_id = "HAS-001";
    review.overall_disposition = "APPROVED";
    review.total_findings = 3;
    review.critical_findings = 0;
    review.major_findings = 1;
    review.minor_findings = 2;

    auto status = collector_->recordDesignReview(review);
    EXPECT_EQ(status, StatusCode::OK);

    auto reviews = collector_->getReviewsForDocument("HAS-001");
    EXPECT_EQ(reviews.size(), 1);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, CalculateDesignTraceability) {
    HDLCodeArtifact artifact1;
    artifact1.artifact_id = "HDL-T1";
    artifact1.module_name = "module_traced";
    artifact1.traced_requirements = {"REQ-001"};
    collector_->registerHDLArtifact(artifact1);

    HDLCodeArtifact artifact2;
    artifact2.artifact_id = "HDL-T2";
    artifact2.module_name = "module_untraced";
    collector_->registerHDLArtifact(artifact2);

    double coverage = collector_->calculateDesignTraceabilityCoverage("");
    EXPECT_EQ(coverage, 50.0);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, GenerateEvidenceSummary) {
    HardwareArchitectureSpec has;
    has.document_id = "HAS-SUM";
    has.component_id = "COMP-SUM";
    has.approved = true;
    has.dal_level = HardwareDAL::LEVEL_B;
    collector_->registerArchitectureSpec(has);

    auto summary = collector_->generateEvidenceSummary("COMP-SUM");
    EXPECT_EQ(summary.component_id, "COMP-SUM");
    EXPECT_TRUE(summary.has_approved);
}

TEST_F(DetailedDesignPhaseEvidenceCollectorTest, FactoryDALACollector) {
    auto dal_a_collector = DetailedDesignPhaseEvidenceCollectorFactory::createDALACollector("/tmp/design_dal_a");
    EXPECT_NE(dal_a_collector, nullptr);
}

/**
 * @brief Test fixture for CoverageAnalysisEvidenceCollector tests
 */
class CoverageAnalysisEvidenceCollectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        collector_ = std::make_unique<CoverageAnalysisEvidenceCollector>();

        CoverageAnalysisCollectorConfig config;
        config.output_directory = "/tmp/coverage_evidence_test";
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.enforce_dal_requirements = true;
        config.dal_a_statement_coverage = 100.0;
        config.dal_a_branch_coverage = 100.0;
        config.dal_a_toggle_coverage = 100.0;
        config.dal_b_statement_coverage = 100.0;
        config.dal_b_branch_coverage = 100.0;
        config.dal_b_toggle_coverage = 95.0;
        config.dal_c_statement_coverage = 80.0;
        config.require_gap_justification = true;
        config.generate_html_reports = true;

        auto status = collector_->initialize(config);
        ASSERT_EQ(status, StatusCode::OK);
    }

    void TearDown() override {
        if (collector_) {
            collector_->shutdown();
        }
    }

    std::unique_ptr<CoverageAnalysisEvidenceCollector> collector_;
};

TEST_F(CoverageAnalysisEvidenceCollectorTest, InitializationSuccess) {
    collector_->shutdown();

    CoverageAnalysisCollectorConfig config;
    config.output_directory = "/tmp/coverage_evidence_test";
    auto status = collector_->initialize(config);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, RecordAnalysisRun) {
    CoverageAnalysisRun run;
    run.run_id = "COV-RUN-001";
    run.run_name = "Regression Coverage";
    run.run_date = std::chrono::system_clock::now();
    run.run_by = "Test Engineer";
    run.tool_type = CoverageToolType::QUESTA;
    run.tool_name = "Questa Sim";
    run.tool_version = "2023.1";
    run.target_dal = HardwareDAL::LEVEL_B;
    run.overall_statement_coverage = 98.5;
    run.overall_branch_coverage = 95.2;
    run.overall_toggle_coverage = 92.0;
    run.run_status = "COMPLETE";
    run.analysis_complete = true;

    auto status = collector_->recordAnalysisRun(run);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getAnalysisRun("COV-RUN-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->overall_statement_coverage, 98.5);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, RecordModuleCoverage) {
    ModuleCoverageSummary summary;
    summary.module_id = "MOD-001";
    summary.module_name = "arinc429_receiver";
    summary.dal_level = HardwareDAL::LEVEL_B;
    summary.statement_coverage = 100.0;
    summary.branch_coverage = 100.0;
    summary.condition_coverage = 98.0;
    summary.toggle_coverage = 96.0;
    summary.fsm_state_coverage = 100.0;
    summary.fsm_transition_coverage = 95.0;
    summary.total_statements = 500;
    summary.covered_statements = 500;
    summary.total_branches = 200;
    summary.covered_branches = 200;
    summary.meets_dal_requirements = true;

    auto status = collector_->recordModuleCoverage(summary);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getModuleCoverage("MOD-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->statement_coverage, 100.0);
    EXPECT_TRUE(retrieved->meets_dal_requirements);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, RecordCoverageGap) {
    CoverageGapRecord gap;
    gap.gap_id = "GAP-001";
    gap.module_id = "MOD-001";
    gap.source_file = "arinc429_rx.vhd";
    gap.source_line = 150;
    gap.metric_type = CoverageMetricType::BRANCH;
    gap.description = "Error handling branch not covered";
    gap.gap_category = "DEFENSIVE_CODE";
    gap.is_dead_code = false;
    gap.is_defensive_code = true;
    gap.resolved = false;

    auto status = collector_->recordCoverageGap(gap);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getCoverageGap("GAP-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->metric_type, CoverageMetricType::BRANCH);
    EXPECT_FALSE(retrieved->resolved);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, UpdateGapResolution) {
    CoverageGapRecord gap;
    gap.gap_id = "GAP-002";
    gap.module_id = "MOD-002";
    gap.metric_type = CoverageMetricType::TOGGLE;
    gap.resolved = false;
    collector_->recordCoverageGap(gap);

    auto status = collector_->updateGapResolution(
        "GAP-002",
        "ADDITIONAL_TEST",
        "Added test case to cover signal toggle",
        "TC-500"
    );
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getCoverageGap("GAP-002");
    EXPECT_TRUE(retrieved->resolved);
    EXPECT_EQ(retrieved->resolution_type, "ADDITIONAL_TEST");
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, ApproveGapExclusion) {
    CoverageGapRecord gap;
    gap.gap_id = "GAP-003";
    gap.module_id = "MOD-003";
    gap.metric_type = CoverageMetricType::STATEMENT;
    gap.is_dead_code = true;
    gap.resolved = false;
    collector_->recordCoverageGap(gap);

    auto status = collector_->approveGapExclusion(
        "GAP-003",
        "Dead code identified by static analysis, unreachable in normal operation",
        "No safety impact as code is unreachable",
        "Safety Engineer"
    );
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getCoverageGap("GAP-003");
    EXPECT_TRUE(retrieved->exclusion_approved);
    EXPECT_TRUE(retrieved->resolved);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, RecordCoverageClosure) {
    CoverageClosureRecord closure;
    closure.closure_id = "CLOSE-001";
    closure.component_id = "COMP-001";
    closure.dal_level = HardwareDAL::LEVEL_B;
    closure.closure_date = std::chrono::system_clock::now();
    closure.closure_engineer = "Coverage Engineer";
    closure.reviewer = "Review Engineer";
    closure.approver = "DER";
    closure.final_statement_coverage = 100.0;
    closure.final_branch_coverage = 100.0;
    closure.final_toggle_coverage = 96.0;
    closure.total_gaps_identified = 10;
    closure.gaps_closed_by_test = 8;
    closure.gaps_justified_excluded = 2;
    closure.required_coverage_percent = 100.0;
    closure.meets_dal_requirements = true;
    closure.approved = false;

    auto status = collector_->recordCoverageClosure(closure);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getCoverageClosure("CLOSE-001");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->meets_dal_requirements);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, ApproveCoverageClosure) {
    CoverageClosureRecord closure;
    closure.closure_id = "CLOSE-002";
    closure.component_id = "COMP-002";
    closure.dal_level = HardwareDAL::LEVEL_B;
    closure.meets_dal_requirements = true;
    closure.approved = false;
    collector_->recordCoverageClosure(closure);

    auto status = collector_->approveCoverageClosure(
        "CLOSE-002",
        "DER Approver",
        "Coverage closure approved for certification"
    );
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = collector_->getCoverageClosure("CLOSE-002");
    EXPECT_TRUE(retrieved->approved);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, IsCoverageClosureAchieved) {
    CoverageClosureRecord closure;
    closure.closure_id = "CLOSE-003";
    closure.component_id = "COMP-003";
    closure.dal_level = HardwareDAL::LEVEL_B;
    closure.meets_dal_requirements = true;
    closure.approved = true;
    collector_->recordCoverageClosure(closure);

    bool achieved = collector_->isCoverageClosureAchieved("COMP-003", HardwareDAL::LEVEL_B);
    EXPECT_TRUE(achieved);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, GetRequiredCoverageForDAL) {
    double dal_a_statement = collector_->getRequiredCoverageForDAL(
        HardwareDAL::LEVEL_A, CoverageMetricType::STATEMENT);
    EXPECT_EQ(dal_a_statement, 100.0);

    double dal_b_toggle = collector_->getRequiredCoverageForDAL(
        HardwareDAL::LEVEL_B, CoverageMetricType::TOGGLE);
    EXPECT_EQ(dal_b_toggle, 95.0);

    double dal_c_statement = collector_->getRequiredCoverageForDAL(
        HardwareDAL::LEVEL_C, CoverageMetricType::STATEMENT);
    EXPECT_EQ(dal_c_statement, 80.0);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, CalculateAggregateCoverage) {
    ModuleCoverageSummary mod1;
    mod1.module_id = "AGG-MOD-1";
    mod1.statement_coverage = 100.0;
    mod1.branch_coverage = 95.0;
    mod1.toggle_coverage = 90.0;
    collector_->recordModuleCoverage(mod1);

    ModuleCoverageSummary mod2;
    mod2.module_id = "AGG-MOD-2";
    mod2.statement_coverage = 98.0;
    mod2.branch_coverage = 97.0;
    mod2.toggle_coverage = 94.0;
    collector_->recordModuleCoverage(mod2);

    auto coverage = collector_->calculateAggregateCoverage("");
    EXPECT_EQ(coverage["statement_coverage"], 99.0);
    EXPECT_EQ(coverage["branch_coverage"], 96.0);
    EXPECT_EQ(coverage["toggle_coverage"], 92.0);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, GenerateEvidenceSummary) {
    CoverageAnalysisRun run;
    run.run_id = "SUM-RUN";
    run.analysis_complete = true;
    collector_->recordAnalysisRun(run);

    auto summary = collector_->generateEvidenceSummary("TEST-COMP");
    EXPECT_EQ(summary.component_id, "TEST-COMP");
    EXPECT_GE(summary.total_analysis_runs, 1);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, FactoryDALACollector) {
    auto dal_a_collector = CoverageAnalysisEvidenceCollectorFactory::createDALACollector("/tmp/cov_dal_a");
    EXPECT_NE(dal_a_collector, nullptr);
}

TEST_F(CoverageAnalysisEvidenceCollectorTest, FactoryDALBCollector) {
    auto dal_b_collector = CoverageAnalysisEvidenceCollectorFactory::createDALBCollector("/tmp/cov_dal_b");
    EXPECT_NE(dal_b_collector, nullptr);
}

} // namespace test
} // namespace evidence
} // namespace hardware
} // namespace ap
