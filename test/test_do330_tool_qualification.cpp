#include <gtest/gtest.h>
#include "do330_tool_qualification.h"
#include <chrono>
#include <filesystem>
#include <fstream>

namespace ap {
namespace test {

class DO330ToolQualificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = &DO330ToolQualificationManager::getInstance();
    }

    DO330ToolQualificationManager* manager_;
};

TEST_F(DO330ToolQualificationTest, TQLToStringConversion) {
    EXPECT_EQ(tqlToString(ToolQualificationLevel::TQL_1), "TQL-1");
    EXPECT_EQ(tqlToString(ToolQualificationLevel::TQL_2), "TQL-2");
    EXPECT_EQ(tqlToString(ToolQualificationLevel::TQL_3), "TQL-3");
    EXPECT_EQ(tqlToString(ToolQualificationLevel::TQL_4), "TQL-4");
    EXPECT_EQ(tqlToString(ToolQualificationLevel::TQL_5), "TQL-5");
}

TEST_F(DO330ToolQualificationTest, StringToTQLConversion) {
    EXPECT_EQ(stringToTQL("TQL-1"), ToolQualificationLevel::TQL_1);
    EXPECT_EQ(stringToTQL("TQL1"), ToolQualificationLevel::TQL_1);
    EXPECT_EQ(stringToTQL("TQL-2"), ToolQualificationLevel::TQL_2);
    EXPECT_EQ(stringToTQL("TQL-3"), ToolQualificationLevel::TQL_3);
    EXPECT_EQ(stringToTQL("TQL-4"), ToolQualificationLevel::TQL_4);
    EXPECT_EQ(stringToTQL("TQL-5"), ToolQualificationLevel::TQL_5);
    EXPECT_EQ(stringToTQL("invalid"), ToolQualificationLevel::TQL_5);
}

TEST_F(DO330ToolQualificationTest, GetTQLForDAL) {
    // Output becomes airborne software and can insert errors
    EXPECT_EQ(getTQLForDAL("A", true, true), ToolQualificationLevel::TQL_1);

    // Output becomes airborne software but cannot insert errors
    EXPECT_EQ(getTQLForDAL("A", true, false), ToolQualificationLevel::TQL_2);

    // Verification tool for DAL A
    EXPECT_EQ(getTQLForDAL("A", false, false), ToolQualificationLevel::TQL_3);

    // Verification tool for DAL B
    EXPECT_EQ(getTQLForDAL("B", false, false), ToolQualificationLevel::TQL_3);

    // Lower DAL tools
    EXPECT_EQ(getTQLForDAL("C", false, false), ToolQualificationLevel::TQL_5);
    EXPECT_EQ(getTQLForDAL("D", false, false), ToolQualificationLevel::TQL_5);
}

TEST_F(DO330ToolQualificationTest, RegisterCertificationTool) {
    CertificationToolEntry entry;
    entry.tool_id = "TEST-001";
    entry.tool_name = "test_tool.py";
    entry.tool_path = "tools/test_tool.py";
    entry.tool_version = "1.0.0";
    entry.tool_description = "Test certification tool";
    entry.required_tql = ToolQualificationLevel::TQL_2;
    entry.dal_applications = {"A", "B"};
    entry.certification_dependencies = {"CR-SW-01"};
    entry.qualification_required = true;
    entry.independent_verification_available = false;
    entry.qualification_status = "Requires Qualification";

    EXPECT_TRUE(manager_->registerCertificationTool(entry));

    auto tools = manager_->getRegisteredTools();
    bool found = false;
    for (const auto& tool : tools) {
        if (tool.tool_name == "test_tool.py") {
            found = true;
            EXPECT_EQ(tool.tool_id, "TEST-001");
            EXPECT_EQ(tool.required_tql, ToolQualificationLevel::TQL_2);
            break;
        }
    }
    EXPECT_TRUE(found);
}

TEST_F(DO330ToolQualificationTest, CreateTOR) {
    auto tor = manager_->createTOR(
        "test_tool.py",
        "2.0.0",
        "Test tool for verification",
        {"Unit testing", "Integration testing"});

    EXPECT_FALSE(tor.tor_document_id.empty());
    EXPECT_EQ(tor.tool_name, "test_tool.py");
    EXPECT_EQ(tor.tool_version, "2.0.0");
    EXPECT_EQ(tor.tool_purpose, "Test tool for verification");
    EXPECT_EQ(tor.intended_uses.size(), 2);
    EXPECT_EQ(tor.approval_status, "Draft");
}

TEST_F(DO330ToolQualificationTest, CreateTQP) {
    std::vector<std::string> activities = {
        "Requirements definition",
        "Test development",
        "Verification execution"
    };

    auto tqp = manager_->createTQP(
        "test_tool.py",
        "2.0.0",
        ToolQualificationLevel::TQL_2,
        activities);

    EXPECT_FALSE(tqp.tqp_document_id.empty());
    EXPECT_EQ(tqp.tool_name, "test_tool.py");
    EXPECT_EQ(tqp.target_tql, ToolQualificationLevel::TQL_2);
    EXPECT_EQ(tqp.qualification_activities.size(), 3);
    EXPECT_FALSE(tqp.applicable_do330_objectives.empty());
}

TEST_F(DO330ToolQualificationTest, GenerateObjectivesChecklistTQL1) {
    auto checklist = manager_->generateObjectivesChecklist(
        "tql1_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_1);

    EXPECT_FALSE(checklist.checklist_id.empty());
    EXPECT_EQ(checklist.tql, ToolQualificationLevel::TQL_1);
    EXPECT_GT(checklist.total_applicable_objectives, 0);
    EXPECT_EQ(checklist.total_satisfied_objectives, 0);
    EXPECT_EQ(checklist.compliance_percentage, 0.0);

    // TQL-1 should have development objectives
    EXPECT_FALSE(checklist.development_objectives.empty());
}

TEST_F(DO330ToolQualificationTest, GenerateObjectivesChecklistTQL2) {
    auto checklist = manager_->generateObjectivesChecklist(
        "tql2_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    EXPECT_EQ(checklist.tql, ToolQualificationLevel::TQL_2);

    // TQL-2 should not have development objectives
    EXPECT_TRUE(checklist.development_objectives.empty());

    // But should have verification objectives
    EXPECT_FALSE(checklist.verification_objectives.empty());
}

TEST_F(DO330ToolQualificationTest, GenerateObjectivesChecklistTQL5) {
    auto checklist = manager_->generateObjectivesChecklist(
        "tql5_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_5);

    EXPECT_EQ(checklist.tql, ToolQualificationLevel::TQL_5);

    // TQL-5 has minimal requirements
    EXPECT_TRUE(checklist.development_objectives.empty());
    EXPECT_TRUE(checklist.qa_objectives.empty());
}

TEST_F(DO330ToolQualificationTest, CreateQualificationTestCase) {
    auto test = manager_->createQualificationTest(
        "test_tool.py",
        "Valid Input Test",
        "Verify tool processes valid input correctly",
        {"TOR-1", "TVE-5"});

    EXPECT_FALSE(test.test_case_id.empty());
    EXPECT_EQ(test.tool_name, "test_tool.py");
    EXPECT_EQ(test.test_name, "Valid Input Test");
    EXPECT_EQ(test.requirements_verified.size(), 2);
    EXPECT_EQ(test.execution_status, "Not Executed");
    EXPECT_EQ(test.test_verdict, "Pending");
}

TEST_F(DO330ToolQualificationTest, ExecuteQualificationTest) {
    auto test = manager_->createQualificationTest(
        "test_tool.py",
        "Simple Test",
        "Simple test execution",
        {"TOR-1"});

    auto pass_executor = [](const QualificationTestCase&) { return true; };
    auto fail_executor = [](const QualificationTestCase&) { return false; };

    // Test passing case
    EXPECT_TRUE(manager_->executeQualificationTest(test, pass_executor));
    EXPECT_EQ(test.execution_status, "Completed");
    EXPECT_EQ(test.test_verdict, "Pass");

    // Reset and test failing case
    test.execution_status = "Not Executed";
    test.test_verdict = "Pending";
    EXPECT_FALSE(manager_->executeQualificationTest(test, fail_executor));
    EXPECT_EQ(test.test_verdict, "Fail");
}

TEST_F(DO330ToolQualificationTest, GenerateTQDPackage) {
    auto tqd = manager_->generateTQDPackage(
        "qualified_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    EXPECT_FALSE(tqd.tqd_package_id.empty());
    EXPECT_EQ(tqd.tool_name, "qualified_tool.py");
    EXPECT_EQ(tqd.tql, ToolQualificationLevel::TQL_2);

    // TOR should be generated
    EXPECT_FALSE(tqd.tor_document.tor_document_id.empty());

    // TQP should be generated
    EXPECT_FALSE(tqd.tqp_document.tqp_document_id.empty());

    // Objectives checklist should be generated
    EXPECT_FALSE(tqd.objectives_checklist.checklist_id.empty());

    // Initially not qualified
    EXPECT_FALSE(tqd.qualification_complete);
    EXPECT_FALSE(tqd.certification_credit_available);
}

TEST_F(DO330ToolQualificationTest, VerifyToolQualificationNotFound) {
    EXPECT_FALSE(manager_->verifyToolQualification("nonexistent_tool.py"));
}

TEST_F(DO330ToolQualificationTest, VerifyToolQualificationIncomplete) {
    manager_->generateTQDPackage(
        "incomplete_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    EXPECT_FALSE(manager_->verifyToolQualification("incomplete_tool.py"));
}

TEST_F(DO330ToolQualificationTest, GetTQDPackage) {
    manager_->generateTQDPackage(
        "retrievable_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_3);

    auto tqd = manager_->getTQDPackage("retrievable_tool.py");
    EXPECT_TRUE(tqd.has_value());
    EXPECT_EQ(tqd->tool_name, "retrievable_tool.py");

    auto missing = manager_->getTQDPackage("missing_tool.py");
    EXPECT_FALSE(missing.has_value());
}

TEST_F(DO330ToolQualificationTest, UpdateObjectiveStatus) {
    manager_->generateTQDPackage(
        "updatable_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    // Update a planning objective
    EXPECT_TRUE(manager_->updateObjectiveStatus(
        "updatable_tool.py",
        "TQP-1",
        true,
        "TQP-Evidence-001"));

    auto tqd = manager_->getTQDPackage("updatable_tool.py");
    EXPECT_TRUE(tqd.has_value());

    bool found_satisfied = false;
    for (const auto& obj : tqd->objectives_checklist.planning_objectives) {
        if (obj.objective_id == "TQP-1") {
            EXPECT_TRUE(obj.satisfied);
            EXPECT_EQ(obj.evidence_reference, "TQP-Evidence-001");
            found_satisfied = true;
            break;
        }
    }
    EXPECT_TRUE(found_satisfied);
}

TEST_F(DO330ToolQualificationTest, CheckDO330ComplianceNoPackage) {
    auto [compliant, gaps] = manager_->checkDO330Compliance(
        "no_package_tool.py",
        ToolQualificationLevel::TQL_2);

    EXPECT_FALSE(compliant);
    EXPECT_FALSE(gaps.empty());
}

TEST_F(DO330ToolQualificationTest, CheckDO330ComplianceIncomplete) {
    manager_->generateTQDPackage(
        "incomplete_compliance_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    auto [compliant, gaps] = manager_->checkDO330Compliance(
        "incomplete_compliance_tool.py",
        ToolQualificationLevel::TQL_2);

    EXPECT_FALSE(compliant);
    EXPECT_FALSE(gaps.empty());
}

TEST_F(DO330ToolQualificationTest, GetApplicableObjectives) {
    auto tql1_objectives = manager_->getApplicableObjectives(ToolQualificationLevel::TQL_1);
    auto tql2_objectives = manager_->getApplicableObjectives(ToolQualificationLevel::TQL_2);
    auto tql5_objectives = manager_->getApplicableObjectives(ToolQualificationLevel::TQL_5);

    // TQL-1 should have the most objectives
    EXPECT_GT(tql1_objectives.size(), tql2_objectives.size());

    // TQL-5 should have the fewest objectives
    EXPECT_LT(tql5_objectives.size(), tql2_objectives.size());
}

TEST_F(DO330ToolQualificationTest, CreateMCDCProofGeneratorTOR) {
    auto tor = manager_->createMCDCProofGeneratorTOR();

    EXPECT_EQ(tor.tool_name, "mcdc_proof_generator.py");
    EXPECT_EQ(tor.tool_version, "1.0.0");
    EXPECT_FALSE(tor.tool_purpose.empty());
    EXPECT_FALSE(tor.intended_uses.empty());
    EXPECT_FALSE(tor.operational_constraints.empty());
    EXPECT_FALSE(tor.input_specifications.empty());
    EXPECT_FALSE(tor.output_specifications.empty());
    EXPECT_FALSE(tor.known_limitations.empty());
    EXPECT_EQ(tor.operational_environment.python_version, "3.8 or higher");
}

TEST_F(DO330ToolQualificationTest, CreateMCDCAnalysisToolTOR) {
    auto tor = manager_->createMCDCAnalysisToolTOR();

    EXPECT_EQ(tor.tool_name, "mcdc_analysis_tool.py");
    EXPECT_FALSE(tor.tool_purpose.empty());

    // Should reference FEP timing requirements
    bool has_fep_reference = tor.tool_purpose.find("200ms") != std::string::npos ||
                             tor.tool_purpose.find("FEP") != std::string::npos;
    EXPECT_TRUE(has_fep_reference);
}

TEST_F(DO330ToolQualificationTest, CreateRequirementsTraceabilityToolTOR) {
    auto tor = manager_->createRequirementsTraceabilityToolTOR();

    EXPECT_EQ(tor.tool_name, "requirements_traceability_tool.py");
    EXPECT_FALSE(tor.tool_purpose.empty());

    // Should reference DO-178C Section 6.3.1
    bool has_do178c_reference = tor.tool_purpose.find("DO-178C") != std::string::npos ||
                                 tor.tool_purpose.find("6.3.1") != std::string::npos;
    EXPECT_TRUE(has_do178c_reference);
}

TEST_F(DO330ToolQualificationTest, CreateAutomatedRTMGeneratorTOR) {
    auto tor = manager_->createAutomatedRTMGeneratorTOR();

    EXPECT_EQ(tor.tool_name, "automated_rtm_generator.py");
    EXPECT_FALSE(tor.tool_purpose.empty());
    EXPECT_FALSE(tor.output_specifications.empty());
}

TEST_F(DO330ToolQualificationTest, CreateStructuralCoverageAnalyzerTOR) {
    auto tor = manager_->createStructuralCoverageAnalyzerTOR();

    EXPECT_EQ(tor.tool_name, "structural_coverage_analyzer.py");
    EXPECT_FALSE(tor.tool_purpose.empty());

    // Should mention MC/DC and decision coverage
    bool has_coverage_reference = tor.tool_purpose.find("MC/DC") != std::string::npos ||
                                   tor.tool_purpose.find("decision") != std::string::npos;
    EXPECT_TRUE(has_coverage_reference);
}

TEST_F(DO330ToolQualificationTest, CreateCertificationReportGeneratorTOR) {
    auto tor = manager_->createCertificationReportGeneratorTOR();

    EXPECT_EQ(tor.tool_name, "comprehensive_certification_report_generator.py");
    EXPECT_FALSE(tor.tool_purpose.empty());
    EXPECT_FALSE(tor.output_specifications.empty());
}

TEST_F(DO330ToolQualificationTest, InitializeAllCertificationTools) {
    EXPECT_TRUE(manager_->initializeAllCertificationTools());

    auto tools = manager_->getRegisteredTools();
    EXPECT_GE(tools.size(), 6);

    // Verify specific tools are registered
    std::set<std::string> expected_tools = {
        "mcdc_proof_generator.py",
        "mcdc_analysis_tool.py",
        "requirements_traceability_tool.py",
        "automated_rtm_generator.py",
        "structural_coverage_analyzer.py",
        "comprehensive_certification_report_generator.py"
    };

    std::set<std::string> found_tools;
    for (const auto& tool : tools) {
        found_tools.insert(tool.tool_name);
    }

    for (const auto& expected : expected_tools) {
        EXPECT_TRUE(found_tools.count(expected) > 0)
            << "Expected tool not found: " << expected;
    }
}

TEST_F(DO330ToolQualificationTest, GenerateQualificationTestSuite) {
    manager_->initializeAllCertificationTools();

    auto tests = manager_->generateQualificationTestSuite(
        "mcdc_proof_generator.py",
        ToolQualificationLevel::TQL_2);

    EXPECT_GE(tests.size(), 3);

    // Check for common test cases
    bool has_valid_input_test = false;
    bool has_invalid_input_test = false;
    bool has_format_test = false;

    for (const auto& test : tests) {
        if (test.test_name.find("Valid Input") != std::string::npos) {
            has_valid_input_test = true;
        }
        if (test.test_name.find("Invalid Input") != std::string::npos) {
            has_invalid_input_test = true;
        }
        if (test.test_name.find("Output Format") != std::string::npos) {
            has_format_test = true;
        }
    }

    EXPECT_TRUE(has_valid_input_test);
    EXPECT_TRUE(has_invalid_input_test);
    EXPECT_TRUE(has_format_test);
}

TEST_F(DO330ToolQualificationTest, GenerateQualificationTestSuiteMCDCSpecific) {
    manager_->initializeAllCertificationTools();

    auto tests = manager_->generateQualificationTestSuite(
        "mcdc_analysis_tool.py",
        ToolQualificationLevel::TQL_2);

    // Should have MC/DC specific tests
    bool has_independence_test = false;
    for (const auto& test : tests) {
        if (test.test_name.find("Independence") != std::string::npos) {
            has_independence_test = true;
            break;
        }
    }

    EXPECT_TRUE(has_independence_test);
}

TEST_F(DO330ToolQualificationTest, GenerateQualificationTestSuiteRTMSpecific) {
    manager_->initializeAllCertificationTools();

    auto tests = manager_->generateQualificationTestSuite(
        "requirements_traceability_tool.py",
        ToolQualificationLevel::TQL_3);

    // Should have traceability specific tests
    bool has_bidirectional_test = false;
    bool has_orphan_test = false;
    for (const auto& test : tests) {
        if (test.test_name.find("Bidirectional") != std::string::npos) {
            has_bidirectional_test = true;
        }
        if (test.test_name.find("Orphan") != std::string::npos) {
            has_orphan_test = true;
        }
    }

    EXPECT_TRUE(has_bidirectional_test);
    EXPECT_TRUE(has_orphan_test);
}

TEST_F(DO330ToolQualificationTest, ExecuteQualificationTestSuite) {
    manager_->initializeAllCertificationTools();
    manager_->generateQualificationTestSuite(
        "mcdc_proof_generator.py",
        ToolQualificationLevel::TQL_2);

    auto results = manager_->executeQualificationTestSuite("mcdc_proof_generator.py");

    EXPECT_FALSE(results.verification_report_id.empty());
    EXPECT_GT(results.total_tests_executed, 0);
}

TEST_F(DO330ToolQualificationTest, GenerateCertificationEvidenceReport) {
    manager_->initializeAllCertificationTools();

    auto report = manager_->generateCertificationEvidenceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("DO-330") != std::string::npos);
    EXPECT_TRUE(report.find("Tool Qualification") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, GenerateTQDManifestXML) {
    manager_->generateTQDPackage(
        "xml_test_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    auto xml = manager_->generateTQDManifestXML("xml_test_tool.py");

    EXPECT_TRUE(xml.find("<?xml") != std::string::npos);
    EXPECT_TRUE(xml.find("ToolQualificationData") != std::string::npos);
    EXPECT_TRUE(xml.find("xml_test_tool.py") != std::string::npos);
    EXPECT_TRUE(xml.find("TQL-2") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, GenerateTQDManifestXMLNotFound) {
    auto xml = manager_->generateTQDManifestXML("nonexistent_tool.py");

    EXPECT_TRUE(xml.find("error") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, GenerateTQDSummaryHTML) {
    manager_->generateTQDPackage(
        "html_test_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_3);

    auto html = manager_->generateTQDSummaryHTML("html_test_tool.py");

    EXPECT_TRUE(html.find("<!DOCTYPE html>") != std::string::npos);
    EXPECT_TRUE(html.find("html_test_tool.py") != std::string::npos);
    EXPECT_TRUE(html.find("TQL-3") != std::string::npos);
    EXPECT_TRUE(html.find("Tool Qualification Data") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, GenerateTQDSummaryHTMLNotFound) {
    auto html = manager_->generateTQDSummaryHTML("nonexistent_tool.py");

    EXPECT_TRUE(html.find("Error") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, ExportTQDPackage) {
    manager_->generateTQDPackage(
        "export_test_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    std::string temp_dir = "/tmp/tqd_export_test_" + std::to_string(std::time(nullptr));

    EXPECT_TRUE(manager_->exportTQDPackage("export_test_tool.py", temp_dir));

    // Verify files were created
    EXPECT_TRUE(std::filesystem::exists(temp_dir + "/TOR.json"));
    EXPECT_TRUE(std::filesystem::exists(temp_dir + "/TQP.json"));
    EXPECT_TRUE(std::filesystem::exists(temp_dir + "/DO330_Checklist.json"));

    // Cleanup
    std::filesystem::remove_all(temp_dir);
}

TEST_F(DO330ToolQualificationTest, ExportTQDPackageNotFound) {
    EXPECT_FALSE(manager_->exportTQDPackage("nonexistent_tool.py", "/tmp/test"));
}

TEST_F(DO330ToolQualificationTest, GenerateAccomplishmentSummary) {
    manager_->generateTQDPackage(
        "summary_test_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_2);

    auto summary = manager_->generateAccomplishmentSummary("summary_test_tool.py");

    EXPECT_FALSE(summary.summary_id.empty());
    EXPECT_EQ(summary.achieved_tql, ToolQualificationLevel::TQL_2);
    EXPECT_FALSE(summary.compliance_statement.empty());
}

TEST_F(DO330ToolQualificationTest, GenerateAccomplishmentSummaryNotFound) {
    auto summary = manager_->generateAccomplishmentSummary("nonexistent_tool.py");

    EXPECT_TRUE(summary.approval_status.find("Error") != std::string::npos);
}

TEST_F(DO330ToolQualificationTest, TORInputOutputSpecifications) {
    auto tor = manager_->createMCDCProofGeneratorTOR();

    // Verify input specifications
    bool has_source_files_input = false;
    bool has_build_dir_input = false;
    for (const auto& input : tor.input_specifications) {
        if (input.input_name == "source_files") {
            has_source_files_input = true;
            EXPECT_TRUE(input.required);
        }
        if (input.input_name == "build_dir") {
            has_build_dir_input = true;
            EXPECT_TRUE(input.required);
        }
    }
    EXPECT_TRUE(has_source_files_input);
    EXPECT_TRUE(has_build_dir_input);

    // Verify output specifications
    bool has_proofs_output = false;
    bool has_evidence_output = false;
    for (const auto& output : tor.output_specifications) {
        if (output.output_name == "proofs") {
            has_proofs_output = true;
            EXPECT_TRUE(output.certification_relevant);
        }
        if (output.output_name == "evidence_package") {
            has_evidence_output = true;
            EXPECT_TRUE(output.certification_relevant);
        }
    }
    EXPECT_TRUE(has_proofs_output);
    EXPECT_TRUE(has_evidence_output);
}

TEST_F(DO330ToolQualificationTest, TOROperationalEnvironment) {
    auto tor = manager_->createMCDCProofGeneratorTOR();

    EXPECT_FALSE(tor.operational_environment.operating_system.empty());
    EXPECT_FALSE(tor.operational_environment.python_version.empty());
    EXPECT_FALSE(tor.operational_environment.required_libraries.empty());
}

TEST_F(DO330ToolQualificationTest, TORKnownLimitations) {
    auto tor = manager_->createMCDCProofGeneratorTOR();

    EXPECT_FALSE(tor.known_limitations.empty());

    // Verify limitations are documented
    bool has_complexity_limit = false;
    for (const auto& limitation : tor.known_limitations) {
        if (limitation.find("condition") != std::string::npos ||
            limitation.find("complexity") != std::string::npos) {
            has_complexity_limit = true;
            break;
        }
    }
    EXPECT_TRUE(has_complexity_limit);
}

TEST_F(DO330ToolQualificationTest, QualificationTestCaseRequirementsVerified) {
    auto test = manager_->createQualificationTest(
        "test_tool.py",
        "Coverage Test",
        "Verify coverage calculation",
        {"CR-SW-01", "CR-SW-02", "CR-DEL-02"});

    EXPECT_EQ(test.requirements_verified.size(), 3);
    EXPECT_EQ(test.requirements_verified[0], "CR-SW-01");
    EXPECT_EQ(test.requirements_verified[1], "CR-SW-02");
    EXPECT_EQ(test.requirements_verified[2], "CR-DEL-02");
}

TEST_F(DO330ToolQualificationTest, ObjectivesCategoryDistribution) {
    auto checklist = manager_->generateObjectivesChecklist(
        "category_test_tool.py",
        "1.0.0",
        ToolQualificationLevel::TQL_1);

    // TQL-1 should have objectives in all categories
    EXPECT_FALSE(checklist.planning_objectives.empty());
    EXPECT_FALSE(checklist.requirements_objectives.empty());
    EXPECT_FALSE(checklist.development_objectives.empty());
    EXPECT_FALSE(checklist.verification_objectives.empty());
    EXPECT_FALSE(checklist.configuration_objectives.empty());
    EXPECT_FALSE(checklist.qa_objectives.empty());
}

TEST_F(DO330ToolQualificationTest, CertificationToolTQLAssignment) {
    manager_->initializeAllCertificationTools();
    auto tools = manager_->getRegisteredTools();

    for (const auto& tool : tools) {
        if (tool.tool_name == "mcdc_proof_generator.py") {
            EXPECT_EQ(tool.required_tql, ToolQualificationLevel::TQL_2);
        }
        if (tool.tool_name == "requirements_traceability_tool.py") {
            EXPECT_EQ(tool.required_tql, ToolQualificationLevel::TQL_3);
        }
        if (tool.tool_name == "comprehensive_certification_report_generator.py") {
            EXPECT_EQ(tool.required_tql, ToolQualificationLevel::TQL_5);
            EXPECT_FALSE(tool.qualification_required);
        }
    }
}

TEST_F(DO330ToolQualificationTest, CertificationDependencies) {
    manager_->initializeAllCertificationTools();
    auto tools = manager_->getRegisteredTools();

    for (const auto& tool : tools) {
        if (tool.tool_name == "structural_coverage_analyzer.py") {
            bool has_cr_sw_01 = false;
            bool has_cr_del_02 = false;
            for (const auto& dep : tool.certification_dependencies) {
                if (dep == "CR-SW-01") has_cr_sw_01 = true;
                if (dep == "CR-DEL-02") has_cr_del_02 = true;
            }
            EXPECT_TRUE(has_cr_sw_01);
            EXPECT_TRUE(has_cr_del_02);
        }
    }
}

}  // namespace test
}  // namespace ap

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
