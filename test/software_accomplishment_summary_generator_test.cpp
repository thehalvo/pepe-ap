#include <gtest/gtest.h>
#include "software_accomplishment_summary_generator.h"
#include <filesystem>
#include <fstream>

using namespace ap::certification;

/**
 * @brief Test fixture for SoftwareAccomplishmentSummaryGenerator
 *
 * Tests the DO-178C Software Accomplishment Summary (SAS) generator
 * per CR-DEL-06 requirements.
 */
class SoftwareAccomplishmentSummaryGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        generator_ = std::make_unique<SoftwareAccomplishmentSummaryGenerator>();

        // Configure generator
        config_.project_name = "Test Autopilot System";
        config_.project_version = "1.0.0";
        config_.system_name = "Flight Control Computer";
        config_.dal_level = DesignAssuranceLevel::A;
        config_.certification_authority = "FAA";
        config_.applicant_organization = "Test Aviation Inc.";
        config_.document_number = "SAS-TEST-001";
        config_.revision = "A";
        config_.output_directory = test_output_dir_;

        // Configure software identification
        config_.software_id.software_name = "FCC Application Software";
        config_.software_id.part_number = "PN-12345-001";
        config_.software_id.version = "1.0.0";
        config_.software_id.build_id = "BUILD-20250205";
        config_.software_id.baseline_id = "BL-1.0.0";
        config_.software_id.dal_level = DesignAssuranceLevel::A;
        config_.software_id.aircraft_type = "Transport Category";
        config_.software_id.ata_chapter = "22-34";
        config_.software_id.function_description = "Primary Flight Control";

        // Configure certification basis
        config_.certification_basis.certification_authority = "FAA";
        config_.certification_basis.certification_type = "Type Certificate";
        config_.certification_basis.certification_project = "TC-12345";
        config_.certification_basis.regulation_reference = "14 CFR 25.1309";
        config_.certification_basis.compliance_document = "DO-178C";
        config_.certification_basis.psac_reference = "PSAC-FCC-001";

        // Create test output directory
        std::filesystem::create_directories(test_output_dir_);
    }

    void TearDown() override {
        // Clean up test files
        std::filesystem::remove_all(test_output_dir_);
    }

    std::unique_ptr<SoftwareAccomplishmentSummaryGenerator> generator_;
    SASGeneratorConfig config_;
    std::string test_output_dir_ = "/tmp/sas_test_output";
};

/**
 * @test Test generator initialization
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, InitializeSuccess) {
    StatusCode status = generator_->initialize(config_);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Test initialization with empty project name fails
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, InitializeFailsWithEmptyProjectName) {
    config_.project_name = "";
    StatusCode status = generator_->initialize(config_);
    EXPECT_EQ(status, StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @test Test DO-178C objectives are initialized for DAL A
 * @requirement CR-DEL-06, CR-SW-01
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ObjectivesInitializedForDALA) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    auto objectives = generator_->getAllObjectives();
    EXPECT_GT(objectives.size(), 0);

    // Verify objectives span all DO-178C tables
    bool has_table_a1 = false;
    bool has_table_a7 = false;
    bool has_table_a10 = false;

    for (const auto& obj : objectives) {
        if (obj.table == DO178CTable::TABLE_A1) has_table_a1 = true;
        if (obj.table == DO178CTable::TABLE_A7) has_table_a7 = true;
        if (obj.table == DO178CTable::TABLE_A10) has_table_a10 = true;
    }

    EXPECT_TRUE(has_table_a1) << "Table A-1 objectives should be present";
    EXPECT_TRUE(has_table_a7) << "Table A-7 objectives should be present";
    EXPECT_TRUE(has_table_a10) << "Table A-10 objectives should be present";
}

/**
 * @test Test objective status update
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, UpdateObjectiveStatus) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::vector<std::string> evidence = {"SDP-001", "PSAC-001"};
    StatusCode status = generator_->updateObjectiveStatus(
        "A-1.1", ObjectiveStatus::SATISFIED, evidence);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto obj = generator_->getObjective("A-1.1");
    ASSERT_TRUE(obj.has_value());
    EXPECT_EQ(obj->status, ObjectiveStatus::SATISFIED);
    EXPECT_EQ(obj->evidence_documents.size(), 2);
}

/**
 * @test Test compliance evidence addition
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, AddComplianceEvidence) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    StatusCode status = generator_->addComplianceEvidence(
        "A-1.1",
        "SDP-FCC-001 Rev A",
        "Software development activities defined per SDP Section 4");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto obj = generator_->getObjective("A-1.1");
    ASSERT_TRUE(obj.has_value());
    EXPECT_FALSE(obj->evidence_documents.empty());
    EXPECT_FALSE(obj->compliance_statement.empty());
}

/**
 * @test Test lifecycle data registration
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, RegisterLifecycleData) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    SoftwareLifecycleDataRef doc;
    doc.document_id = "SDP-001";
    doc.document_title = "Software Development Plan";
    doc.document_number = "SDP-FCC-001";
    doc.revision = "A";
    doc.date = "2025-01-15";
    doc.is_approved = true;
    doc.approver = "J. Smith";

    StatusCode status = generator_->registerLifecycleData(doc);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto all_docs = generator_->getAllLifecycleData();
    EXPECT_EQ(all_docs.size(), 1);
    EXPECT_EQ(all_docs[0].document_id, "SDP-001");
}

/**
 * @test Test deviation registration
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, RegisterDeviation) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    ComplianceDeviation dev;
    dev.objective_id = "A-7.6";
    dev.deviation_type = "Alternative Means";
    dev.description = "Using static analysis instead of code review for consistency checks";
    dev.justification = "Static analysis provides equivalent or better error detection";
    dev.safety_impact_analysis = "No negative safety impact - analysis is more thorough";

    StatusCode status = generator_->registerDeviation(dev);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto deviations = generator_->getAllDeviations();
    EXPECT_EQ(deviations.size(), 1);
}

/**
 * @test Test deviation approval
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ApproveDeviation) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    ComplianceDeviation dev;
    dev.deviation_id = "DEV-001";
    dev.objective_id = "A-7.6";
    dev.deviation_type = "Alternative Means";
    dev.description = "Using static analysis instead of code review";
    dev.justification = "Equivalent verification capability";

    generator_->registerDeviation(dev);

    StatusCode status = generator_->approveDeviation(
        "DEV-001", "FAA ACO", "Issue Paper IP-FCC-001");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto deviations = generator_->getAllDeviations();
    EXPECT_TRUE(deviations[0].is_approved);
}

/**
 * @test Test statistics calculation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, CalculateStatistics) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Mark some objectives as satisfied
    generator_->updateObjectiveStatus("A-1.1", ObjectiveStatus::SATISFIED, {"SDP-001"});
    generator_->updateObjectiveStatus("A-1.2", ObjectiveStatus::SATISFIED, {"SDE-001"});

    auto stats = generator_->calculateStatistics();

    EXPECT_GT(stats.total_objectives, 0);
    EXPECT_GE(stats.satisfied_objectives, 2);
    EXPECT_GE(stats.not_satisfied, 0);
}

/**
 * @test Test compliance assessment - not ready
 * @requirement CR-DEL-06, VR-FEP-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ComplianceAssessmentNotReady) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // With no objectives satisfied, should not be certification ready
    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_certification_ready);
    EXPECT_LT(compliance.compliance_percentage, 100.0);
    EXPECT_FALSE(compliance.unsatisfied_objectives.empty());
}

/**
 * @test Test compliance assessment - ready when all objectives satisfied
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ComplianceAssessmentReady) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Mark all objectives as satisfied
    auto objectives = generator_->getAllObjectives();
    for (const auto& obj : objectives) {
        if (obj.status != ObjectiveStatus::NOT_APPLICABLE) {
            generator_->updateObjectiveStatus(
                obj.objective_id,
                ObjectiveStatus::SATISFIED,
                {"Evidence-" + obj.objective_id});
        }
    }

    auto compliance = generator_->assessCompliance();

    EXPECT_TRUE(compliance.is_compliant);
    EXPECT_NEAR(compliance.compliance_percentage, 100.0, 0.1);
}

/**
 * @test Test SAS HTML generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateSASHTML) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Add some test data
    generator_->updateObjectiveStatus("A-1.1", ObjectiveStatus::SATISFIED, {"SDP-001"});

    SoftwareLifecycleDataRef doc;
    doc.document_id = "SDP-001";
    doc.document_title = "Software Development Plan";
    doc.is_approved = true;
    generator_->registerLifecycleData(doc);

    std::string output_path = test_output_dir_ + "/sas.html";
    StatusCode status = generator_->generateSAS(SASExportFormat::HTML, output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    // Verify file contains expected content
    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("Software Accomplishment Summary"), std::string::npos);
    EXPECT_NE(content.find("DO-178C"), std::string::npos);
    EXPECT_NE(content.find("CR-DEL-06"), std::string::npos);
    EXPECT_NE(content.find(config_.project_name), std::string::npos);
}

/**
 * @test Test SAS XML generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateSASXML) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::string output_path = test_output_dir_ + "/sas.xml";
    StatusCode status = generator_->generateSAS(SASExportFormat::XML, output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("<?xml"), std::string::npos);
    EXPECT_NE(content.find("<SoftwareAccomplishmentSummary"), std::string::npos);
}

/**
 * @test Test SAS JSON generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateSASJSON) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::string output_path = test_output_dir_ + "/sas.json";
    StatusCode status = generator_->generateSAS(SASExportFormat::JSON, output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("\"documentInfo\""), std::string::npos);
    EXPECT_NE(content.find("\"objectives\""), std::string::npos);
}

/**
 * @test Test executive summary generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateExecutiveSummary) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::string output_path = test_output_dir_ + "/exec_summary.html";
    StatusCode status = generator_->generateExecutiveSummary(output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @test Test compliance matrix generation
 * @requirement CR-DEL-06, CR-SW-01
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateComplianceMatrix) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::string output_path = test_output_dir_ + "/compliance_matrix.html";
    StatusCode status = generator_->generateComplianceMatrix(output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("Table A-1"), std::string::npos);
    EXPECT_NE(content.find("Table A-7"), std::string::npos);
}

/**
 * @test Test certification evidence package generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateCertificationEvidencePackage) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    std::string output_dir = test_output_dir_ + "/evidence_package";
    StatusCode status = generator_->generateCertificationEvidencePackage(output_dir);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/index.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/software_accomplishment_summary.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/compliance_matrix.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/executive_summary.html"));
}

/**
 * @test Test CR-DEL-06 compliance validation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ValidateCRDEL06Compliance) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Initially should not be compliant
    auto findings = SASUtils::validateCRDEL06Compliance(*generator_);
    EXPECT_FALSE(findings.empty());

    bool has_violation = false;
    for (const auto& finding : findings) {
        if (finding.find("VIOLATION") != std::string::npos) {
            has_violation = true;
            break;
        }
    }
    EXPECT_TRUE(has_violation) << "Should report violation when objectives not satisfied";
}

/**
 * @test Test objectives filtering by table
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GetObjectivesByTable) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    auto table_a1_objs = generator_->getObjectivesByTable(DO178CTable::TABLE_A1);
    EXPECT_GT(table_a1_objs.size(), 0);

    for (const auto& obj : table_a1_objs) {
        EXPECT_EQ(obj.table, DO178CTable::TABLE_A1);
    }
}

/**
 * @test Test objectives filtering by status
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GetObjectivesByStatus) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    generator_->updateObjectiveStatus("A-1.1", ObjectiveStatus::SATISFIED, {});

    auto satisfied_objs = generator_->getObjectivesByStatus(ObjectiveStatus::SATISFIED);
    EXPECT_EQ(satisfied_objs.size(), 1);
    EXPECT_EQ(satisfied_objs[0].objective_id, "A-1.1");
}

/**
 * @test Test signatory configuration
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, SetSignatories) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    generator_->setDER("John Smith", "DER-12345", "Test Aviation Inc.");
    generator_->setSQASignatory("Jane Doe", "SQA Manager", "Test Aviation Inc.");
    generator_->setSCMSignatory("Bob Wilson", "SCM Lead", "Test Aviation Inc.");

    // Generate and verify signatures appear in output
    std::string output_path = test_output_dir_ + "/sas_with_signatures.html";
    generator_->generateSAS(SASExportFormat::HTML, output_path);

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("John Smith"), std::string::npos);
    EXPECT_NE(content.find("Jane Doe"), std::string::npos);
    EXPECT_NE(content.find("Bob Wilson"), std::string::npos);
}

/**
 * @test Test factory methods
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, FactoryMethods) {
    // Test objective factory
    ObjectiveApplicability app = {true, true, true, false, false};
    auto obj = SASEntryFactory::createObjective(
        "A-TEST-1", "Test objective", DO178CTable::TABLE_A1, app);

    EXPECT_EQ(obj.objective_id, "A-TEST-1");
    EXPECT_EQ(obj.table, DO178CTable::TABLE_A1);
    EXPECT_EQ(obj.status, ObjectiveStatus::NOT_SATISFIED);

    // Test lifecycle data factory
    auto doc = SASEntryFactory::createLifecycleDataRef(
        "DOC-001", "Test Document", "/path/to/doc");

    EXPECT_EQ(doc.document_id, "DOC-001");
    EXPECT_FALSE(doc.is_approved);

    // Test deviation factory
    auto dev = SASEntryFactory::createDeviation(
        "A-7.6", "Alternative Means", "Test description", "Test justification");

    EXPECT_EQ(dev.objective_id, "A-7.6");
    EXPECT_FALSE(dev.is_approved);

    // Test certification basis factory
    auto faa_basis = SASEntryFactory::createFAACertificationBasis(
        "Test Project", "TC-12345", DesignAssuranceLevel::A);

    EXPECT_EQ(faa_basis.certification_authority, "FAA");
    EXPECT_EQ(faa_basis.compliance_document, "DO-178C");

    auto easa_basis = SASEntryFactory::createEASACertificationBasis(
        "Test Project", "TC-12345", DesignAssuranceLevel::A);

    EXPECT_EQ(easa_basis.certification_authority, "EASA");
    EXPECT_EQ(easa_basis.compliance_document, "ED-12C");
}

/**
 * @test Test utility functions
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, UtilityFunctions) {
    // Test compliance percentage calculation
    EXPECT_NEAR(SASUtils::calculateCompliancePercentage(50, 100), 50.0, 0.1);
    EXPECT_NEAR(SASUtils::calculateCompliancePercentage(0, 100), 0.0, 0.1);
    EXPECT_NEAR(SASUtils::calculateCompliancePercentage(100, 100), 100.0, 0.1);
    EXPECT_NEAR(SASUtils::calculateCompliancePercentage(0, 0), 0.0, 0.1);

    // Test objective ID validation
    EXPECT_TRUE(SASUtils::validateObjectiveId("A-1.1"));
    EXPECT_TRUE(SASUtils::validateObjectiveId("A-10.12"));
    EXPECT_FALSE(SASUtils::validateObjectiveId("Invalid"));
    EXPECT_FALSE(SASUtils::validateObjectiveId("B-1.1"));

    // Test table names
    EXPECT_EQ(SASUtils::getTableName(DO178CTable::TABLE_A1), "A-1");
    EXPECT_EQ(SASUtils::getTableName(DO178CTable::TABLE_A7), "A-7");

    // Test table descriptions
    std::string desc = SASUtils::getTableDescription(DO178CTable::TABLE_A1);
    EXPECT_NE(desc.find("Planning"), std::string::npos);

    // Test standard lifecycle documents
    auto docs = SASUtils::getStandardLifecycleDocuments();
    EXPECT_GT(docs.size(), 0);
    EXPECT_NE(docs.find("PSAC"), docs.end());
    EXPECT_NE(docs.find("SAS"), docs.end());
}

/**
 * @test Test string conversions
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, StringConversions) {
    // Table conversions
    EXPECT_EQ(DO178CTableToString(DO178CTable::TABLE_A1), "TABLE_A1");
    EXPECT_EQ(StringToDO178CTable("TABLE_A7"), DO178CTable::TABLE_A7);

    // Status conversions
    EXPECT_EQ(ObjectiveStatusToString(ObjectiveStatus::SATISFIED), "SATISFIED");
    EXPECT_EQ(StringToObjectiveStatus("NOT_SATISFIED"), ObjectiveStatus::NOT_SATISFIED);

    // Format conversions
    EXPECT_EQ(SASExportFormatToString(SASExportFormat::HTML), "HTML");
    EXPECT_EQ(SASExportFormatToString(SASExportFormat::XML), "XML");
}

/**
 * @test Test DAL B has fewer required objectives than DAL A
 * @requirement CR-DEL-06, CR-SW-01, CR-SW-02
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, DALBHasFewerObjectives) {
    // Initialize for DAL A
    config_.dal_level = DesignAssuranceLevel::A;
    generator_->initialize(config_);
    auto dal_a_objs = generator_->getAllObjectives();

    size_t dal_a_applicable = 0;
    for (const auto& obj : dal_a_objs) {
        if (obj.status != ObjectiveStatus::NOT_APPLICABLE) {
            dal_a_applicable++;
        }
    }

    // Create new generator for DAL B
    auto dal_b_generator = std::make_unique<SoftwareAccomplishmentSummaryGenerator>();
    config_.dal_level = DesignAssuranceLevel::B;
    dal_b_generator->initialize(config_);
    auto dal_b_objs = dal_b_generator->getAllObjectives();

    size_t dal_b_applicable = 0;
    for (const auto& obj : dal_b_objs) {
        if (obj.status != ObjectiveStatus::NOT_APPLICABLE) {
            dal_b_applicable++;
        }
    }

    // DAL A should have >= objectives than DAL B
    EXPECT_GE(dal_a_applicable, dal_b_applicable);
}

/**
 * @test Test validation of certification readiness
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, ValidateCertificationReadiness) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Initially not ready
    EXPECT_FALSE(generator_->validateCertificationReadiness());

    // Get unsatisfied objectives
    auto unsatisfied = generator_->getUnsatisfiedObjectives();
    EXPECT_FALSE(unsatisfied.empty());
}

/**
 * @test Test deviation report generation
 * @requirement CR-DEL-06
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateDeviationReport) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Add a deviation
    ComplianceDeviation dev;
    dev.deviation_id = "DEV-001";
    dev.objective_id = "A-7.6";
    dev.deviation_type = "Alternative Means";
    dev.description = "Using automated static analysis";
    dev.justification = "Equivalent verification capability";
    dev.safety_impact_analysis = "No negative safety impact";
    generator_->registerDeviation(dev);

    std::string output_path = test_output_dir_ + "/deviation_report.html";
    StatusCode status = generator_->generateDeviationReport(output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("DEV-001"), std::string::npos);
    EXPECT_NE(content.find("Alternative Means"), std::string::npos);
}

/**
 * @test Test lifecycle data index generation
 * @requirement CR-DEL-06, CR-DEL-05
 */
TEST_F(SoftwareAccomplishmentSummaryGeneratorTest, GenerateLifecycleDataIndex) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::SUCCESS);

    // Add lifecycle documents
    SoftwareLifecycleDataRef doc1;
    doc1.document_id = "PSAC-001";
    doc1.document_title = "Plan for Software Aspects of Certification";
    doc1.is_approved = true;
    generator_->registerLifecycleData(doc1);

    SoftwareLifecycleDataRef doc2;
    doc2.document_id = "SDP-001";
    doc2.document_title = "Software Development Plan";
    doc2.is_approved = false;
    generator_->registerLifecycleData(doc2);

    std::string output_path = test_output_dir_ + "/lifecycle_index.html";
    StatusCode status = generator_->generateLifecycleDataIndex(output_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("PSAC-001"), std::string::npos);
    EXPECT_NE(content.find("SDP-001"), std::string::npos);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
