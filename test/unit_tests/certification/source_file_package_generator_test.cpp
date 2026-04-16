#include <gtest/gtest.h>
#include "source_file_package_generator.h"
#include <fstream>
#include <filesystem>

using namespace ap;
using namespace ap::certification;

/**
 * @brief Test fixture for Source File Package Generator
 *
 * Tests DO-178C SFP requirements for certification deliverable packaging
 * of source code files with traceability and coding standards compliance.
 *
 * Requirements Traceability:
 * - CR-DEL-05: Software Configuration Index documentation
 * - CR-SW-07: Source code to design/requirements traceability
 * - CR-SW-04: Structural coverage at code level
 * - DR-FCC-02: MC/DC coverage for DAL A
 */
class SourceFilePackageGeneratorTest : public ::testing::Test {
protected:
    std::unique_ptr<SourceFilePackageGenerator> generator_;

    void SetUp() override {
        generator_ = std::make_unique<SourceFilePackageGenerator>();

        SFPGeneratorConfig config;
        config.project_name = "Autopilot System";
        config.project_version = "1.0.0";
        config.system_name = "Flight Control Computer";
        config.part_number = "PN-FCC-001";
        config.dal_level = DesignAssuranceLevel::A;
        config.certification_authority = "FAA";
        config.applicant_organization = "Aerospace Company";
        config.document_number = "SFP-AP-001";
        config.revision = "A";
        config.project_root = "/tmp/test_sfp_project";
        config.output_directory = "/tmp/test_sfp";
        config.coding_standard = "MISRA C:2012";
        config.max_cyclomatic_complexity = 15;
        config.max_function_length = 75;
        config.max_nesting_depth = 4;
        config.calculate_hashes = true;
        config.calculate_metrics = true;
        config.include_dependencies = true;

        std::filesystem::create_directories(config.project_root + "/src");
        std::filesystem::create_directories(config.project_root + "/include");
        std::filesystem::create_directories(config.output_directory);

        generator_->initialize(config);
        generator_->setSignatory("Test Engineer", "DER", "Test Organization");
    }

    void TearDown() override {
        std::filesystem::remove_all("/tmp/test_sfp_project");
        std::filesystem::remove_all("/tmp/test_sfp");
    }

    SourceFileRecord createTestSourceFile(const std::string& id,
                                          const std::string& name,
                                          SourceFileType type,
                                          DesignAssuranceLevel dal,
                                          const std::string& component) {
        SourceFileRecord record;
        record.file_id = id;
        record.name = name;
        record.path = "src/" + name;
        record.type = type;
        record.status = ConfigurationItemStatus::CONTROLLED;
        record.dal_level = dal;
        record.component = component;
        record.version = "1.0.0";
        record.sha256_hash = "abc123def456789012345678901234567890123456789012345678901234";
        record.md5_hash = "abc123def4567890abc123def4567890";
        record.file_size_bytes = 4096;
        record.lines_of_code = 100;
        record.lines_of_comments = 30;
        record.blank_lines = 20;
        record.total_lines = 150;
        record.comment_ratio = 0.3;
        record.function_count = 5;
        record.max_cyclomatic_complexity = 8;
        record.avg_cyclomatic_complexity = 4;
        record.max_nesting_depth = 3;
        record.standards_status = CodingStandardsStatus::COMPLIANT;
        record.standards_reference = "MISRA C:2012";
        return record;
    }

    FunctionRecord createTestFunction(const std::string& id,
                                      const std::string& name,
                                      const std::string& file_id) {
        FunctionRecord func;
        func.function_id = id;
        func.name = name;
        func.signature = "void " + name + "(void)";
        func.file_id = file_id;
        func.start_line = 10;
        func.end_line = 50;
        func.lines_of_code = 40;
        func.cyclomatic_complexity = 5;
        func.nesting_depth = 2;
        func.is_safety_critical = true;
        func.dal_level = DesignAssuranceLevel::A;
        return func;
    }

    CodingStandardsDeviation createTestDeviation(const std::string& file_id,
                                                 const std::string& rule_id) {
        CodingStandardsDeviation dev;
        dev.file_id = file_id;
        dev.rule_id = rule_id;
        dev.line_number = 42;
        dev.description = "Test deviation for " + rule_id;
        dev.justification = "Safety analysis shows no impact";
        dev.is_approved = false;
        return dev;
    }
};

/**
 * @brief Test initialization with valid configuration
 */
TEST_F(SourceFilePackageGeneratorTest, InitializationWithValidConfig) {
    auto config = generator_->getConfig();
    EXPECT_EQ(config.project_name, "Autopilot System");
    EXPECT_EQ(config.system_name, "Flight Control Computer");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(config.coding_standard, "MISRA C:2012");
    EXPECT_EQ(config.max_cyclomatic_complexity, 15);
}

/**
 * @brief Test initialization with invalid configuration fails
 */
TEST_F(SourceFilePackageGeneratorTest, InitializationWithInvalidConfigFails) {
    auto new_generator = std::make_unique<SourceFilePackageGenerator>();

    SFPGeneratorConfig invalid_config;
    invalid_config.project_name = "";
    invalid_config.system_name = "";

    EXPECT_EQ(new_generator->initialize(invalid_config), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test empty SFP is non-compliant
 */
TEST_F(SourceFilePackageGeneratorTest, EmptySFPIsNonCompliant) {
    auto findings = SFPUtils::validateDO178CCompliance(*generator_);

    bool found_violation = false;
    for (const auto& finding : findings) {
        if (finding.find("VIOLATION") != std::string::npos &&
            finding.find("No source files") != std::string::npos) {
            found_violation = true;
            break;
        }
    }
    EXPECT_TRUE(found_violation);
}

/**
 * @brief Test adding source files
 */
TEST_F(SourceFilePackageGeneratorTest, AddSourceFile) {
    auto record = createTestSourceFile("SRC-0001", "flight_control.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");

    EXPECT_EQ(generator_->addSourceFile(record), StatusCode::SUCCESS);

    auto retrieved = generator_->getFile("SRC-0001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "flight_control.cpp");
    EXPECT_EQ(retrieved->type, SourceFileType::SOURCE_CPP);
    EXPECT_EQ(retrieved->dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(retrieved->lines_of_code, 100);
}

/**
 * @brief Test adding file with invalid data fails
 */
TEST_F(SourceFilePackageGeneratorTest, AddInvalidFileFails) {
    SourceFileRecord invalid;
    invalid.file_id = "";
    invalid.name = "";

    EXPECT_EQ(generator_->addSourceFile(invalid), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test removing source files
 */
TEST_F(SourceFilePackageGeneratorTest, RemoveSourceFile) {
    auto record = createTestSourceFile("SRC-0001", "test.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::B, "SIF");

    generator_->addSourceFile(record);
    EXPECT_EQ(generator_->removeSourceFile("SRC-0001"), StatusCode::SUCCESS);
    EXPECT_FALSE(generator_->getFile("SRC-0001").has_value());
}

/**
 * @brief Test removing non-existent file fails
 */
TEST_F(SourceFilePackageGeneratorTest, RemoveNonExistentFileFails) {
    EXPECT_EQ(generator_->removeSourceFile("INVALID-ID"), StatusCode::NOT_FOUND);
}

/**
 * @brief Test adding functions
 */
TEST_F(SourceFilePackageGeneratorTest, AddFunction) {
    auto record = createTestSourceFile("SRC-0001", "fcc.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    generator_->addSourceFile(record);

    auto func = createTestFunction("FUNC-0001", "updateControlLaw", "SRC-0001");
    EXPECT_EQ(generator_->addFunction(func), StatusCode::SUCCESS);

    auto functions = generator_->getFunctions("SRC-0001");
    EXPECT_EQ(functions.size(), 1);
    EXPECT_EQ(functions[0].name, "updateControlLaw");
}

/**
 * @brief Test coding standards deviation registration
 */
TEST_F(SourceFilePackageGeneratorTest, RegisterDeviation) {
    auto dev = createTestDeviation("SRC-0001", "MISRA-C:2012 Rule 10.1");

    EXPECT_EQ(generator_->registerDeviation(dev), StatusCode::SUCCESS);

    auto deviations = generator_->getAllDeviations();
    EXPECT_EQ(deviations.size(), 1);
    EXPECT_EQ(deviations[0].rule_id, "MISRA-C:2012 Rule 10.1");
    EXPECT_FALSE(deviations[0].is_approved);
}

/**
 * @brief Test deviation approval
 */
TEST_F(SourceFilePackageGeneratorTest, ApproveDeviation) {
    CodingStandardsDeviation dev;
    dev.deviation_id = "DEV-0001";
    dev.file_id = "SRC-0001";
    dev.rule_id = "MISRA-C:2012 Rule 10.1";
    dev.is_approved = false;

    generator_->registerDeviation(dev);

    EXPECT_EQ(generator_->approveDeviation("DEV-0001", "DER Smith", "IP-2024-001"),
              StatusCode::SUCCESS);

    auto deviations = generator_->getAllDeviations();
    EXPECT_TRUE(deviations[0].is_approved);
    EXPECT_EQ(deviations[0].approver, "DER Smith");
}

/**
 * @brief Test getting unapproved deviations
 */
TEST_F(SourceFilePackageGeneratorTest, GetUnapprovedDeviations) {
    CodingStandardsDeviation dev1;
    dev1.deviation_id = "DEV-0001";
    dev1.file_id = "SRC-0001";
    dev1.rule_id = "MISRA-C:2012 Rule 10.1";
    dev1.is_approved = false;

    CodingStandardsDeviation dev2;
    dev2.deviation_id = "DEV-0002";
    dev2.file_id = "SRC-0002";
    dev2.rule_id = "MISRA-C:2012 Rule 11.3";
    dev2.is_approved = true;

    generator_->registerDeviation(dev1);
    generator_->registerDeviation(dev2);

    auto unapproved = generator_->getUnapprovedDeviations();
    EXPECT_EQ(unapproved.size(), 1);
    EXPECT_EQ(unapproved[0].deviation_id, "DEV-0001");
}

/**
 * @brief Test statistics calculation
 */
TEST_F(SourceFilePackageGeneratorTest, CalculateStatistics) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("SRC-0002", "fep.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FEP"));
    generator_->addSourceFile(createTestSourceFile("HDR-0001", "fcc.h",
                              SourceFileType::HEADER_C, DesignAssuranceLevel::A, "FCC"));

    auto stats = generator_->calculateStatistics();

    EXPECT_EQ(stats.total_files, 3);
    EXPECT_EQ(stats.files_by_type[SourceFileType::SOURCE_CPP], 2);
    EXPECT_EQ(stats.files_by_type[SourceFileType::HEADER_C], 1);
    EXPECT_EQ(stats.files_by_dal[DesignAssuranceLevel::A], 3);
    EXPECT_EQ(stats.total_lines_of_code, 300);
}

/**
 * @brief Test compliance assessment with controlled files
 */
TEST_F(SourceFilePackageGeneratorTest, ComplianceWithControlledFiles) {
    auto record = createTestSourceFile("SRC-0001", "fcc.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.requirement_refs.push_back("FR-FCC-01");
    generator_->addSourceFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_TRUE(compliance.is_compliant);
    EXPECT_TRUE(compliance.missing_hashes.empty());
}

/**
 * @brief Test compliance fails with uncontrolled files
 */
TEST_F(SourceFilePackageGeneratorTest, ComplianceFailsWithUncontrolledFiles) {
    auto record = createTestSourceFile("SRC-0001", "modified.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.status = ConfigurationItemStatus::MODIFIED;

    generator_->addSourceFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_certified_ready);
    EXPECT_FALSE(compliance.uncontrolled_files.empty());
}

/**
 * @brief Test compliance fails with missing hashes
 */
TEST_F(SourceFilePackageGeneratorTest, ComplianceFailsWithMissingHash) {
    auto record = createTestSourceFile("SRC-0001", "no_hash.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.sha256_hash = "";

    generator_->addSourceFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_compliant);
    EXPECT_FALSE(compliance.missing_hashes.empty());
}

/**
 * @brief Test compliance fails with unapproved deviations
 */
TEST_F(SourceFilePackageGeneratorTest, ComplianceFailsWithUnapprovedDeviations) {
    auto record = createTestSourceFile("SRC-0001", "fcc.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    generator_->addSourceFile(record);

    CodingStandardsDeviation dev;
    dev.deviation_id = "DEV-0001";
    dev.file_id = "SRC-0001";
    dev.rule_id = "MISRA-C:2012 Rule 10.1";
    dev.is_approved = false;
    generator_->registerDeviation(dev);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_certified_ready);
    EXPECT_FALSE(compliance.standards_violations.empty());
}

/**
 * @brief Test compliance tracks complexity violations
 */
TEST_F(SourceFilePackageGeneratorTest, ComplianceTracksComplexityViolations) {
    auto record = createTestSourceFile("SRC-0001", "complex.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.max_cyclomatic_complexity = 25; // Exceeds threshold of 15

    generator_->addSourceFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.complexity_violations.empty());
}

/**
 * @brief Test getting files by type
 */
TEST_F(SourceFilePackageGeneratorTest, GetFilesByType) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("HDR-0001", "fcc.h",
                              SourceFileType::HEADER_C, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("SRC-0002", "fep.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FEP"));

    auto cpp_files = generator_->getFilesByType(SourceFileType::SOURCE_CPP);
    EXPECT_EQ(cpp_files.size(), 2);

    auto headers = generator_->getFilesByType(SourceFileType::HEADER_C);
    EXPECT_EQ(headers.size(), 1);
}

/**
 * @brief Test getting files by component
 */
TEST_F(SourceFilePackageGeneratorTest, GetFilesByComponent) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("SRC-0002", "fcc_hal.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("SRC-0003", "fep.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FEP"));

    auto fcc_files = generator_->getFilesByComponent("FCC");
    EXPECT_EQ(fcc_files.size(), 2);
}

/**
 * @brief Test getting files by DAL
 */
TEST_F(SourceFilePackageGeneratorTest, GetFilesByDAL) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));
    generator_->addSourceFile(createTestSourceFile("SRC-0002", "nav.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::C, "NAV"));

    auto dal_a_files = generator_->getFilesByDAL(DesignAssuranceLevel::A);
    EXPECT_EQ(dal_a_files.size(), 1);

    auto dal_c_files = generator_->getFilesByDAL(DesignAssuranceLevel::C);
    EXPECT_EQ(dal_c_files.size(), 1);
}

/**
 * @brief Test HTML export generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateHTMLExport) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_sfp/sfp_test.html";
    EXPECT_EQ(generator_->generateSFP(SFPExportFormat::HTML, output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("Source File Package") != std::string::npos);
    EXPECT_TRUE(content.find("fcc.cpp") != std::string::npos);
}

/**
 * @brief Test JSON export generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateJSONExport) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_sfp/sfp_test.json";
    EXPECT_EQ(generator_->generateSFP(SFPExportFormat::JSON, output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("sourceFilePackage") != std::string::npos);
    EXPECT_TRUE(content.find("fcc.cpp") != std::string::npos);
}

/**
 * @brief Test CSV export generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateCSVExport) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_sfp/sfp_test.csv";
    EXPECT_EQ(generator_->exportToCSV(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test executive summary generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateExecutiveSummary) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_sfp/executive_summary.html";
    EXPECT_EQ(generator_->generateExecutiveSummary(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test coding standards report generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateCodingStandardsReport) {
    generator_->addSourceFile(createTestSourceFile("SRC-0001", "fcc.cpp",
                              SourceFileType::SOURCE_CPP, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_sfp/coding_standards.html";
    EXPECT_EQ(generator_->generateCodingStandardsReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test complexity report generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateComplexityReport) {
    auto record = createTestSourceFile("SRC-0001", "complex.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.max_cyclomatic_complexity = 25;
    generator_->addSourceFile(record);

    std::string output_path = "/tmp/test_sfp/complexity.html";
    EXPECT_EQ(generator_->generateComplexityReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("complex.cpp") != std::string::npos);
}

/**
 * @brief Test traceability report generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateTraceabilityReport) {
    auto record = createTestSourceFile("SRC-0001", "fcc.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.requirement_refs.push_back("FR-FCC-01");
    record.requirement_refs.push_back("FR-FCC-02");
    generator_->addSourceFile(record);

    std::string output_path = "/tmp/test_sfp/traceability.html";
    EXPECT_EQ(generator_->generateTraceabilityReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test certification evidence package generation
 */
TEST_F(SourceFilePackageGeneratorTest, GenerateCertificationEvidencePackage) {
    auto record = createTestSourceFile("SRC-0001", "fcc.cpp",
                                       SourceFileType::SOURCE_CPP,
                                       DesignAssuranceLevel::A, "FCC");
    record.requirement_refs.push_back("FR-FCC-01");
    generator_->addSourceFile(record);

    std::string output_dir = "/tmp/test_sfp/evidence";
    EXPECT_EQ(generator_->generateCertificationEvidencePackage(output_dir), StatusCode::SUCCESS);

    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Document.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Executive_Summary.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Coding_Standards.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Complexity_Report.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Traceability.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Inventory.csv"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/SFP_Data.json"));
}

/**
 * @brief Test SFPEntryFactory creates valid records
 */
TEST_F(SourceFilePackageGeneratorTest, SFPEntryFactoryCreatesValidRecords) {
    auto record = SFPEntryFactory::createSourceFileRecord(
        "src/test.cpp", SourceFileType::SOURCE_CPP, "FCC", DesignAssuranceLevel::A);

    EXPECT_EQ(record.name, "test.cpp");
    EXPECT_EQ(record.type, SourceFileType::SOURCE_CPP);
    EXPECT_EQ(record.component, "FCC");
    EXPECT_EQ(record.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(record.status, ConfigurationItemStatus::CONTROLLED);
}

/**
 * @brief Test SFPEntryFactory creates function records
 */
TEST_F(SourceFilePackageGeneratorTest, SFPEntryFactoryCreatesFunctionRecords) {
    auto func = SFPEntryFactory::createFunctionRecord(
        "updateControlLaw", "void updateControlLaw(void)", "SRC-0001");

    EXPECT_EQ(func.name, "updateControlLaw");
    EXPECT_EQ(func.file_id, "SRC-0001");
}

/**
 * @brief Test SFPEntryFactory creates deviation records
 */
TEST_F(SourceFilePackageGeneratorTest, SFPEntryFactoryCreatesDeviationRecords) {
    auto dev = SFPEntryFactory::createDeviation(
        "SRC-0001", "MISRA-C:2012 Rule 10.1", 42, "Test deviation");

    EXPECT_EQ(dev.file_id, "SRC-0001");
    EXPECT_EQ(dev.rule_id, "MISRA-C:2012 Rule 10.1");
    EXPECT_EQ(dev.line_number, 42);
    EXPECT_FALSE(dev.is_approved);
}

/**
 * @brief Test SFPUtils generates correct file IDs
 */
TEST_F(SourceFilePackageGeneratorTest, SFPUtilsGeneratesCorrectFileIds) {
    auto src_id = SFPUtils::generateFileId(1, SourceFileType::SOURCE_CPP);
    EXPECT_EQ(src_id, "SRC-0001");

    auto hdr_id = SFPUtils::generateFileId(5, SourceFileType::HEADER_C);
    EXPECT_EQ(hdr_id, "HDR-0005");

    auto tst_id = SFPUtils::generateFileId(10, SourceFileType::TEST_FILE);
    EXPECT_EQ(tst_id, "TST-0010");
}

/**
 * @brief Test SFPUtils infers components correctly
 */
TEST_F(SourceFilePackageGeneratorTest, SFPUtilsInfersComponentCorrectly) {
    EXPECT_EQ(SFPUtils::inferComponent("src/flight_control/fcc.cpp"), "FCC");
    EXPECT_EQ(SFPUtils::inferComponent("src/autopilot/mode.cpp"), "AFDS");
    EXPECT_EQ(SFPUtils::inferComponent("src/sensor_fusion/gps.cpp"), "SIF");
    EXPECT_EQ(SFPUtils::inferComponent("src/envelope_protection/fep.cpp"), "FEP");
    EXPECT_EQ(SFPUtils::inferComponent("src/stall_protection/sps.cpp"), "SPS");
}

/**
 * @brief Test total LOC calculation
 */
TEST_F(SourceFilePackageGeneratorTest, CalculateTotalLOC) {
    std::vector<SourceFileRecord> files;

    auto record1 = createTestSourceFile("SRC-0001", "fcc.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FCC");
    record1.lines_of_code = 100;
    files.push_back(record1);

    auto record2 = createTestSourceFile("SRC-0002", "fep.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FEP");
    record2.lines_of_code = 150;
    files.push_back(record2);

    EXPECT_EQ(SFPUtils::calculateTotalLOC(files), 250);
}

/**
 * @brief Test getting files exceeding complexity
 */
TEST_F(SourceFilePackageGeneratorTest, GetFilesExceedingComplexity) {
    std::vector<SourceFileRecord> files;

    auto record1 = createTestSourceFile("SRC-0001", "simple.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FCC");
    record1.max_cyclomatic_complexity = 5;
    files.push_back(record1);

    auto record2 = createTestSourceFile("SRC-0002", "complex.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FCC");
    record2.max_cyclomatic_complexity = 25;
    files.push_back(record2);

    auto exceeding = SFPUtils::getFilesExceedingComplexity(files, 15);
    EXPECT_EQ(exceeding.size(), 1);
    EXPECT_EQ(exceeding[0], "SRC-0002");
}

/**
 * @brief Test string conversion functions
 */
TEST_F(SourceFilePackageGeneratorTest, StringConversionFunctions) {
    EXPECT_EQ(SourceFileTypeToString(SourceFileType::SOURCE_CPP), "SOURCE_CPP");
    EXPECT_EQ(SourceFileTypeToString(SourceFileType::SOURCE_C), "SOURCE_C");
    EXPECT_EQ(SourceFileTypeToString(SourceFileType::HEADER_C), "HEADER_C");

    EXPECT_EQ(StringToSourceFileType("SOURCE_CPP"), SourceFileType::SOURCE_CPP);
    EXPECT_EQ(StringToSourceFileType("HEADER_C"), SourceFileType::HEADER_C);

    EXPECT_EQ(CodingStandardsStatusToString(CodingStandardsStatus::COMPLIANT), "COMPLIANT");
    EXPECT_EQ(CodingStandardsStatusToString(CodingStandardsStatus::MINOR_DEVIATIONS), "MINOR_DEVIATIONS");

    EXPECT_EQ(StringToCodingStandardsStatus("COMPLIANT"), CodingStandardsStatus::COMPLIANT);

    EXPECT_EQ(SFPExportFormatToString(SFPExportFormat::HTML), "HTML");
    EXPECT_EQ(SFPExportFormatToString(SFPExportFormat::JSON), "JSON");
}

/**
 * @brief Test traceability verification
 */
TEST_F(SourceFilePackageGeneratorTest, VerifyTraceability) {
    auto record1 = createTestSourceFile("SRC-0001", "fcc.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FCC");
    record1.requirement_refs.push_back("FR-FCC-01");
    generator_->addSourceFile(record1);

    auto record2 = createTestSourceFile("SRC-0002", "missing_trace.cpp",
                                        SourceFileType::SOURCE_CPP,
                                        DesignAssuranceLevel::A, "FCC");
    record2.requirement_refs.clear();
    generator_->addSourceFile(record2);

    auto issues = generator_->verifyTraceability();
    EXPECT_EQ(issues.size(), 1);
    EXPECT_TRUE(issues[0].find("missing_trace.cpp") != std::string::npos);
}
