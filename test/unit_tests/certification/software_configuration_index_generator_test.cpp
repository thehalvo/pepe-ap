#include <gtest/gtest.h>
#include "software_configuration_index_generator.h"
#include <fstream>
#include <filesystem>
#include <regex>

using namespace ap;
using namespace ap::certification;

/**
 * @brief Test fixture for Software Configuration Index Generator
 *
 * Tests CR-DEL-05 compliance: Software Configuration Index shall be produced
 * documenting all software components and their versions.
 */
class SoftwareConfigurationIndexGeneratorTest : public ::testing::Test {
protected:
    std::unique_ptr<SoftwareConfigurationIndexGenerator> generator_;

    void SetUp() override {
        generator_ = std::make_unique<SoftwareConfigurationIndexGenerator>();

        SCIGeneratorConfig config;
        config.project_name = "Autopilot System";
        config.project_version = "1.0.0";
        config.system_name = "Flight Control Computer";
        config.part_number = "PN-FCC-001";
        config.dal_level = DesignAssuranceLevel::A;
        config.certification_authority = "FAA";
        config.applicant_organization = "Aerospace Company";
        config.document_number = "SCI-AP-001";
        config.revision = "A";
        config.project_root = "/tmp/test_sci_project";
        config.output_directory = "/tmp/test_sci";
        config.calculate_hashes = true;
        config.include_git_info = false;
        config.include_dependencies = true;

        // Create test project structure
        std::filesystem::create_directories(config.project_root + "/src");
        std::filesystem::create_directories(config.project_root + "/include");

        generator_->initialize(config);
        generator_->setSignatory("Test Engineer", "DER", "Test Organization");
    }

    void TearDown() override {
        // Clean up test files
        std::filesystem::remove_all("/tmp/test_sci_project");
        std::filesystem::remove_all("/tmp/test_sci");
        std::filesystem::remove("test_sci.html");
        std::filesystem::remove("test_sci.xml");
        std::filesystem::remove("test_sci.json");
        std::filesystem::remove("test_sci.csv");
        std::filesystem::remove("test_executive_summary.html");
        std::filesystem::remove("test_tool_summary.html");
    }

    // Helper to create a test configuration item
    ConfigurationItem createTestItem(const std::string& id,
                                     const std::string& name,
                                     ConfigurationItemType type,
                                     DesignAssuranceLevel dal,
                                     const std::string& component) {
        ConfigurationItem item;
        item.item_id = id;
        item.name = name;
        item.path = "src/" + name;
        item.type = type;
        item.status = ConfigurationItemStatus::CONTROLLED;
        item.dal_level = dal;
        item.component = component;
        item.version = "1.0.0";
        item.sha256_hash = "abc123def456789012345678901234567890123456789012345678901234";
        item.file_size_bytes = 1024;
        item.creation_date = "2025-01-15";
        item.last_modified_date = "2025-01-20";
        return item;
    }

    // Helper to create a test tool
    ToolQualificationRecord createTestTool(const std::string& id,
                                           const std::string& name,
                                           ToolQualificationRecord::QualificationLevel level) {
        ToolQualificationRecord tool;
        tool.tool_id = id;
        tool.tool_name = name;
        tool.vendor = "Test Vendor";
        tool.version = "1.0.0";
        tool.tool_type = "Compiler";
        tool.qualification_level = level;
        tool.qualification_status = (level == ToolQualificationRecord::QualificationLevel::NOT_APPLICABLE)
            ? "Not Required" : "Qualified";
        return tool;
    }
};

/**
 * @brief Test initialization with valid configuration
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, InitializationWithValidConfig) {
    auto config = generator_->getConfig();
    EXPECT_EQ(config.project_name, "Autopilot System");
    EXPECT_EQ(config.system_name, "Flight Control Computer");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(config.certification_authority, "FAA");
}

/**
 * @brief Test initialization with invalid configuration fails
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, InitializationWithInvalidConfigFails) {
    auto new_generator = std::make_unique<SoftwareConfigurationIndexGenerator>();

    SCIGeneratorConfig invalid_config;
    // Missing required fields
    invalid_config.project_name = "";
    invalid_config.system_name = "";

    EXPECT_EQ(new_generator->initialize(invalid_config), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test CR-DEL-05: Empty SCI is non-compliant
 *
 * Verifies that an SCI with no items is flagged as non-compliant.
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CRDEL05_EmptySCIIsNonCompliant) {
    auto findings = SCIUtils::validateCRDEL05Compliance(*generator_);

    // Should have violation for no items
    bool found_violation = false;
    for (const auto& finding : findings) {
        if (finding.find("VIOLATION") != std::string::npos &&
            finding.find("No configuration items") != std::string::npos) {
            found_violation = true;
            break;
        }
    }
    EXPECT_TRUE(found_violation);
}

/**
 * @brief Test CR-DEL-05: SCI with controlled items is compliant
 *
 * Verifies that a properly populated SCI is compliant.
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CRDEL05_PopulatedSCIIsCompliant) {
    // Add controlled configuration items
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "flight_control.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-HDR-0001", "flight_control.h",
        ConfigurationItemType::HEADER_FILE, DesignAssuranceLevel::A, "FCC"));

    auto compliance = generator_->assessCompliance();

    EXPECT_TRUE(compliance.is_compliant);
    EXPECT_TRUE(compliance.is_complete);
    EXPECT_TRUE(compliance.uncontrolled_items.empty());
}

/**
 * @brief Test CR-DEL-05: Uncontrolled items cause non-compliance
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CRDEL05_UncontrolledItemsCauseNonCompliance) {
    ConfigurationItem uncontrolled = createTestItem(
        "CI-SRC-0001", "uncontrolled.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    uncontrolled.status = ConfigurationItemStatus::PENDING_REVIEW;

    generator_->addConfigurationItem(uncontrolled);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_compliant);
    EXPECT_FALSE(compliance.is_certified_ready);
    EXPECT_EQ(compliance.uncontrolled_items.size(), 1);
}

/**
 * @brief Test adding configuration items
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, AddConfigurationItem) {
    ConfigurationItem item = createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");

    EXPECT_EQ(generator_->addConfigurationItem(item), StatusCode::SUCCESS);

    auto retrieved = generator_->getItem("CI-SRC-0001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "test.cpp");
    EXPECT_EQ(retrieved->type, ConfigurationItemType::SOURCE_CODE);
    EXPECT_EQ(retrieved->dal_level, DesignAssuranceLevel::A);
}

/**
 * @brief Test adding item with invalid data fails
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, AddInvalidItemFails) {
    ConfigurationItem invalid_item;
    invalid_item.item_id = "";  // Invalid: empty ID
    invalid_item.name = "";     // Invalid: empty name

    EXPECT_EQ(generator_->addConfigurationItem(invalid_item), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test removing configuration items
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, RemoveConfigurationItem) {
    ConfigurationItem item = createTestItem(
        "CI-SRC-0001", "to_remove.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    generator_->addConfigurationItem(item);

    EXPECT_EQ(generator_->removeConfigurationItem("CI-SRC-0001"), StatusCode::SUCCESS);
    EXPECT_FALSE(generator_->getItem("CI-SRC-0001").has_value());
}

/**
 * @brief Test removing non-existent item fails
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, RemoveNonExistentItemFails) {
    EXPECT_EQ(generator_->removeConfigurationItem("NON-EXISTENT"), StatusCode::ERROR_NOT_FOUND);
}

/**
 * @brief Test updating configuration items
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UpdateConfigurationItem) {
    ConfigurationItem item = createTestItem(
        "CI-SRC-0001", "original.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    generator_->addConfigurationItem(item);

    item.name = "updated.cpp";
    item.version = "2.0.0";
    EXPECT_EQ(generator_->updateConfigurationItem(item), StatusCode::SUCCESS);

    auto retrieved = generator_->getItem("CI-SRC-0001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "updated.cpp");
    EXPECT_EQ(retrieved->version, "2.0.0");
}

/**
 * @brief Test baseline creation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CreateBaseline) {
    SoftwareBaseline baseline = SCIEntryFactory::createBaseline(
        "Release 1.0", "1.0.0", "Initial certification release");
    baseline.release_type = "Certification";

    EXPECT_EQ(generator_->createBaseline(baseline), StatusCode::SUCCESS);

    auto retrieved = generator_->getBaseline(baseline.baseline_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "Release 1.0");
    EXPECT_EQ(retrieved->version, "1.0.0");
}

/**
 * @brief Test tool registration
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, RegisterTool) {
    ToolQualificationRecord tool = createTestTool(
        "TOOL-001", "GCC",
        ToolQualificationRecord::QualificationLevel::TQL_5);
    tool.qualification_status = "Qualified";

    EXPECT_EQ(generator_->registerTool(tool), StatusCode::SUCCESS);

    auto tools = generator_->getAllTools();
    EXPECT_EQ(tools.size(), 1);
    EXPECT_EQ(tools[0].tool_name, "GCC");
}

/**
 * @brief Test statistics calculation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, StatisticsCalculation) {
    // Add various items
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "file1.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0002", "file2.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-HDR-0001", "file1.h",
        ConfigurationItemType::HEADER_FILE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0003", "sensor.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::B, "SIF"));

    auto stats = generator_->calculateStatistics();

    EXPECT_EQ(stats.total_items, 4);
    EXPECT_EQ(stats.total_source_files, 3);
    EXPECT_EQ(stats.total_header_files, 1);
    EXPECT_EQ(stats.items_by_dal[DesignAssuranceLevel::A], 3);
    EXPECT_EQ(stats.items_by_dal[DesignAssuranceLevel::B], 1);
    EXPECT_EQ(stats.items_by_component["FCC"], 3);
    EXPECT_EQ(stats.items_by_component["SIF"], 1);
}

/**
 * @brief Test getting items by type
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, GetItemsByType) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "source1.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0002", "source2.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-HDR-0001", "header1.h",
        ConfigurationItemType::HEADER_FILE, DesignAssuranceLevel::A, "FCC"));

    auto source_items = generator_->getItemsByType(ConfigurationItemType::SOURCE_CODE);
    EXPECT_EQ(source_items.size(), 2);

    auto header_items = generator_->getItemsByType(ConfigurationItemType::HEADER_FILE);
    EXPECT_EQ(header_items.size(), 1);
}

/**
 * @brief Test getting items by DAL
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, GetItemsByDAL) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "dal_a.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0002", "dal_a2.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0003", "dal_b.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::B, "SIF"));

    auto dal_a_items = generator_->getItemsByDAL(DesignAssuranceLevel::A);
    EXPECT_EQ(dal_a_items.size(), 2);

    auto dal_b_items = generator_->getItemsByDAL(DesignAssuranceLevel::B);
    EXPECT_EQ(dal_b_items.size(), 1);
}

/**
 * @brief Test getting items by component
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, GetItemsByComponent) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "fcc1.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0002", "fcc2.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0003", "afds.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::B, "AFDS"));

    auto fcc_items = generator_->getItemsByComponent("FCC");
    EXPECT_EQ(fcc_items.size(), 2);

    auto afds_items = generator_->getItemsByComponent("AFDS");
    EXPECT_EQ(afds_items.size(), 1);
}

/**
 * @brief Test HTML SCI generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, HTMLSCIGeneration) {
    // Add test data
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    StatusCode status = generator_->generateSCI(
        SCIExportFormat::HTML, "test_sci.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify file exists and contains expected content
    std::ifstream file("test_sci.html");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Software Configuration Index") != std::string::npos);
    EXPECT_TRUE(content.find("Autopilot System") != std::string::npos);
    EXPECT_TRUE(content.find("CR-DEL-05") != std::string::npos);
    EXPECT_TRUE(content.find("CI-SRC-0001") != std::string::npos);
}

/**
 * @brief Test XML SCI generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, XMLSCIGeneration) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    StatusCode status = generator_->generateSCI(
        SCIExportFormat::XML, "test_sci.xml");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_sci.xml");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("<?xml version=\"1.0\"") != std::string::npos);
    EXPECT_TRUE(content.find("<SoftwareConfigurationIndex") != std::string::npos);
    EXPECT_TRUE(content.find("<ConfigurationItems") != std::string::npos);
    EXPECT_TRUE(content.find("<ComplianceStatus>") != std::string::npos);
}

/**
 * @brief Test JSON SCI generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, JSONSCIGeneration) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    StatusCode status = generator_->generateSCI(
        SCIExportFormat::JSON, "test_sci.json");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_sci.json");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("\"documentInfo\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"complianceStatus\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"configurationItems\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"statistics\"") != std::string::npos);
}

/**
 * @brief Test CSV export
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CSVExport) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    StatusCode status = generator_->exportToCSV("test_sci.csv");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_sci.csv");
    ASSERT_TRUE(file.good());

    std::string header;
    std::getline(file, header);
    file.close();

    EXPECT_TRUE(header.find("Item ID") != std::string::npos);
    EXPECT_TRUE(header.find("Name") != std::string::npos);
    EXPECT_TRUE(header.find("Type") != std::string::npos);
    EXPECT_TRUE(header.find("DAL") != std::string::npos);
}

/**
 * @brief Test executive summary generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, ExecutiveSummaryGeneration) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    StatusCode status = generator_->generateExecutiveSummary("test_executive_summary.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_executive_summary.html");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Executive Summary") != std::string::npos);
    EXPECT_TRUE(content.find("Configuration Control Status") != std::string::npos);
}

/**
 * @brief Test tool qualification summary generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, ToolQualificationSummaryGeneration) {
    generator_->registerTool(createTestTool(
        "TOOL-001", "GCC",
        ToolQualificationRecord::QualificationLevel::TQL_5));

    StatusCode status = generator_->generateToolQualificationSummary("test_tool_summary.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_tool_summary.html");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Tool Qualification Summary") != std::string::npos);
    EXPECT_TRUE(content.find("GCC") != std::string::npos);
}

/**
 * @brief Test certification evidence package generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CertificationEvidencePackageGeneration) {
    // Create test data
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "flight_control.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));
    generator_->addConfigurationItem(createTestItem(
        "CI-HDR-0001", "flight_control.h",
        ConfigurationItemType::HEADER_FILE, DesignAssuranceLevel::A, "FCC"));

    generator_->registerTool(createTestTool(
        "TOOL-001", "GCC",
        ToolQualificationRecord::QualificationLevel::TQL_5));

    StatusCode status = generator_->generateCertificationEvidencePackage("/tmp/test_sci");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify all expected files exist
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/index.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/software_configuration_index.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/software_configuration_index.xml"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/software_configuration_index.json"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/executive_summary.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/tool_qualification_summary.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_sci/configuration_items.csv"));
}

/**
 * @brief Test SCIEntryFactory source code item creation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, FactoryCreateSourceCodeItem) {
    auto item = SCIEntryFactory::createSourceCodeItem(
        "src/test.cpp", "FCC", DesignAssuranceLevel::A);

    EXPECT_EQ(item.path, "src/test.cpp");
    EXPECT_EQ(item.name, "test.cpp");
    EXPECT_EQ(item.component, "FCC");
    EXPECT_EQ(item.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(item.type, ConfigurationItemType::SOURCE_CODE);
    EXPECT_EQ(item.status, ConfigurationItemStatus::CONTROLLED);
}

/**
 * @brief Test SCIEntryFactory tool record creation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, FactoryCreateToolRecord) {
    auto tool = SCIEntryFactory::createToolRecord(
        "GCC", "GNU", "11.0",
        ToolQualificationRecord::QualificationLevel::TQL_5);

    EXPECT_EQ(tool.tool_name, "GCC");
    EXPECT_EQ(tool.vendor, "GNU");
    EXPECT_EQ(tool.version, "11.0");
    EXPECT_EQ(tool.qualification_level, ToolQualificationRecord::QualificationLevel::TQL_5);
    EXPECT_FALSE(tool.tool_id.empty());
}

/**
 * @brief Test SCIEntryFactory baseline creation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, FactoryCreateBaseline) {
    auto baseline = SCIEntryFactory::createBaseline(
        "Release 1.0", "1.0.0", "Test baseline");

    EXPECT_EQ(baseline.name, "Release 1.0");
    EXPECT_EQ(baseline.version, "1.0.0");
    EXPECT_EQ(baseline.description, "Test baseline");
    EXPECT_EQ(baseline.baseline_id, "BL-1.0.0");
    EXPECT_FALSE(baseline.is_released);
    EXPECT_FALSE(baseline.is_certified);
}

/**
 * @brief Test SCIUtils CR-DEL-05 validation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UtilsCRDEL05Validation) {
    // Create compliant SCI
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    auto findings = SCIUtils::validateCRDEL05Compliance(*generator_);
    EXPECT_EQ(findings.size(), 1);
    EXPECT_TRUE(findings[0].find("COMPLIANT") != std::string::npos);
}

/**
 * @brief Test SCIUtils item ID generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UtilsItemIdGeneration) {
    std::string src_id = SCIUtils::generateItemId(1, ConfigurationItemType::SOURCE_CODE);
    std::string hdr_id = SCIUtils::generateItemId(42, ConfigurationItemType::HEADER_FILE);
    std::string exe_id = SCIUtils::generateItemId(100, ConfigurationItemType::EXECUTABLE);

    EXPECT_EQ(src_id, "CI-SRC-0001");
    EXPECT_EQ(hdr_id, "CI-HDR-0042");
    EXPECT_EQ(exe_id, "CI-EXE-0100");
}

/**
 * @brief Test SCIUtils baseline ID generation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UtilsBaselineIdGeneration) {
    std::string baseline_id = SCIUtils::generateBaselineId("1.0.0");
    EXPECT_EQ(baseline_id, "BL-1.0.0");
}

/**
 * @brief Test SCIUtils component inference
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UtilsComponentInference) {
    EXPECT_EQ(SCIUtils::inferComponent("src/fcc/flight_control.cpp"), "FCC");
    EXPECT_EQ(SCIUtils::inferComponent("src/afds/mode_manager.cpp"), "AFDS");
    EXPECT_EQ(SCIUtils::inferComponent("src/fep/envelope_protection.cpp"), "FEP");
    EXPECT_EQ(SCIUtils::inferComponent("src/sps/stall_protection.cpp"), "SPS");
    EXPECT_EQ(SCIUtils::inferComponent("src/sensor/interface.cpp"), "SIF");
    EXPECT_EQ(SCIUtils::inferComponent("src/utils/common.cpp"), "GENERAL");
}

/**
 * @brief Test SCIUtils baseline comparison
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, UtilsBaselineComparison) {
    SoftwareBaseline baseline1;
    baseline1.baseline_id = "BL-1.0.0";
    baseline1.name = "Baseline 1";
    baseline1.configuration_items = {"CI-SRC-0001", "CI-SRC-0002", "CI-HDR-0001"};
    baseline1.item_versions["CI-SRC-0001"] = "1.0.0";
    baseline1.item_versions["CI-SRC-0002"] = "1.0.0";

    SoftwareBaseline baseline2;
    baseline2.baseline_id = "BL-2.0.0";
    baseline2.name = "Baseline 2";
    baseline2.configuration_items = {"CI-SRC-0001", "CI-SRC-0003", "CI-HDR-0001"};
    baseline2.item_versions["CI-SRC-0001"] = "2.0.0";  // Modified
    baseline2.item_versions["CI-SRC-0003"] = "1.0.0";  // Added

    auto comparison = SCIUtils::compareBaselines(baseline1, baseline2);

    EXPECT_FALSE(comparison["added"].empty());      // CI-SRC-0003 added
    EXPECT_FALSE(comparison["removed"].empty());    // CI-SRC-0002 removed
    EXPECT_FALSE(comparison["modified"].empty());   // CI-SRC-0001 modified
}

/**
 * @brief Test string conversion functions
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, StringConversions) {
    // ConfigurationItemType
    EXPECT_EQ(ConfigurationItemTypeToString(ConfigurationItemType::SOURCE_CODE), "SOURCE_CODE");
    EXPECT_EQ(StringToConfigurationItemType("SOURCE_CODE"), ConfigurationItemType::SOURCE_CODE);

    // ConfigurationItemStatus
    EXPECT_EQ(ConfigurationItemStatusToString(ConfigurationItemStatus::CONTROLLED), "CONTROLLED");
    EXPECT_EQ(StringToConfigurationItemStatus("BASELINE"), ConfigurationItemStatus::BASELINE);

    // SCIExportFormat
    EXPECT_EQ(SCIExportFormatToString(SCIExportFormat::HTML), "HTML");
    EXPECT_EQ(SCIExportFormatToString(SCIExportFormat::XML), "XML");
    EXPECT_EQ(SCIExportFormatToString(SCIExportFormat::JSON), "JSON");

    // ToolQualificationLevel
    EXPECT_EQ(ToolQualificationLevelToString(
        ToolQualificationRecord::QualificationLevel::TQL_1), "TQL-1");
    EXPECT_EQ(ToolQualificationLevelToString(
        ToolQualificationRecord::QualificationLevel::NOT_APPLICABLE), "N/A");
}

/**
 * @brief Test requirement traceability - verifies CR-DEL-05 link in output
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, RequirementTraceabilityCRDEL05) {
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "test.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    generator_->generateSCI(SCIExportFormat::HTML, "test_sci.html");

    std::ifstream file("test_sci.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    // Verify CR-DEL-05 requirement is referenced
    EXPECT_TRUE(content.find("CR-DEL-05") != std::string::npos);
    EXPECT_TRUE(content.find("Software Configuration Index shall be produced") != std::string::npos);
}

/**
 * @brief Test integrity hash validation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, IntegrityHashValidation) {
    ConfigurationItem with_hash = createTestItem(
        "CI-SRC-0001", "with_hash.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    // Already has hash from createTestItem

    ConfigurationItem without_hash = createTestItem(
        "CI-SRC-0002", "without_hash.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    without_hash.sha256_hash = "";  // Remove hash

    generator_->addConfigurationItem(with_hash);
    generator_->addConfigurationItem(without_hash);

    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.missing_hashes.size(), 1);
    EXPECT_TRUE(compliance.warnings.size() > 0);
}

/**
 * @brief Test certification readiness validation
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, CertificationReadinessValidation) {
    // Add properly controlled items
    generator_->addConfigurationItem(createTestItem(
        "CI-SRC-0001", "controlled.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC"));

    EXPECT_TRUE(generator_->validateCertificationReadiness());

    // Add uncontrolled item
    ConfigurationItem uncontrolled = createTestItem(
        "CI-SRC-0002", "uncontrolled.cpp",
        ConfigurationItemType::SOURCE_CODE, DesignAssuranceLevel::A, "FCC");
    uncontrolled.status = ConfigurationItemStatus::MODIFIED;
    generator_->addConfigurationItem(uncontrolled);

    EXPECT_FALSE(generator_->validateCertificationReadiness());
}

/**
 * @brief Test all configuration item types
 */
TEST_F(SoftwareConfigurationIndexGeneratorTest, AllConfigurationItemTypes) {
    std::vector<ConfigurationItemType> types = {
        ConfigurationItemType::SOURCE_CODE,
        ConfigurationItemType::HEADER_FILE,
        ConfigurationItemType::OBJECT_CODE,
        ConfigurationItemType::EXECUTABLE,
        ConfigurationItemType::LIBRARY,
        ConfigurationItemType::DATA_FILE,
        ConfigurationItemType::PARAMETER_FILE,
        ConfigurationItemType::BUILD_SCRIPT,
        ConfigurationItemType::TEST_PROCEDURE,
        ConfigurationItemType::TEST_DATA,
        ConfigurationItemType::DOCUMENTATION,
        ConfigurationItemType::TOOL,
        ConfigurationItemType::THIRD_PARTY,
        ConfigurationItemType::FIRMWARE
    };

    int seq = 1;
    for (const auto& type : types) {
        ConfigurationItem item;
        item.item_id = SCIUtils::generateItemId(seq++, type);
        item.name = "test_" + ConfigurationItemTypeToString(type);
        item.type = type;
        item.status = ConfigurationItemStatus::CONTROLLED;
        item.dal_level = DesignAssuranceLevel::B;

        EXPECT_EQ(generator_->addConfigurationItem(item), StatusCode::SUCCESS);
    }

    auto stats = generator_->calculateStatistics();
    EXPECT_EQ(stats.total_items, types.size());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
