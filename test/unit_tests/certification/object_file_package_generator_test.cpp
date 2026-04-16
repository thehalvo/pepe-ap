#include <gtest/gtest.h>
#include "object_file_package_generator.h"
#include <fstream>
#include <filesystem>

using namespace ap;
using namespace ap::certification;

/**
 * @brief Test fixture for Object File Package Generator
 *
 * Tests DO-178C OFP requirements for certification deliverable packaging
 * of compiled object code, executables, and load images.
 *
 * Requirements Traceability:
 * - CR-DEL-05: Software Configuration Index documentation
 * - CR-SW-07: Source code to design/requirements traceability
 * - DR-FCC-01: DAL A/B development per DO-178C
 */
class ObjectFilePackageGeneratorTest : public ::testing::Test {
protected:
    std::unique_ptr<ObjectFilePackageGenerator> generator_;

    void SetUp() override {
        generator_ = std::make_unique<ObjectFilePackageGenerator>();

        OFPGeneratorConfig config;
        config.project_name = "Autopilot System";
        config.project_version = "1.0.0";
        config.system_name = "Flight Control Computer";
        config.part_number = "PN-FCC-001";
        config.dal_level = DesignAssuranceLevel::A;
        config.certification_authority = "FAA";
        config.applicant_organization = "Aerospace Company";
        config.document_number = "OFP-AP-001";
        config.revision = "A";
        config.project_root = "/tmp/test_ofp_project";
        config.build_directory = "/tmp/test_ofp_project/build";
        config.output_directory = "/tmp/test_ofp";
        config.calculate_hashes = true;

        std::filesystem::create_directories(config.project_root + "/build");
        std::filesystem::create_directories(config.output_directory);

        generator_->initialize(config);
        generator_->setSignatory("Test Engineer", "DER", "Test Organization");
    }

    void TearDown() override {
        std::filesystem::remove_all("/tmp/test_ofp_project");
        std::filesystem::remove_all("/tmp/test_ofp");
    }

    ObjectFileRecord createTestObjectFile(const std::string& id,
                                          const std::string& name,
                                          ObjectFileType type,
                                          DesignAssuranceLevel dal,
                                          const std::string& component) {
        ObjectFileRecord record;
        record.file_id = id;
        record.name = name;
        record.path = "build/" + name;
        record.type = type;
        record.status = ConfigurationItemStatus::CONTROLLED;
        record.dal_level = dal;
        record.component = component;
        record.version = "1.0.0";
        record.sha256_hash = "abc123def456789012345678901234567890123456789012345678901234";
        record.md5_hash = "abc123def4567890abc123def4567890";
        record.crc32 = 0x12345678;
        record.file_size_bytes = 4096;
        record.text_section_size = 2048;
        record.data_section_size = 512;
        record.bss_section_size = 256;
        return record;
    }

    BuildEnvironment createTestBuildEnvironment(const std::string& id) {
        BuildEnvironment env;
        env.environment_id = id;
        env.host_os = "Linux";
        env.host_os_version = "Ubuntu 22.04";
        env.compiler_name = "GCC";
        env.compiler_version = "12.2.0";
        env.linker_name = "GNU ld";
        env.linker_version = "2.38";
        env.target_architecture = "ARM Cortex-M4";
        env.target_processor = "STM32F407";
        env.compiler_qualified = true;
        env.linker_qualified = true;
        env.compiler_tql = "TQL-5";
        env.linker_tql = "TQL-5";
        return env;
    }

    LoadImage createTestLoadImage(const std::string& id) {
        LoadImage load;
        load.load_id = id;
        load.part_number = "PN-FCC-001";
        load.version = "1.0.0";
        load.description = "Flight Control Computer Load Image";
        load.sha256_hash = "abc123def456789012345678901234567890123456789012345678901234";
        load.crc32 = 0x12345678;
        load.total_size_bytes = 256 * 1024;
        load.flash_base_address = 0x08000000;
        load.flash_size = 512 * 1024;
        load.ram_base_address = 0x20000000;
        load.ram_size = 128 * 1024;
        load.stack_size = 8 * 1024;
        load.heap_size = 16 * 1024;
        load.dal_level = DesignAssuranceLevel::A;
        load.is_certified = false;
        return load;
    }
};

/**
 * @brief Test initialization with valid configuration
 */
TEST_F(ObjectFilePackageGeneratorTest, InitializationWithValidConfig) {
    auto config = generator_->getConfig();
    EXPECT_EQ(config.project_name, "Autopilot System");
    EXPECT_EQ(config.system_name, "Flight Control Computer");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(config.certification_authority, "FAA");
}

/**
 * @brief Test initialization with invalid configuration fails
 */
TEST_F(ObjectFilePackageGeneratorTest, InitializationWithInvalidConfigFails) {
    auto new_generator = std::make_unique<ObjectFilePackageGenerator>();

    OFPGeneratorConfig invalid_config;
    invalid_config.project_name = "";
    invalid_config.system_name = "";

    EXPECT_EQ(new_generator->initialize(invalid_config), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test empty OFP is non-compliant
 */
TEST_F(ObjectFilePackageGeneratorTest, EmptyOFPIsNonCompliant) {
    auto findings = OFPUtils::validateDO178CCompliance(*generator_);

    bool found_violation = false;
    for (const auto& finding : findings) {
        if (finding.find("VIOLATION") != std::string::npos &&
            finding.find("No object files") != std::string::npos) {
            found_violation = true;
            break;
        }
    }
    EXPECT_TRUE(found_violation);
}

/**
 * @brief Test adding object files
 */
TEST_F(ObjectFilePackageGeneratorTest, AddObjectFile) {
    auto record = createTestObjectFile("OBJ-0001", "flight_control.o",
                                       ObjectFileType::RELOCATABLE,
                                       DesignAssuranceLevel::A, "FCC");

    EXPECT_EQ(generator_->addObjectFile(record), StatusCode::SUCCESS);

    auto retrieved = generator_->getFile("OBJ-0001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "flight_control.o");
    EXPECT_EQ(retrieved->type, ObjectFileType::RELOCATABLE);
    EXPECT_EQ(retrieved->dal_level, DesignAssuranceLevel::A);
}

/**
 * @brief Test adding file with invalid data fails
 */
TEST_F(ObjectFilePackageGeneratorTest, AddInvalidFileFails) {
    ObjectFileRecord invalid;
    invalid.file_id = "";
    invalid.name = "";

    EXPECT_EQ(generator_->addObjectFile(invalid), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test removing object files
 */
TEST_F(ObjectFilePackageGeneratorTest, RemoveObjectFile) {
    auto record = createTestObjectFile("OBJ-0001", "test.o",
                                       ObjectFileType::RELOCATABLE,
                                       DesignAssuranceLevel::B, "SIF");

    generator_->addObjectFile(record);
    EXPECT_EQ(generator_->removeObjectFile("OBJ-0001"), StatusCode::SUCCESS);
    EXPECT_FALSE(generator_->getFile("OBJ-0001").has_value());
}

/**
 * @brief Test removing non-existent file fails
 */
TEST_F(ObjectFilePackageGeneratorTest, RemoveNonExistentFileFails) {
    EXPECT_EQ(generator_->removeObjectFile("INVALID-ID"), StatusCode::NOT_FOUND);
}

/**
 * @brief Test build environment registration
 */
TEST_F(ObjectFilePackageGeneratorTest, RegisterBuildEnvironment) {
    auto env = createTestBuildEnvironment("ENV-001");

    EXPECT_EQ(generator_->registerBuildEnvironment(env), StatusCode::SUCCESS);

    auto envs = generator_->getAllBuildEnvironments();
    EXPECT_EQ(envs.size(), 1);
    EXPECT_EQ(envs[0].compiler_name, "GCC");
    EXPECT_TRUE(envs[0].compiler_qualified);
}

/**
 * @brief Test load image registration
 */
TEST_F(ObjectFilePackageGeneratorTest, RegisterLoadImage) {
    auto load = createTestLoadImage("LOAD-001");

    EXPECT_EQ(generator_->registerLoadImage(load), StatusCode::SUCCESS);

    auto retrieved = generator_->getLoadImage("LOAD-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->part_number, "PN-FCC-001");
    EXPECT_EQ(retrieved->flash_base_address, 0x08000000);
}

/**
 * @brief Test statistics calculation
 */
TEST_F(ObjectFilePackageGeneratorTest, CalculateStatistics) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("OBJ-0002", "fep.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FEP"));
    generator_->addObjectFile(createTestObjectFile("EXE-0001", "autopilot",
                              ObjectFileType::EXECUTABLE, DesignAssuranceLevel::A, "SYS"));

    auto stats = generator_->calculateStatistics();

    EXPECT_EQ(stats.total_files, 3);
    EXPECT_EQ(stats.files_by_type[ObjectFileType::RELOCATABLE], 2);
    EXPECT_EQ(stats.files_by_type[ObjectFileType::EXECUTABLE], 1);
    EXPECT_EQ(stats.files_by_dal[DesignAssuranceLevel::A], 3);
}

/**
 * @brief Test compliance assessment with controlled files
 */
TEST_F(ObjectFilePackageGeneratorTest, ComplianceWithControlledFiles) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    auto env = createTestBuildEnvironment("ENV-001");
    generator_->registerBuildEnvironment(env);

    auto compliance = generator_->assessCompliance();

    EXPECT_TRUE(compliance.is_compliant);
    EXPECT_TRUE(compliance.missing_hashes.empty());
}

/**
 * @brief Test compliance fails with uncontrolled files
 */
TEST_F(ObjectFilePackageGeneratorTest, ComplianceFailsWithUncontrolledFiles) {
    auto record = createTestObjectFile("OBJ-0001", "modified.o",
                                       ObjectFileType::RELOCATABLE,
                                       DesignAssuranceLevel::A, "FCC");
    record.status = ConfigurationItemStatus::MODIFIED;

    generator_->addObjectFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_certified_ready);
    EXPECT_FALSE(compliance.uncontrolled_files.empty());
}

/**
 * @brief Test compliance fails with missing hashes
 */
TEST_F(ObjectFilePackageGeneratorTest, ComplianceFailsWithMissingHash) {
    auto record = createTestObjectFile("OBJ-0001", "no_hash.o",
                                       ObjectFileType::RELOCATABLE,
                                       DesignAssuranceLevel::A, "FCC");
    record.sha256_hash = "";

    generator_->addObjectFile(record);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.is_compliant);
    EXPECT_FALSE(compliance.missing_hashes.empty());
}

/**
 * @brief Test compliance warning for unqualified tools
 */
TEST_F(ObjectFilePackageGeneratorTest, ComplianceWarnsUnqualifiedTools) {
    auto env = createTestBuildEnvironment("ENV-001");
    env.compiler_qualified = false;
    env.linker_qualified = false;

    generator_->registerBuildEnvironment(env);

    auto compliance = generator_->assessCompliance();

    EXPECT_FALSE(compliance.unqualified_tools.empty());
}

/**
 * @brief Test getting files by type
 */
TEST_F(ObjectFilePackageGeneratorTest, GetFilesByType) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("LIB-0001", "libfcc.a",
                              ObjectFileType::STATIC_LIBRARY, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("OBJ-0002", "fep.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FEP"));

    auto relocatables = generator_->getFilesByType(ObjectFileType::RELOCATABLE);
    EXPECT_EQ(relocatables.size(), 2);

    auto libraries = generator_->getFilesByType(ObjectFileType::STATIC_LIBRARY);
    EXPECT_EQ(libraries.size(), 1);
}

/**
 * @brief Test getting files by component
 */
TEST_F(ObjectFilePackageGeneratorTest, GetFilesByComponent) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("OBJ-0002", "fcc_hal.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("OBJ-0003", "fep.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FEP"));

    auto fcc_files = generator_->getFilesByComponent("FCC");
    EXPECT_EQ(fcc_files.size(), 2);
}

/**
 * @brief Test getting files by DAL
 */
TEST_F(ObjectFilePackageGeneratorTest, GetFilesByDAL) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->addObjectFile(createTestObjectFile("OBJ-0002", "nav.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::C, "NAV"));

    auto dal_a_files = generator_->getFilesByDAL(DesignAssuranceLevel::A);
    EXPECT_EQ(dal_a_files.size(), 1);

    auto dal_c_files = generator_->getFilesByDAL(DesignAssuranceLevel::C);
    EXPECT_EQ(dal_c_files.size(), 1);
}

/**
 * @brief Test HTML export generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateHTMLExport) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_ofp/ofp_test.html";
    EXPECT_EQ(generator_->generateOFP(OFPExportFormat::HTML, output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("Object File Package") != std::string::npos);
    EXPECT_TRUE(content.find("fcc.o") != std::string::npos);
}

/**
 * @brief Test JSON export generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateJSONExport) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_ofp/ofp_test.json";
    EXPECT_EQ(generator_->generateOFP(OFPExportFormat::JSON, output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    std::ifstream file(output_path);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("objectFilePackage") != std::string::npos);
    EXPECT_TRUE(content.find("fcc.o") != std::string::npos);
}

/**
 * @brief Test CSV export generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateCSVExport) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_ofp/ofp_test.csv";
    EXPECT_EQ(generator_->exportToCSV(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test executive summary generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateExecutiveSummary) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_ofp/executive_summary.html";
    EXPECT_EQ(generator_->generateExecutiveSummary(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test build environment report generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateBuildEnvironmentReport) {
    generator_->registerBuildEnvironment(createTestBuildEnvironment("ENV-001"));

    std::string output_path = "/tmp/test_ofp/build_env.html";
    EXPECT_EQ(generator_->generateBuildEnvironmentReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test memory map report generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateMemoryMapReport) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));

    std::string output_path = "/tmp/test_ofp/memory_map.html";
    EXPECT_EQ(generator_->generateMemoryMapReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test load manifest generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateLoadManifest) {
    generator_->registerLoadImage(createTestLoadImage("LOAD-001"));

    std::string output_path = "/tmp/test_ofp/load_manifest.html";
    EXPECT_EQ(generator_->generateLoadManifest("LOAD-001", output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists(output_path));
}

/**
 * @brief Test load manifest fails for non-existent load
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateLoadManifestFailsForInvalidLoad) {
    std::string output_path = "/tmp/test_ofp/invalid_manifest.html";
    EXPECT_EQ(generator_->generateLoadManifest("INVALID-LOAD", output_path), StatusCode::NOT_FOUND);
}

/**
 * @brief Test certification evidence package generation
 */
TEST_F(ObjectFilePackageGeneratorTest, GenerateCertificationEvidencePackage) {
    generator_->addObjectFile(createTestObjectFile("OBJ-0001", "fcc.o",
                              ObjectFileType::RELOCATABLE, DesignAssuranceLevel::A, "FCC"));
    generator_->registerBuildEnvironment(createTestBuildEnvironment("ENV-001"));

    std::string output_dir = "/tmp/test_ofp/evidence";
    EXPECT_EQ(generator_->generateCertificationEvidencePackage(output_dir), StatusCode::SUCCESS);

    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Document.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Executive_Summary.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Build_Environment.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Memory_Map.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Inventory.csv"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/OFP_Data.json"));
}

/**
 * @brief Test OFPEntryFactory creates valid records
 */
TEST_F(ObjectFilePackageGeneratorTest, OFPEntryFactoryCreatesValidRecords) {
    auto record = OFPEntryFactory::createObjectFileRecord(
        "build/test.o", ObjectFileType::RELOCATABLE, "FCC", DesignAssuranceLevel::A);

    EXPECT_EQ(record.name, "test.o");
    EXPECT_EQ(record.type, ObjectFileType::RELOCATABLE);
    EXPECT_EQ(record.component, "FCC");
    EXPECT_EQ(record.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(record.status, ConfigurationItemStatus::CONTROLLED);
}

/**
 * @brief Test OFPUtils generates correct file IDs
 */
TEST_F(ObjectFilePackageGeneratorTest, OFPUtilsGeneratesCorrectFileIds) {
    auto obj_id = OFPUtils::generateFileId(1, ObjectFileType::RELOCATABLE);
    EXPECT_EQ(obj_id, "OBJ-0001");

    auto lib_id = OFPUtils::generateFileId(5, ObjectFileType::STATIC_LIBRARY);
    EXPECT_EQ(lib_id, "LIB-0005");

    auto exe_id = OFPUtils::generateFileId(10, ObjectFileType::EXECUTABLE);
    EXPECT_EQ(exe_id, "EXE-0010");
}

/**
 * @brief Test OFPUtils generates correct load IDs
 */
TEST_F(ObjectFilePackageGeneratorTest, OFPUtilsGeneratesCorrectLoadIds) {
    auto load_id = OFPUtils::generateLoadId("PN-FCC-001", "1.0.0");
    EXPECT_EQ(load_id, "LOAD-PN-FCC-001-1.0.0");
}

/**
 * @brief Test OFPUtils infers components correctly
 */
TEST_F(ObjectFilePackageGeneratorTest, OFPUtilsInfersComponentCorrectly) {
    EXPECT_EQ(OFPUtils::inferComponent("src/flight_control/fcc.o"), "FCC");
    EXPECT_EQ(OFPUtils::inferComponent("src/autopilot/mode.o"), "AFDS");
    EXPECT_EQ(OFPUtils::inferComponent("src/sensor_fusion/gps.o"), "SIF");
    EXPECT_EQ(OFPUtils::inferComponent("src/envelope_protection/fep.o"), "FEP");
    EXPECT_EQ(OFPUtils::inferComponent("src/stall_protection/sps.o"), "SPS");
}

/**
 * @brief Test memory usage calculation
 */
TEST_F(ObjectFilePackageGeneratorTest, CalculateMemoryUsage) {
    std::vector<ObjectFileRecord> files;

    auto record1 = createTestObjectFile("OBJ-0001", "fcc.o",
                                        ObjectFileType::RELOCATABLE,
                                        DesignAssuranceLevel::A, "FCC");
    record1.text_section_size = 2048;
    record1.data_section_size = 512;
    record1.bss_section_size = 256;
    files.push_back(record1);

    auto record2 = createTestObjectFile("OBJ-0002", "fep.o",
                                        ObjectFileType::RELOCATABLE,
                                        DesignAssuranceLevel::A, "FEP");
    record2.text_section_size = 1024;
    record2.data_section_size = 256;
    record2.bss_section_size = 128;
    files.push_back(record2);

    auto usage = OFPUtils::calculateMemoryUsage(files);

    EXPECT_EQ(usage["text"], 3072);
    EXPECT_EQ(usage["data"], 768);
    EXPECT_EQ(usage["bss"], 384);
}

/**
 * @brief Test string conversion functions
 */
TEST_F(ObjectFilePackageGeneratorTest, StringConversionFunctions) {
    EXPECT_EQ(ObjectFileTypeToString(ObjectFileType::RELOCATABLE), "RELOCATABLE");
    EXPECT_EQ(ObjectFileTypeToString(ObjectFileType::EXECUTABLE), "EXECUTABLE");
    EXPECT_EQ(ObjectFileTypeToString(ObjectFileType::STATIC_LIBRARY), "STATIC_LIBRARY");

    EXPECT_EQ(StringToObjectFileType("RELOCATABLE"), ObjectFileType::RELOCATABLE);
    EXPECT_EQ(StringToObjectFileType("EXECUTABLE"), ObjectFileType::EXECUTABLE);

    EXPECT_EQ(OFPExportFormatToString(OFPExportFormat::HTML), "HTML");
    EXPECT_EQ(OFPExportFormatToString(OFPExportFormat::JSON), "JSON");
}
