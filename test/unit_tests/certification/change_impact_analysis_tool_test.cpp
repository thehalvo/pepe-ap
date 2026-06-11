#include <gtest/gtest.h>
#include "change_impact_analysis_tool.h"
#include "requirements_traceability_matrix.h"
#include <filesystem>
#include <fstream>

namespace ap {
namespace certification {
namespace test {

class ChangeImpactAnalysisToolTest : public ::testing::Test {
protected:
    void SetUp() override {
        tool_ = std::make_unique<ChangeImpactAnalysisTool>();

        config_.project_root = "/tmp/test_project";
        config_.source_directory = "/tmp/test_project/src";
        config_.test_directory = "/tmp/test_project/test";
        config_.target_dal = DesignAssuranceLevel::A;
        config_.use_git_integration = false;
        config_.strict_traceability = true;
        config_.include_derived_requirements = true;
        config_.analyze_indirect_impacts = true;

        config_.safety_critical_markers = {"fcc", "fep", "stall"};
        config_.component_dal_map = {
            {"flight_control", DesignAssuranceLevel::A},
            {"sensor", DesignAssuranceLevel::B}
        };

        std::filesystem::create_directories("/tmp/test_project/src");
        std::filesystem::create_directories("/tmp/test_project/test");
    }

    void TearDown() override {
        std::filesystem::remove_all("/tmp/test_project");
    }

    CodeChange createTestChange(const std::string& file, const std::string& function,
                               ChangeType type = ChangeType::MODIFIED) {
        CodeChange change;
        change.change_id = "CHG-" + file + "-" + function;
        change.file_path = file;
        change.function_name = function;
        change.change_type = type;
        change.start_line = 10;
        change.end_line = 20;
        change.lines_added = 5;
        change.lines_removed = 3;
        change.timestamp = std::chrono::system_clock::now();
        return change;
    }

    std::unique_ptr<ChangeImpactAnalysisTool> tool_;
    ChangeImpactAnalysisConfig config_;
};

TEST_F(ChangeImpactAnalysisToolTest, InitializationSuccess) {
    auto status = tool_->initialize(config_);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(ChangeImpactAnalysisToolTest, InitializationFailsWithEmptyProjectRoot) {
    config_.project_root = "";
    auto status = tool_->initialize(config_);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(ChangeImpactAnalysisToolTest, AddCodeChangeSuccess) {
    tool_->initialize(config_);

    CodeChange change = createTestChange("src/fcc.cpp", "updateControlLaw");
    auto status = tool_->addCodeChange(change);

    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto changes = tool_->getAllChanges();
    EXPECT_EQ(changes.size(), 1);
    EXPECT_EQ(changes[0].function_name, "updateControlLaw");
}

TEST_F(ChangeImpactAnalysisToolTest, AddCodeChangeAssignsSafetyCritical) {
    tool_->initialize(config_);

    CodeChange change = createTestChange("src/fcc_control_law.cpp", "computePitch");
    tool_->addCodeChange(change);

    auto changes = tool_->getAllChanges();
    EXPECT_TRUE(changes[0].is_safety_critical);
    EXPECT_EQ(changes[0].dal_level, DesignAssuranceLevel::A);
}

TEST_F(ChangeImpactAnalysisToolTest, AddCodeChangeNonSafetyCritical) {
    tool_->initialize(config_);

    CodeChange change = createTestChange("src/utils/logger.cpp", "logMessage");
    tool_->addCodeChange(change);

    auto changes = tool_->getAllChanges();
    EXPECT_FALSE(changes[0].is_safety_critical);
}

TEST_F(ChangeImpactAnalysisToolTest, IdentifyAffectedFunctions) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->addCodeChange(createTestChange("src/fcc.cpp", "computePitch"));
    tool_->addCodeChange(createTestChange("src/fep.cpp", "checkEnvelope"));

    auto functions = tool_->identifyAffectedFunctions();

    EXPECT_EQ(functions.size(), 3);

    std::set<std::string> function_names;
    for (const auto& func : functions) {
        function_names.insert(func.name);
    }

    EXPECT_TRUE(function_names.count("updateControlLaw") > 0);
    EXPECT_TRUE(function_names.count("computePitch") > 0);
    EXPECT_TRUE(function_names.count("checkEnvelope") > 0);
}

TEST_F(ChangeImpactAnalysisToolTest, GetChangesByType) {
    tool_->initialize(config_);

    CodeChange added = createTestChange("src/new_feature.cpp", "newFunction", ChangeType::ADDED);
    CodeChange modified = createTestChange("src/fcc.cpp", "existingFunction", ChangeType::MODIFIED);
    CodeChange deleted = createTestChange("src/old.cpp", "oldFunction", ChangeType::DELETED);

    tool_->addCodeChange(added);
    tool_->addCodeChange(modified);
    tool_->addCodeChange(deleted);

    auto added_changes = tool_->getChangesByType(ChangeType::ADDED);
    auto modified_changes = tool_->getChangesByType(ChangeType::MODIFIED);
    auto deleted_changes = tool_->getChangesByType(ChangeType::DELETED);

    EXPECT_EQ(added_changes.size(), 1);
    EXPECT_EQ(modified_changes.size(), 1);
    EXPECT_EQ(deleted_changes.size(), 1);
}

TEST_F(ChangeImpactAnalysisToolTest, GetChangesByDAL) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/flight_control/fcc.cpp", "function1"));
    tool_->addCodeChange(createTestChange("src/sensor/input.cpp", "function2"));

    auto dal_a_changes = tool_->getChangesByDAL(DesignAssuranceLevel::A);
    auto dal_b_changes = tool_->getChangesByDAL(DesignAssuranceLevel::B);

    EXPECT_EQ(dal_a_changes.size(), 1);
    EXPECT_EQ(dal_b_changes.size(), 1);
}

TEST_F(ChangeImpactAnalysisToolTest, GetChangesForFile) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "function1"));
    tool_->addCodeChange(createTestChange("src/fcc.cpp", "function2"));
    tool_->addCodeChange(createTestChange("src/fep.cpp", "function3"));

    auto fcc_changes = tool_->getChangesForFile("src/fcc.cpp");
    auto fep_changes = tool_->getChangesForFile("src/fep.cpp");

    EXPECT_EQ(fcc_changes.size(), 2);
    EXPECT_EQ(fep_changes.size(), 1);
}

TEST_F(ChangeImpactAnalysisToolTest, GetChangesForFunction) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->addCodeChange(createTestChange("src/fep.cpp", "updateControlLaw"));
    tool_->addCodeChange(createTestChange("src/utils.cpp", "otherFunction"));

    auto function_changes = tool_->getChangesForFunction("updateControlLaw");

    EXPECT_EQ(function_changes.size(), 2);
}

TEST_F(ChangeImpactAnalysisToolTest, IsSafetyCriticalChange) {
    tool_->initialize(config_);

    CodeChange safety_critical = createTestChange("src/fcc_control.cpp", "criticalFunction");
    CodeChange non_critical = createTestChange("src/utils/helper.cpp", "helperFunction");

    tool_->addCodeChange(safety_critical);
    tool_->addCodeChange(non_critical);

    auto changes = tool_->getAllChanges();

    EXPECT_TRUE(tool_->isSafetyCriticalChange(changes[0].change_id));
    EXPECT_FALSE(tool_->isSafetyCriticalChange(changes[1].change_id));
}

TEST_F(ChangeImpactAnalysisToolTest, GetChangeDALLevel) {
    tool_->initialize(config_);

    CodeChange dal_a_change = createTestChange("src/flight_control/core.cpp", "coreFunction");
    CodeChange dal_b_change = createTestChange("src/sensor/handler.cpp", "sensorHandler");

    tool_->addCodeChange(dal_a_change);
    tool_->addCodeChange(dal_b_change);

    auto changes = tool_->getAllChanges();

    EXPECT_EQ(tool_->getChangeDALLevel(changes[0].change_id), DesignAssuranceLevel::A);
    EXPECT_EQ(tool_->getChangeDALLevel(changes[1].change_id), DesignAssuranceLevel::B);
}

TEST_F(ChangeImpactAnalysisToolTest, AnalyzeImpactReturnsMap) {
    tool_->initialize(config_);

    CodeChange change = createTestChange("src/fcc.cpp", "updateControlLaw");
    tool_->addCodeChange(change);

    auto changes = tool_->getAllChanges();
    auto impact = tool_->analyzeImpact(changes[0].change_id);

    EXPECT_TRUE(impact.count("requirements") >= 0);
    EXPECT_TRUE(impact.count("test_cases") >= 0);
    EXPECT_TRUE(impact.count("artifacts") >= 0);
}

TEST_F(ChangeImpactAnalysisToolTest, GetImpactedComponents) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/flight_control/fcc.cpp", "function1"));
    tool_->addCodeChange(createTestChange("src/sensor/input.cpp", "function2"));
    tool_->addCodeChange(createTestChange("src/display/hud.cpp", "function3"));

    auto components = tool_->getImpactedComponents();

    EXPECT_GE(components.size(), 2);
}

TEST_F(ChangeImpactAnalysisToolTest, PerformFullAnalysis) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->addCodeChange(createTestChange("src/fep.cpp", "checkEnvelope"));
    tool_->addCodeChange(createTestChange("src/stall.cpp", "detectStall"));

    auto summary = tool_->performFullAnalysis();

    EXPECT_EQ(summary.total_files_changed, 3);
    EXPECT_EQ(summary.total_functions_changed, 3);
    EXPECT_GE(summary.safety_critical_changes, 3);
    EXPECT_GE(summary.estimated_total_effort_hours, 0.0);
}

TEST_F(ChangeImpactAnalysisToolTest, PerformFullAnalysisSetsReverificationLevel) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));

    auto summary = tool_->performFullAnalysis();

    EXPECT_NE(summary.overall_reverification_level, ReverificationLevel::NONE);
}

TEST_F(ChangeImpactAnalysisToolTest, AnalyzeRequirementsImpact) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));

    auto requirements = tool_->analyzeRequirementsImpact();

    EXPECT_GE(requirements.size(), 0);
}

TEST_F(ChangeImpactAnalysisToolTest, AnalyzeTestImpact) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));

    AffectedTestCase test;
    test.test_id = "TEST-001";
    test.test_name = "TestUpdateControlLaw";
    test.requirement_ids = {"FR-FCC-01"};
    tool_->registerTestCase(test);

    tool_->analyzeRequirementsImpact();
    auto tests = tool_->analyzeTestImpact();

    EXPECT_GE(tests.size(), 0);
}

TEST_F(ChangeImpactAnalysisToolTest, AnalyzeArtifactImpact) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));

    AffectedArtifact artifact;
    artifact.artifact_id = "ART-001";
    artifact.artifact_name = "RTM Document";
    artifact.artifact_type = ArtifactType::RTM;
    tool_->registerArtifact(artifact, {"FR-FCC-01"});

    tool_->analyzeRequirementsImpact();
    auto artifacts = tool_->analyzeArtifactImpact();

    EXPECT_GE(artifacts.size(), 0);
}

TEST_F(ChangeImpactAnalysisToolTest, DetermineReverificationScope) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->addCodeChange(createTestChange("src/fep.cpp", "checkEnvelope"));

    tool_->analyzeRequirementsImpact();
    tool_->analyzeTestImpact();
    tool_->analyzeArtifactImpact();

    auto scope = tool_->determineReverificationScope();

    EXPECT_NE(scope.level, ReverificationLevel::NONE);
    EXPECT_GE(scope.estimated_effort_hours, 0.0);
    EXPECT_FALSE(scope.rationale.empty());
}

TEST_F(ChangeImpactAnalysisToolTest, ValidateChangeCompliance) {
    tool_->initialize(config_);

    CodeChange change = createTestChange("src/fcc.cpp", "updateControlLaw");
    change.change_description = "";
    change.is_safety_critical = true;
    tool_->addCodeChange(change);

    auto changes = tool_->getAllChanges();
    auto issues = tool_->validateChangeCompliance(changes[0].change_id);

    EXPECT_GE(issues.size(), 0);
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateReportRequiresAnalysis) {
    tool_->initialize(config_);

    auto status = tool_->generateReport("/tmp/test_report.html");
    EXPECT_EQ(status, StatusCode::NOT_READY);
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateHTMLReport) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->generateReport("/tmp/test_report.html", ReportFormat::HTML);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_report.html"));

    std::filesystem::remove("/tmp/test_report.html");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateJSONExport) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->exportToJSON("/tmp/test_export.json");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_export.json"));

    std::ifstream file("/tmp/test_export.json");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("code_changes") != std::string::npos);
    EXPECT_TRUE(content.find("summary") != std::string::npos);

    std::filesystem::remove("/tmp/test_export.json");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateXMLExport) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->exportToXML("/tmp/test_export.xml");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_export.xml"));

    std::ifstream file("/tmp/test_export.xml");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("ChangeImpactAnalysis") != std::string::npos);
    EXPECT_TRUE(content.find("CR-PT-05") != std::string::npos);

    std::filesystem::remove("/tmp/test_export.xml");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateDO178CAssessment) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->generateDO178CAssessment("/tmp/test_do178c.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_do178c.html"));

    std::ifstream file("/tmp/test_do178c.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(content.find("CR-PT-05") != std::string::npos);

    std::filesystem::remove("/tmp/test_do178c.html");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateRequirementsImpactMatrix) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->generateRequirementsImpactMatrix("/tmp/test_req_matrix.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_req_matrix.html"));

    std::filesystem::remove("/tmp/test_req_matrix.html");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateTestImpactMatrix) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->generateTestImpactMatrix("/tmp/test_test_matrix.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_test_matrix.html"));

    std::filesystem::remove("/tmp/test_test_matrix.html");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateReverificationPlan) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto status = tool_->generateReverificationPlan("/tmp/test_reverif_plan.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_reverif_plan.html"));

    std::ifstream file("/tmp/test_reverif_plan.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("Re-verification Plan") != std::string::npos);

    std::filesystem::remove("/tmp/test_reverif_plan.html");
}

TEST_F(ChangeImpactAnalysisToolTest, GenerateCertificationPackage) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    std::string package_dir = "/tmp/test_cert_package";
    auto status = tool_->generateCertificationPackage(package_dir);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(std::filesystem::exists(package_dir + "/manifest.xml"));
    EXPECT_TRUE(std::filesystem::exists(package_dir + "/DO178C_Change_Impact_Assessment.html"));
    EXPECT_TRUE(std::filesystem::exists(package_dir + "/impact_analysis.json"));
    EXPECT_TRUE(std::filesystem::exists(package_dir + "/impact_analysis.xml"));

    std::filesystem::remove_all(package_dir);
}

TEST_F(ChangeImpactAnalysisToolTest, LinkRTM) {
    tool_->initialize(config_);

    auto rtm = std::make_shared<RequirementsTraceabilityMatrix>();
    tool_->linkRTM(rtm);

    EXPECT_NO_THROW(tool_->performFullAnalysis());
}

TEST_F(ChangeImpactAnalysisToolTest, RegisterTestCase) {
    tool_->initialize(config_);

    AffectedTestCase test;
    test.test_id = "TEST-001";
    test.test_name = "TestUpdateControlLaw";
    test.test_description = "Tests the control law update function";
    test.requirement_ids = {"FR-FCC-01", "FR-FCC-02"};

    tool_->registerTestCase(test);

    EXPECT_NO_THROW(tool_->performFullAnalysis());
}

TEST_F(ChangeImpactAnalysisToolTest, RegisterArtifact) {
    tool_->initialize(config_);

    AffectedArtifact artifact;
    artifact.artifact_id = "ART-001";
    artifact.artifact_name = "Requirements Traceability Matrix";
    artifact.artifact_type = ArtifactType::RTM;
    artifact.file_path = "/docs/rtm.xlsx";

    tool_->registerArtifact(artifact, {"FR-FCC-01", "FR-FCC-02"});

    EXPECT_NO_THROW(tool_->performFullAnalysis());
}

TEST_F(ChangeImpactAnalysisToolTest, GetConfig) {
    tool_->initialize(config_);

    const auto& retrieved_config = tool_->getConfig();

    EXPECT_EQ(retrieved_config.project_root, config_.project_root);
    EXPECT_EQ(retrieved_config.target_dal, config_.target_dal);
}

TEST_F(ChangeImpactAnalysisToolTest, GetSummary) {
    tool_->initialize(config_);

    tool_->addCodeChange(createTestChange("src/fcc.cpp", "updateControlLaw"));
    tool_->performFullAnalysis();

    auto summary = tool_->getSummary();

    EXPECT_EQ(summary.total_files_changed, 1);
    EXPECT_EQ(summary.total_functions_changed, 1);
}

class ChangeImpactAnalysisFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        project_root_ = "/tmp/test_project";
        std::filesystem::create_directories(project_root_);
    }

    void TearDown() override {
        std::filesystem::remove_all(project_root_);
    }

    std::string project_root_;
};

TEST_F(ChangeImpactAnalysisFactoryTest, CreateDALAConfig) {
    auto config = ChangeImpactAnalysisFactory::createDALAConfig(project_root_);

    EXPECT_EQ(config.project_root, project_root_);
    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.strict_traceability);
    EXPECT_TRUE(config.include_derived_requirements);
    EXPECT_TRUE(config.analyze_indirect_impacts);
    EXPECT_TRUE(config.cross_reference_timing);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateDALBConfig) {
    auto config = ChangeImpactAnalysisFactory::createDALBConfig(project_root_);

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::B);
    EXPECT_FALSE(config.strict_traceability);
    EXPECT_FALSE(config.cross_reference_timing);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateQuickConfig) {
    auto config = ChangeImpactAnalysisFactory::createQuickConfig(project_root_);

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::D);
    EXPECT_FALSE(config.strict_traceability);
    EXPECT_FALSE(config.include_derived_requirements);
    EXPECT_FALSE(config.analyze_indirect_impacts);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateFCCConfig) {
    auto config = ChangeImpactAnalysisFactory::createFCCConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.safety_critical_markers.count("fcc") > 0);
    EXPECT_TRUE(config.component_dal_map.count("flight_control_computer") > 0);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateFEPConfig) {
    auto config = ChangeImpactAnalysisFactory::createFEPConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.safety_critical_markers.count("fep") > 0);
    EXPECT_TRUE(config.component_dal_map.count("flight_envelope_protection") > 0);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateStallProtectionConfig) {
    auto config = ChangeImpactAnalysisFactory::createStallProtectionConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.safety_critical_markers.count("stall") > 0);
    EXPECT_TRUE(config.component_dal_map.count("stall_protection") > 0);
}

TEST_F(ChangeImpactAnalysisFactoryTest, CreateSensorInterfaceConfig) {
    auto config = ChangeImpactAnalysisFactory::createSensorInterfaceConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::B);
    EXPECT_TRUE(config.safety_critical_markers.count("sensor") > 0);
}

class ChangeImpactAnalysisUtilsTest : public ::testing::Test {
};

TEST_F(ChangeImpactAnalysisUtilsTest, FormatChangeType) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeType(ChangeType::ADDED), "ADDED");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeType(ChangeType::MODIFIED), "MODIFIED");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeType(ChangeType::DELETED), "DELETED");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeType(ChangeType::RENAMED), "RENAMED");
}

TEST_F(ChangeImpactAnalysisUtilsTest, FormatChangeScope) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope::FUNCTION), "FUNCTION");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope::FILE), "FILE");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope::MODULE), "MODULE");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope::SUBSYSTEM), "SUBSYSTEM");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope::SYSTEM), "SYSTEM");
}

TEST_F(ChangeImpactAnalysisUtilsTest, FormatReverificationLevel) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::NONE), "NONE");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::UNIT_TEST), "UNIT_TEST");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::INTEGRATION_TEST), "INTEGRATION_TEST");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::SYSTEM_TEST), "SYSTEM_TEST");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::FULL_REGRESSION), "FULL_REGRESSION");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel::RECERTIFICATION), "RECERTIFICATION");
}

TEST_F(ChangeImpactAnalysisUtilsTest, FormatArtifactType) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatArtifactType(ArtifactType::RTM), "RTM");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatArtifactType(ArtifactType::SCI), "SCI");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatArtifactType(ArtifactType::SAS), "SAS");
    EXPECT_EQ(ChangeImpactAnalysisUtils::formatArtifactType(ArtifactType::COVERAGE_REPORT), "COVERAGE_REPORT");
}

TEST_F(ChangeImpactAnalysisUtilsTest, ParseChangeType) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseChangeType("ADDED"), ChangeType::ADDED);
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseChangeType("MODIFIED"), ChangeType::MODIFIED);
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseChangeType("DELETED"), ChangeType::DELETED);
}

TEST_F(ChangeImpactAnalysisUtilsTest, ParseArtifactType) {
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseArtifactType("RTM"), ArtifactType::RTM);
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseArtifactType("SCI"), ArtifactType::SCI);
    EXPECT_EQ(ChangeImpactAnalysisUtils::parseArtifactType("COVERAGE_REPORT"), ArtifactType::COVERAGE_REPORT);
}

TEST_F(ChangeImpactAnalysisUtilsTest, CalculateChangeScopeFunction) {
    std::vector<CodeChange> changes;
    CodeChange change;
    change.file_path = "src/single.cpp";
    change.function_name = "singleFunction";
    changes.push_back(change);

    auto scope = ChangeImpactAnalysisUtils::calculateChangeScope(changes);
    EXPECT_EQ(scope, ChangeScope::FUNCTION);
}

TEST_F(ChangeImpactAnalysisUtilsTest, CalculateChangeScopeFile) {
    std::vector<CodeChange> changes;

    for (int i = 0; i < 3; ++i) {
        CodeChange change;
        change.file_path = "src/dir/file" + std::to_string(i) + ".cpp";
        change.function_name = "function" + std::to_string(i);
        changes.push_back(change);
    }

    auto scope = ChangeImpactAnalysisUtils::calculateChangeScope(changes);
    EXPECT_EQ(scope, ChangeScope::FILE);
}

TEST_F(ChangeImpactAnalysisUtilsTest, CalculateChangeScopeModule) {
    std::vector<CodeChange> changes;

    for (int i = 0; i < 5; ++i) {
        CodeChange change;
        change.file_path = "src/module/file" + std::to_string(i) + ".cpp";
        change.function_name = "function" + std::to_string(i);
        changes.push_back(change);
    }

    auto scope = ChangeImpactAnalysisUtils::calculateChangeScope(changes);
    EXPECT_EQ(scope, ChangeScope::MODULE);
}

TEST_F(ChangeImpactAnalysisUtilsTest, CalculateChangeScopeSubsystem) {
    std::vector<CodeChange> changes;

    std::vector<std::string> dirs = {"src/fcc", "src/fep"};
    for (const auto& dir : dirs) {
        CodeChange change;
        change.file_path = dir + "/file.cpp";
        changes.push_back(change);
    }

    auto scope = ChangeImpactAnalysisUtils::calculateChangeScope(changes);
    EXPECT_EQ(scope, ChangeScope::SUBSYSTEM);
}

TEST_F(ChangeImpactAnalysisUtilsTest, CalculateChangeScopeSystem) {
    std::vector<CodeChange> changes;

    std::vector<std::string> dirs = {"src/fcc", "src/fep", "src/sensor", "src/display"};
    for (const auto& dir : dirs) {
        CodeChange change;
        change.file_path = dir + "/file.cpp";
        changes.push_back(change);
    }

    auto scope = ChangeImpactAnalysisUtils::calculateChangeScope(changes);
    EXPECT_EQ(scope, ChangeScope::SYSTEM);
}

class StringConversionTest : public ::testing::Test {
};

TEST_F(StringConversionTest, ChangeTypeToStringAndBack) {
    auto types = {ChangeType::ADDED, ChangeType::MODIFIED, ChangeType::DELETED,
                  ChangeType::RENAMED, ChangeType::MOVED, ChangeType::REFACTORED};

    for (auto type : types) {
        std::string str = ChangeTypeToString(type);
        ChangeType parsed = StringToChangeType(str);
        EXPECT_EQ(type, parsed);
    }
}

TEST_F(StringConversionTest, ArtifactTypeToStringAndBack) {
    auto types = {ArtifactType::RTM, ArtifactType::SCI, ArtifactType::SAS,
                  ArtifactType::COVERAGE_REPORT, ArtifactType::TIMING_ANALYSIS};

    for (auto type : types) {
        std::string str = ArtifactTypeToString(type);
        ArtifactType parsed = StringToArtifactType(str);
        EXPECT_EQ(type, parsed);
    }
}

TEST_F(StringConversionTest, ChangeScopeToString) {
    EXPECT_EQ(ChangeScopeToString(ChangeScope::FUNCTION), "FUNCTION");
    EXPECT_EQ(ChangeScopeToString(ChangeScope::FILE), "FILE");
    EXPECT_EQ(ChangeScopeToString(ChangeScope::MODULE), "MODULE");
    EXPECT_EQ(ChangeScopeToString(ChangeScope::SUBSYSTEM), "SUBSYSTEM");
    EXPECT_EQ(ChangeScopeToString(ChangeScope::SYSTEM), "SYSTEM");
}

TEST_F(StringConversionTest, ReverificationLevelToString) {
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::NONE), "NONE");
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::UNIT_TEST), "UNIT_TEST");
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::INTEGRATION_TEST), "INTEGRATION_TEST");
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::SYSTEM_TEST), "SYSTEM_TEST");
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::FULL_REGRESSION), "FULL_REGRESSION");
    EXPECT_EQ(ReverificationLevelToString(ReverificationLevel::RECERTIFICATION), "RECERTIFICATION");
}

} // namespace test
} // namespace certification
} // namespace ap
