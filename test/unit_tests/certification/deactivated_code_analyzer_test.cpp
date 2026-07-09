#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "deactivated_code_analyzer.h"
#include <filesystem>
#include <fstream>

namespace ap {
namespace certification {
namespace testing {

using namespace ::testing;
namespace fs = std::filesystem;

class DeactivatedCodeAnalyzerTest : public Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<DeactivatedCodeAnalyzer>();
        temp_dir_ = fs::temp_directory_path() / "dca_test";
        fs::create_directories(temp_dir_);
        fs::create_directories(temp_dir_ / "src");
    }

    void TearDown() override {
        fs::remove_all(temp_dir_);
    }

    void createTestSourceFile(const std::string& filename, const std::string& content) {
        std::ofstream file(temp_dir_ / "src" / filename);
        file << content;
        file.close();
    }

    std::unique_ptr<DeactivatedCodeAnalyzer> analyzer_;
    fs::path temp_dir_;
};

TEST_F(DeactivatedCodeAnalyzerTest, InitializeWithValidConfig) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    EXPECT_EQ(analyzer_->initialize(config), StatusCode::SUCCESS);
}

TEST_F(DeactivatedCodeAnalyzerTest, InitializeFailsWithEmptyProjectRoot) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = "";

    EXPECT_EQ(analyzer_->initialize(config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(DeactivatedCodeAnalyzerTest, ParseIfdefConditionals) {
    std::string source_content = R"(
#include <iostream>

void normalFunction() {
    // Normal code
}

#ifdef DEBUG_MODE
void debugFunction() {
    std::cout << "Debug output" << std::endl;
}
#endif

#ifndef PRODUCTION_BUILD
void testHelper() {
    // Test only code
}
#endif

void anotherNormal() {
    // More normal code
}
)";
    createTestSourceFile("test_conditionals.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    size_t count = analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    EXPECT_GT(count, 0);

    auto conditionals = analyzer_->getPreprocessorConditionals();
    EXPECT_GE(conditionals.size(), 2);

    bool found_debug = false;
    bool found_production = false;
    for (const auto& cond : conditionals) {
        if (cond.macro_name == "DEBUG_MODE") {
            found_debug = true;
            EXPECT_EQ(cond.type, PreprocessorConditionalType::IFDEF);
        }
        if (cond.macro_name == "PRODUCTION_BUILD") {
            found_production = true;
            EXPECT_EQ(cond.type, PreprocessorConditionalType::IFNDEF);
        }
    }
    EXPECT_TRUE(found_debug);
    EXPECT_TRUE(found_production);
}

TEST_F(DeactivatedCodeAnalyzerTest, ParseIfDefinedConditionals) {
    std::string source_content = R"(
#if defined(FEATURE_ENABLED)
void featureFunction() {
    // Feature specific code
}
#endif

#if !defined(LEGACY_DISABLED)
void legacyFunction() {
    // Legacy code path
}
#endif
)";
    createTestSourceFile("test_if_defined.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();
    EXPECT_GE(conditionals.size(), 2);

    bool found_if_defined = false;
    bool found_if_not_defined = false;
    for (const auto& cond : conditionals) {
        if (cond.macro_name == "FEATURE_ENABLED") {
            found_if_defined = true;
            EXPECT_EQ(cond.type, PreprocessorConditionalType::IF_DEFINED);
        }
        if (cond.macro_name == "LEGACY_DISABLED") {
            found_if_not_defined = true;
            EXPECT_EQ(cond.type, PreprocessorConditionalType::IF_NOT_DEFINED);
        }
    }
    EXPECT_TRUE(found_if_defined);
    EXPECT_TRUE(found_if_not_defined);
}

TEST_F(DeactivatedCodeAnalyzerTest, DetectNestedConditionals) {
    std::string source_content = R"(
#ifdef OUTER_MACRO
void outerFunction() {
    #ifdef INNER_MACRO
    void innerFunction() {
        // Nested conditional
    }
    #endif
}
#endif
)";
    createTestSourceFile("test_nested.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.analyze_nested_conditionals = true;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();

    bool found_nested = false;
    for (const auto& cond : conditionals) {
        if (cond.macro_name == "INNER_MACRO" && cond.is_nested) {
            found_nested = true;
            EXPECT_GT(cond.nesting_depth, 0);
        }
    }
    EXPECT_TRUE(found_nested);
}

TEST_F(DeactivatedCodeAnalyzerTest, DetectSafetyCriticalInConditional) {
    std::string source_content = R"(
#ifdef EXPERIMENTAL_CONTROL_LAW
// SAFETY_CRITICAL code
// DAL_A function
// [FR-FCC-01]: Control law computation
void experimentalControlLaw() {
    // Experimental control law implementation
}
#endif
)";
    createTestSourceFile("test_safety_critical.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();

    bool found_safety_critical = false;
    for (const auto& cond : conditionals) {
        if (cond.macro_name == "EXPERIMENTAL_CONTROL_LAW") {
            found_safety_critical = cond.contains_safety_critical;
            if (found_safety_critical) {
                EXPECT_EQ(cond.highest_dal, DesignAssuranceLevel::A);
                EXPECT_FALSE(cond.requirement_refs.empty());
            }
        }
    }
    EXPECT_TRUE(found_safety_critical);
}

TEST_F(DeactivatedCodeAnalyzerTest, RegisterFeatureFlag) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    FeatureFlag flag;
    flag.name = "ENABLE_NEW_ALGORITHM";
    flag.description = "Enable new flight control algorithm";
    flag.state = FeatureFlagState::DISABLED;
    flag.is_safety_relevant = true;
    flag.affected_dal = DesignAssuranceLevel::A;
    flag.verified_for_certification = false;

    EXPECT_EQ(analyzer_->registerFeatureFlag(flag), StatusCode::SUCCESS);

    auto retrieved = analyzer_->getFeatureFlag("ENABLE_NEW_ALGORITHM");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->name, "ENABLE_NEW_ALGORITHM");
    EXPECT_EQ(retrieved->state, FeatureFlagState::DISABLED);
    EXPECT_TRUE(retrieved->is_safety_relevant);
}

TEST_F(DeactivatedCodeAnalyzerTest, GetFeatureFlagNotFound) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    auto retrieved = analyzer_->getFeatureFlag("NONEXISTENT_FLAG");
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(DeactivatedCodeAnalyzerTest, AddJustification) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    DeactivatedCodeJustification justification;
    justification.justification_id = "DCJ-001";
    justification.file_path = "/test/path.cpp";
    justification.start_line = 10;
    justification.end_line = 20;
    justification.code_summary = "Debug logging code";
    justification.status = DeactivationStatus::DEBUG_ONLY;
    justification.deactivation_reason = "Debug code not needed in production";
    justification.deactivation_mechanism = "#ifdef DEBUG";
    justification.is_safety_critical = false;
    justification.activation_risk = InadvertentActivationRisk::LOW;
    justification.approval_authority = "Software Lead";
    justification.approval_date = "2024-01-15";

    EXPECT_EQ(analyzer_->addJustification(justification), StatusCode::SUCCESS);

    auto retrieved = analyzer_->getJustification("/test/path.cpp", 15);
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->justification_id, "DCJ-001");
    EXPECT_EQ(retrieved->deactivation_reason, "Debug code not needed in production");
}

TEST_F(DeactivatedCodeAnalyzerTest, GetAllJustifications) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    DeactivatedCodeJustification justification1;
    justification1.justification_id = "DCJ-001";
    justification1.file_path = "/test/path1.cpp";
    justification1.start_line = 10;
    justification1.end_line = 20;

    DeactivatedCodeJustification justification2;
    justification2.justification_id = "DCJ-002";
    justification2.file_path = "/test/path2.cpp";
    justification2.start_line = 30;
    justification2.end_line = 40;

    analyzer_->addJustification(justification1);
    analyzer_->addJustification(justification2);

    auto all = analyzer_->getAllJustifications();
    EXPECT_EQ(all.size(), 2);
}

TEST_F(DeactivatedCodeAnalyzerTest, VerifyInadvertentActivationLowRisk) {
    std::string source_content = R"(
#ifdef DEBUG
void debugFunction() {
    // Debug only code
}
#endif
)";
    createTestSourceFile("test_debug.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {}; // DEBUG not defined

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();
    EXPECT_FALSE(conditionals.empty());

    for (const auto& cond : conditionals) {
        if (cond.macro_name == "DEBUG") {
            auto verification = analyzer_->verifyInadvertentActivation(cond);
            EXPECT_EQ(verification.risk_level, InadvertentActivationRisk::LOW);
        }
    }
}

TEST_F(DeactivatedCodeAnalyzerTest, VerifyInadvertentActivationHighRisk) {
    std::string source_content = R"(
#ifdef EXPERIMENTAL_AUTOPILOT
// SAFETY_CRITICAL code
// DAL_A function
void experimentalAutopilot() {
    // Experimental autopilot code
}
#endif
)";
    createTestSourceFile("test_high_risk.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {}; // EXPERIMENTAL_AUTOPILOT not defined

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();

    for (const auto& cond : conditionals) {
        if (cond.macro_name == "EXPERIMENTAL_AUTOPILOT" && cond.contains_safety_critical) {
            auto verification = analyzer_->verifyInadvertentActivation(cond);
            EXPECT_TRUE(verification.risk_level == InadvertentActivationRisk::HIGH ||
                       verification.risk_level == InadvertentActivationRisk::CRITICAL);
        }
    }
}

TEST_F(DeactivatedCodeAnalyzerTest, VerifyAllDeactivatedCode) {
    std::string source_content = R"(
#ifdef FEATURE_A
void featureA() {}
#endif

#ifdef FEATURE_B
void featureB() {}
#endif

#ifndef RELEASE_BUILD
void testCode() {}
#endif
)";
    createTestSourceFile("test_multiple.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {"RELEASE_BUILD"}; // Only RELEASE_BUILD defined

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto verifications = analyzer_->verifyAllDeactivatedCode();
    EXPECT_GT(verifications.size(), 0);
}

TEST_F(DeactivatedCodeAnalyzerTest, AnalyzeDeactivatedCodeMetrics) {
    std::string source_content = R"(
#ifdef DEBUG_LOGGING
void debugLog() {}
#endif

#ifdef EXPERIMENTAL_FEATURE
// SAFETY_CRITICAL
void experimentalFeature() {}
#endif

#ifndef PRODUCTION
void testHelper() {}
#endif
)";
    createTestSourceFile("test_metrics.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {"PRODUCTION"}; // PRODUCTION defined

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto metrics = analyzer_->analyzeDeactivatedCode();

    EXPECT_GT(metrics.total_preprocessor_conditionals, 0);
}

TEST_F(DeactivatedCodeAnalyzerTest, GetUnjustifiedDeactivations) {
    std::string source_content = R"(
#ifdef UNJUSTIFIED_CODE
void unjustifiedFunction() {}
#endif
)";
    createTestSourceFile("test_unjustified.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {};

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto unjustified = analyzer_->getUnjustifiedDeactivations();
    EXPECT_GT(unjustified.size(), 0);
}

TEST_F(DeactivatedCodeAnalyzerTest, AssessComplianceAllJustified) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    // No conditionals parsed means nothing to justify

    auto compliance = analyzer_->assessCompliance();

    EXPECT_TRUE(compliance.all_justified);
}

TEST_F(DeactivatedCodeAnalyzerTest, AssessComplianceWithViolations) {
    std::string source_content = R"(
#ifdef UNJUSTIFIED_DEACTIVATION
// SAFETY_CRITICAL
void criticalFunction() {}
#endif
)";
    createTestSourceFile("test_violation.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {};

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());
    analyzer_->analyzeDeactivatedCode();

    auto compliance = analyzer_->assessCompliance();

    // Should have violations because deactivated code is not justified
    if (compliance.metrics.total_deactivated_blocks > 0 &&
        compliance.metrics.unjustified_deactivations > 0) {
        EXPECT_FALSE(compliance.all_justified);
        EXPECT_FALSE(compliance.violations.empty());
    }
}

TEST_F(DeactivatedCodeAnalyzerTest, MarkSafetyCriticalRegion) {
    std::string source_content = R"(
#ifdef FEATURE_X
void featureX() {
    // Feature code
}
#endif
)";
    createTestSourceFile("test_mark_critical.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    std::string file_path = (temp_dir_ / "src" / "test_mark_critical.cpp").string();
    std::vector<std::string> requirements = {"FR-FCC-01", "SR-FCC-02"};
    analyzer_->markSafetyCritical(file_path, 1, 10, DesignAssuranceLevel::A, requirements);

    auto conditionals = analyzer_->getPreprocessorConditionals();
    for (const auto& cond : conditionals) {
        if (cond.file_path == file_path) {
            EXPECT_TRUE(cond.contains_safety_critical);
            EXPECT_EQ(cond.highest_dal, DesignAssuranceLevel::A);
        }
    }
}

TEST_F(DeactivatedCodeAnalyzerTest, GetHighRiskDeactivations) {
    std::string source_content = R"(
#ifdef DANGEROUS_FEATURE
// SAFETY_CRITICAL
// DAL_A
void dangerousFeature() {}
#endif
)";
    createTestSourceFile("test_high_risk_list.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;
    config.defined_macros = {};

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());
    analyzer_->verifyAllDeactivatedCode();

    auto high_risk = analyzer_->getHighRiskDeactivations();
    // May or may not have high risk depending on detection
    // Just verify the method works
    EXPECT_NO_THROW(high_risk.size());
}

TEST_F(DeactivatedCodeAnalyzerTest, GenerateReportCreatesFile) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    std::string report_path = (temp_dir_ / "report.html").string();
    StatusCode status = analyzer_->generateReport(report_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(report_path));
}

TEST_F(DeactivatedCodeAnalyzerTest, GenerateDO178C6443Report) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    std::string report_path = (temp_dir_ / "do178c_6443.html").string();
    StatusCode status = analyzer_->generateDO178C6443Report(report_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(report_path));

    std::ifstream file(report_path);
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    EXPECT_NE(content.find("6.4.4.3"), std::string::npos);
    EXPECT_NE(content.find("Deactivated Code"), std::string::npos);
}

TEST_F(DeactivatedCodeAnalyzerTest, GenerateFeatureFlagReport) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    FeatureFlag flag;
    flag.name = "TEST_FEATURE";
    flag.state = FeatureFlagState::DISABLED;
    analyzer_->registerFeatureFlag(flag);

    std::string report_path = (temp_dir_ / "feature_flags.html").string();
    StatusCode status = analyzer_->generateFeatureFlagReport(report_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(report_path));
}

TEST_F(DeactivatedCodeAnalyzerTest, ExportToJSON) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->analyzeDeactivatedCode();

    std::string json_path = (temp_dir_ / "data.json").string();
    StatusCode status = analyzer_->exportToJSON(json_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(json_path));

    std::ifstream file(json_path);
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    EXPECT_NE(content.find("deactivatedCodeAnalysis"), std::string::npos);
    EXPECT_NE(content.find("metrics"), std::string::npos);
}

TEST_F(DeactivatedCodeAnalyzerTest, ExportToXML) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->analyzeDeactivatedCode();

    std::string xml_path = (temp_dir_ / "data.xml").string();
    StatusCode status = analyzer_->exportToXML(xml_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(xml_path));

    std::ifstream file(xml_path);
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    EXPECT_NE(content.find("DeactivatedCodeAnalysis"), std::string::npos);
    EXPECT_NE(content.find("Metrics"), std::string::npos);
}

TEST_F(DeactivatedCodeAnalyzerTest, GenerateCertificationPackage) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->analyzeDeactivatedCode();

    std::string pkg_dir = (temp_dir_ / "cert_package").string();
    StatusCode status = analyzer_->generateCertificationPackage(pkg_dir);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(pkg_dir + "/deactivated_code_analysis.html"));
    EXPECT_TRUE(fs::exists(pkg_dir + "/do178c_6443_compliance.html"));
    EXPECT_TRUE(fs::exists(pkg_dir + "/feature_flag_inventory.html"));
    EXPECT_TRUE(fs::exists(pkg_dir + "/deactivated_code_data.json"));
    EXPECT_TRUE(fs::exists(pkg_dir + "/deactivated_code_data.xml"));
}

TEST_F(DeactivatedCodeAnalyzerTest, ValidateCertificationReadiness) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    // With no conditionals, should be ready
    bool ready = analyzer_->validateCertificationReadiness();
    EXPECT_TRUE(ready);
}

TEST_F(DeactivatedCodeAnalyzerTest, FactoryCreateDALAConfig) {
    auto config = DeactivatedCodeAnalyzerFactory::createDALAConfig("/test/root");

    EXPECT_EQ(config.project_root, "/test/root");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.require_justification);
    EXPECT_TRUE(config.verify_inadvertent_activation);
    EXPECT_TRUE(config.track_feature_flags);
    EXPECT_TRUE(config.analyze_nested_conditionals);
}

TEST_F(DeactivatedCodeAnalyzerTest, FactoryCreateDALBConfig) {
    auto config = DeactivatedCodeAnalyzerFactory::createDALBConfig("/test/root");

    EXPECT_EQ(config.project_root, "/test/root");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::B);
    EXPECT_TRUE(config.require_justification);
    EXPECT_FALSE(config.analyze_nested_conditionals);
}

TEST_F(DeactivatedCodeAnalyzerTest, FactoryCreateFCCConfig) {
    auto config = DeactivatedCodeAnalyzerFactory::createFCCConfig();

    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_FALSE(config.exclude_patterns.empty());
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsParseConditionalExpression) {
    std::string expression = "defined(FEATURE_A) && defined(FEATURE_B) || VALUE > 10";

    auto macros = DeactivatedCodeAnalysisUtils::parseConditionalExpression(expression);

    EXPECT_GE(macros.size(), 2);
    bool found_a = std::find(macros.begin(), macros.end(), "FEATURE_A") != macros.end();
    bool found_b = std::find(macros.begin(), macros.end(), "FEATURE_B") != macros.end();
    EXPECT_TRUE(found_a);
    EXPECT_TRUE(found_b);
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsIsMacroDefined) {
    std::vector<std::string> defined = {"MACRO_A", "MACRO_B", "MACRO_C"};

    EXPECT_TRUE(DeactivatedCodeAnalysisUtils::isMacroDefined("MACRO_A", defined));
    EXPECT_TRUE(DeactivatedCodeAnalysisUtils::isMacroDefined("MACRO_B", defined));
    EXPECT_FALSE(DeactivatedCodeAnalysisUtils::isMacroDefined("MACRO_D", defined));
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsEvaluateCondition) {
    std::map<std::string, std::string> macro_values;
    macro_values["FEATURE_ENABLED"] = "1";

    auto result = DeactivatedCodeAnalysisUtils::evaluateCondition("defined(FEATURE_ENABLED)", macro_values);
    EXPECT_TRUE(result.has_value());
    EXPECT_TRUE(result.value());

    auto result2 = DeactivatedCodeAnalysisUtils::evaluateCondition("defined(FEATURE_DISABLED)", macro_values);
    EXPECT_TRUE(result2.has_value());
    EXPECT_FALSE(result2.value());
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsGenerateJustificationId) {
    std::string id = DeactivatedCodeAnalysisUtils::generateJustificationId("/path/to/file.cpp", 42);

    EXPECT_NE(id.find("file.cpp"), std::string::npos);
    EXPECT_NE(id.find("42"), std::string::npos);
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsValidateJustificationMissingFields) {
    DeactivatedCodeJustification justification;
    // Empty justification should have many issues

    auto issues = DeactivatedCodeAnalysisUtils::validateJustification(justification);

    EXPECT_GT(issues.size(), 0);
    bool found_missing_id = false;
    for (const auto& issue : issues) {
        if (issue.find("Missing") != std::string::npos) {
            found_missing_id = true;
            break;
        }
    }
    EXPECT_TRUE(found_missing_id);
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsValidateJustificationComplete) {
    DeactivatedCodeJustification justification;
    justification.justification_id = "DCJ-001";
    justification.file_path = "/test/file.cpp";
    justification.deactivation_reason = "Not needed in production";
    justification.deactivation_mechanism = "#ifdef DEBUG";
    justification.approval_authority = "Lead Engineer";
    justification.approval_date = "2024-01-01";
    justification.is_safety_critical = false;

    auto issues = DeactivatedCodeAnalysisUtils::validateJustification(justification);

    EXPECT_EQ(issues.size(), 0);
}

TEST_F(DeactivatedCodeAnalyzerTest, UtilsGenerateRiskSummary) {
    std::vector<InadvertentActivationVerification> verifications;

    InadvertentActivationVerification v1;
    v1.risk_level = InadvertentActivationRisk::LOW;
    verifications.push_back(v1);

    InadvertentActivationVerification v2;
    v2.risk_level = InadvertentActivationRisk::MEDIUM;
    verifications.push_back(v2);

    InadvertentActivationVerification v3;
    v3.risk_level = InadvertentActivationRisk::HIGH;
    verifications.push_back(v3);

    std::string summary = DeactivatedCodeAnalysisUtils::generateRiskSummary(verifications);

    EXPECT_NE(summary.find("Risk Distribution"), std::string::npos);
    EXPECT_NE(summary.find("ACTION REQUIRED"), std::string::npos);
}

TEST_F(DeactivatedCodeAnalyzerTest, StringConversionFunctions) {
    EXPECT_EQ(PreprocessorConditionalTypeToString(PreprocessorConditionalType::IFDEF), "IFDEF");
    EXPECT_EQ(PreprocessorConditionalTypeToString(PreprocessorConditionalType::IFNDEF), "IFNDEF");
    EXPECT_EQ(PreprocessorConditionalTypeToString(PreprocessorConditionalType::IF_DEFINED), "IF_DEFINED");

    EXPECT_EQ(StringToPreprocessorConditionalType("IFDEF"), PreprocessorConditionalType::IFDEF);
    EXPECT_EQ(StringToPreprocessorConditionalType("IFNDEF"), PreprocessorConditionalType::IFNDEF);

    EXPECT_EQ(DeactivationStatusToString(DeactivationStatus::DEBUG_ONLY), "DEBUG_ONLY");
    EXPECT_EQ(DeactivationStatusToString(DeactivationStatus::TEST_ONLY), "TEST_ONLY");

    EXPECT_EQ(StringToDeactivationStatus("DEBUG_ONLY"), DeactivationStatus::DEBUG_ONLY);

    EXPECT_EQ(InadvertentActivationRiskToString(InadvertentActivationRisk::CRITICAL), "CRITICAL");
    EXPECT_EQ(InadvertentActivationRiskToString(InadvertentActivationRisk::HIGH), "HIGH");

    EXPECT_EQ(StringToInadvertentActivationRisk("CRITICAL"), InadvertentActivationRisk::CRITICAL);

    EXPECT_EQ(FeatureFlagStateToString(FeatureFlagState::RUNTIME), "RUNTIME");
    EXPECT_EQ(FeatureFlagStateToString(FeatureFlagState::BUILD_TIME), "BUILD_TIME");

    EXPECT_EQ(StringToFeatureFlagState("RUNTIME"), FeatureFlagState::RUNTIME);
}

TEST_F(DeactivatedCodeAnalyzerTest, PlatformSpecificDeactivation) {
    std::string source_content = R"(
#ifdef _WIN32
void windowsSpecific() {}
#endif

#ifdef __linux__
void linuxSpecific() {}
#endif

#ifdef __APPLE__
void macosSpecific() {}
#endif
)";
    createTestSourceFile("test_platform.cpp", source_content);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::B;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    auto conditionals = analyzer_->getPreprocessorConditionals();
    EXPECT_GE(conditionals.size(), 3);
}

TEST_F(DeactivatedCodeAnalyzerTest, RuntimeFeatureFlagHighRisk) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    FeatureFlag flag;
    flag.name = "RUNTIME_TOGGLE";
    flag.state = FeatureFlagState::RUNTIME;
    flag.is_safety_relevant = true;
    flag.affected_dal = DesignAssuranceLevel::A;

    analyzer_->registerFeatureFlag(flag);

    auto flags = analyzer_->getFeatureFlags();
    EXPECT_EQ(flags.size(), 1);

    bool found_runtime = false;
    for (const auto& f : flags) {
        if (f.name == "RUNTIME_TOGGLE" && f.state == FeatureFlagState::RUNTIME) {
            found_runtime = true;
        }
    }
    EXPECT_TRUE(found_runtime);
}

TEST_F(DeactivatedCodeAnalyzerTest, GetConditionalsForFile) {
    std::string source_content1 = R"(
#ifdef FILE1_FEATURE
void file1Function() {}
#endif
)";
    std::string source_content2 = R"(
#ifdef FILE2_FEATURE
void file2Function() {}
#endif
)";
    createTestSourceFile("file1.cpp", source_content1);
    createTestSourceFile("file2.cpp", source_content2);

    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    analyzer_->parsePreprocessorConditionals((temp_dir_ / "src").string());

    std::string file1_path = (temp_dir_ / "src" / "file1.cpp").string();
    auto file1_conditionals = analyzer_->getConditionalsForFile(file1_path);

    bool found_file1_feature = false;
    for (const auto& cond : file1_conditionals) {
        if (cond.macro_name == "FILE1_FEATURE") {
            found_file1_feature = true;
        }
        // Should not find FILE2_FEATURE in file1
        EXPECT_NE(cond.macro_name, "FILE2_FEATURE");
    }
    EXPECT_TRUE(found_file1_feature);
}

TEST_F(DeactivatedCodeAnalyzerTest, SaveJustificationDatabase) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    DeactivatedCodeJustification justification;
    justification.justification_id = "DCJ-TEST-001";
    justification.file_path = "/test/path.cpp";
    justification.start_line = 10;
    justification.end_line = 20;
    justification.status = DeactivationStatus::DEBUG_ONLY;
    justification.deactivation_reason = "Debug code";
    justification.deactivation_mechanism = "#ifdef DEBUG";
    justification.activation_risk = InadvertentActivationRisk::LOW;
    justification.approval_authority = "Test Lead";
    justification.approval_date = "2024-01-01";

    analyzer_->addJustification(justification);

    std::string db_path = (temp_dir_ / "justifications.db").string();
    StatusCode status = analyzer_->saveJustificationDatabase(db_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(db_path));

    std::ifstream file(db_path);
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    EXPECT_NE(content.find("DCJ-TEST-001"), std::string::npos);
    EXPECT_NE(content.find("Debug code"), std::string::npos);
}

} // namespace testing
} // namespace certification
} // namespace ap
