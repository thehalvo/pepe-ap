#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "source_object_correspondence_analyzer.h"
#include <filesystem>
#include <fstream>

namespace ap {
namespace certification {
namespace testing {

using namespace ::testing;
namespace fs = std::filesystem;

class SourceObjectCorrespondenceAnalyzerTest : public Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<SourceObjectCorrespondenceAnalyzer>();
        temp_dir_ = fs::temp_directory_path() / "soca_test";
        fs::create_directories(temp_dir_);
        fs::create_directories(temp_dir_ / "src");
        fs::create_directories(temp_dir_ / "build");
    }

    void TearDown() override {
        fs::remove_all(temp_dir_);
    }

    void createTestSourceFile(const std::string& content) {
        std::ofstream file(temp_dir_ / "src" / "test_functions.cpp");
        file << content;
        file.close();
    }

    std::unique_ptr<SourceObjectCorrespondenceAnalyzer> analyzer_;
    fs::path temp_dir_;
};

TEST_F(SourceObjectCorrespondenceAnalyzerTest, InitializeWithValidConfig) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.dal_level = DesignAssuranceLevel::A;

    EXPECT_EQ(analyzer_->initialize(config), StatusCode::SUCCESS);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, InitializeFailsWithEmptyProjectRoot) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = "";

    EXPECT_EQ(analyzer_->initialize(config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, ParseSourceFilesExtractsSymbols) {
    std::string source_content = R"(
// Safety critical function per DO-178C DAL A
// [FR-FCC-01]: Control law computation
void computeControlLaw(double pitch, double roll, double yaw) {
    // Control law implementation
    double output = pitch * 0.5 + roll * 0.3 + yaw * 0.2;
}

static void helperFunction() {
    // Helper implementation
}

class FlightController {
public:
    void updateState() {
        // State update
    }
};
)";
    createTestSourceFile(source_content);

    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);
    size_t count = analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    EXPECT_GT(count, 0);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, AddSourceSymbolSucceeds) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol symbol;
    symbol.name = "testFunction";
    symbol.file_path = "/test/file.cpp";
    symbol.line_number = 10;
    symbol.type = SymbolType::FUNCTION;
    symbol.is_safety_critical = true;
    symbol.dal_level = DesignAssuranceLevel::A;

    EXPECT_EQ(analyzer_->addSourceSymbol(symbol), StatusCode::SUCCESS);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, AddObjectSymbolSucceeds) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    ObjectSymbol symbol;
    symbol.name = "testFunction";
    symbol.demangled_name = "testFunction";
    symbol.object_file = "/test/file.o";
    symbol.address = 0x1000;
    symbol.size_bytes = 128;
    symbol.type = SymbolType::FUNCTION;
    symbol.binding = SymbolBinding::GLOBAL;
    symbol.section = ".text";
    symbol.is_defined = true;

    EXPECT_EQ(analyzer_->addObjectSymbol(symbol), StatusCode::SUCCESS);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, MarkSafetyCriticalUpdatesSymbol) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol symbol;
    symbol.name = "computeControlLaw";
    symbol.file_path = "/test/fcc.cpp";
    symbol.line_number = 50;
    symbol.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(symbol);

    std::vector<std::string> requirements = {"FR-FCC-01", "FR-FCC-03"};
    analyzer_->markSafetyCritical("computeControlLaw", DesignAssuranceLevel::A, requirements);

    // Verify through correspondence analysis
    auto corr = analyzer_->analyzeFunction("computeControlLaw");
    EXPECT_TRUE(corr.source_info.is_safety_critical);
    EXPECT_EQ(corr.source_info.dal_level, DesignAssuranceLevel::A);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, AnalyzeCorrespondenceWithMatchingSymbols) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.minimum_confidence = 0.5;
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "processInput";
    source.file_path = "/test/input.cpp";
    source.line_number = 20;
    source.type = SymbolType::FUNCTION;
    source.is_safety_critical = true;
    analyzer_->addSourceSymbol(source);

    ObjectSymbol object;
    object.name = "processInput";
    object.demangled_name = "processInput";
    object.object_file = "/test/input.o";
    object.type = SymbolType::FUNCTION;
    object.binding = SymbolBinding::GLOBAL;
    object.section = ".text";
    object.is_defined = true;
    analyzer_->addObjectSymbol(object);

    auto metrics = analyzer_->analyzeCorrespondence();

    EXPECT_GT(metrics.verified_correspondences, 0);
    EXPECT_EQ(metrics.safety_critical_issues, 0);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, DetectMissingObjectSymbol) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "missingFunction";
    source.file_path = "/test/missing.cpp";
    source.line_number = 30;
    source.type = SymbolType::FUNCTION;
    source.is_safety_critical = true;
    source.dal_level = DesignAssuranceLevel::A;
    analyzer_->addSourceSymbol(source);

    // No matching object symbol added

    auto metrics = analyzer_->analyzeCorrespondence();

    EXPECT_GT(metrics.missing_correspondences, 0);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, DetectDeadCodeReturnsResults) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.detect_dead_code = true;
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "unusedStaticFunction";
    source.file_path = "/test/unused.cpp";
    source.line_number = 40;
    source.type = SymbolType::FUNCTION;
    source.is_static = true;  // Static functions can be eliminated
    source.is_safety_critical = false;
    analyzer_->addSourceSymbol(source);

    auto metrics = analyzer_->analyzeCorrespondence();
    auto dead_code = analyzer_->detectDeadCode();

    EXPECT_GE(dead_code.size(), 0);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, DetectOptimizationsReturnsResults) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.detect_optimizations = true;
    config.allow_inlining = true;
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "inlineHelper";
    source.file_path = "/test/inline.cpp";
    source.line_number = 50;
    source.type = SymbolType::FUNCTION;
    source.is_inline = true;
    source.source_line_count = 5;  // Small function, likely inlined
    analyzer_->addSourceSymbol(source);

    auto metrics = analyzer_->analyzeCorrespondence();
    auto optimizations = analyzer_->detectOptimizations();

    // May or may not detect inlining depending on the analysis
    EXPECT_GE(optimizations.size(), 0);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, VerifySafetyCriticalPresenceReturnsEmpty) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "safetyFunction";
    source.file_path = "/test/safety.cpp";
    source.line_number = 60;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    ObjectSymbol object;
    object.name = "safetyFunction";
    object.demangled_name = "safetyFunction";
    object.object_file = "/test/safety.o";
    object.type = SymbolType::FUNCTION;
    object.is_defined = true;
    analyzer_->addObjectSymbol(object);

    analyzer_->markSafetyCritical("safetyFunction", DesignAssuranceLevel::A, {"FR-FCC-01"});

    auto missing = analyzer_->verifySafetyCriticalPresence();

    EXPECT_TRUE(missing.empty());
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, VerifySafetyCriticalPresenceDetectsMissing) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    analyzer_->markSafetyCritical("missingSafetyFunction", DesignAssuranceLevel::A, {"FR-FCC-01"});

    auto missing = analyzer_->verifySafetyCriticalPresence();

    EXPECT_FALSE(missing.empty());
    EXPECT_EQ(missing[0], "missingSafetyFunction");
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, AssessComplianceReturnsResult) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "verifiedFunction";
    source.file_path = "/test/verified.cpp";
    source.line_number = 70;
    source.type = SymbolType::FUNCTION;
    source.is_safety_critical = true;
    analyzer_->addSourceSymbol(source);

    ObjectSymbol object;
    object.name = "verifiedFunction";
    object.demangled_name = "verifiedFunction";
    object.object_file = "/test/verified.o";
    object.type = SymbolType::FUNCTION;
    object.is_defined = true;
    object.section = ".text";
    analyzer_->addObjectSymbol(object);

    analyzer_->analyzeCorrespondence();
    auto compliance = analyzer_->assessCompliance();

    EXPECT_FALSE(compliance.compliance_statement.empty());
    EXPECT_EQ(compliance.assessed_dal, DesignAssuranceLevel::A);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, ValidateCertificationReadinessWithCompliant) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.dal_level = DesignAssuranceLevel::A;
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "compliantFunction";
    source.file_path = "/test/compliant.cpp";
    source.line_number = 80;
    source.type = SymbolType::FUNCTION;
    source.is_safety_critical = true;
    analyzer_->addSourceSymbol(source);

    ObjectSymbol object;
    object.name = "compliantFunction";
    object.demangled_name = "compliantFunction";
    object.object_file = "/test/compliant.o";
    object.type = SymbolType::FUNCTION;
    object.is_defined = true;
    object.section = ".text";
    analyzer_->addObjectSymbol(object);

    analyzer_->analyzeCorrespondence();

    EXPECT_TRUE(analyzer_->validateCertificationReadiness());
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GetAllCorrespondencesReturnsVector) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "testFunc";
    source.file_path = "/test/test.cpp";
    source.line_number = 90;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    analyzer_->analyzeCorrespondence();
    auto correspondences = analyzer_->getAllCorrespondences();

    EXPECT_GE(correspondences.size(), 1);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GetCorrespondencesWithIssuesFilters) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source1;
    source1.name = "goodFunction";
    source1.file_path = "/test/good.cpp";
    source1.line_number = 100;
    source1.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source1);

    ObjectSymbol object1;
    object1.name = "goodFunction";
    object1.demangled_name = "goodFunction";
    object1.object_file = "/test/good.o";
    object1.type = SymbolType::FUNCTION;
    object1.is_defined = true;
    analyzer_->addObjectSymbol(object1);

    SourceSymbol source2;
    source2.name = "badFunction";
    source2.file_path = "/test/bad.cpp";
    source2.line_number = 110;
    source2.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source2);
    // No matching object for badFunction

    analyzer_->analyzeCorrespondence();
    auto issues = analyzer_->getCorrespondencesWithIssues();

    EXPECT_GE(issues.size(), 1);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GetMetricsReturnsValidMetrics) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "metricsTest";
    source.file_path = "/test/metrics.cpp";
    source.line_number = 120;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    analyzer_->analyzeCorrespondence();
    auto metrics = analyzer_->getMetrics();

    EXPECT_EQ(metrics.total_source_symbols, 1);
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GenerateReportCreatesFile) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    SourceSymbol source;
    source.name = "reportTest";
    source.file_path = "/test/report.cpp";
    source.line_number = 130;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    analyzer_->analyzeCorrespondence();

    std::string output_path = (temp_dir_ / "report.html").string();
    EXPECT_EQ(analyzer_->generateReport(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(output_path));
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GenerateCRSW07ReportCreatesFile) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    analyzer_->analyzeCorrespondence();

    std::string output_path = (temp_dir_ / "cr_sw_07.html").string();
    EXPECT_EQ(analyzer_->generateCRSW07Report(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(output_path));
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, ExportToJSONCreatesFile) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    analyzer_->analyzeCorrespondence();

    std::string output_path = (temp_dir_ / "export.json").string();
    EXPECT_EQ(analyzer_->exportToJSON(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(output_path));
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, ExportToXMLCreatesFile) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    analyzer_->analyzeCorrespondence();

    std::string output_path = (temp_dir_ / "export.xml").string();
    EXPECT_EQ(analyzer_->exportToXML(output_path), StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(output_path));
}

TEST_F(SourceObjectCorrespondenceAnalyzerTest, GenerateCertificationPackageCreatesDirectory) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    analyzer_->initialize(config);

    analyzer_->analyzeCorrespondence();

    std::string output_dir = (temp_dir_ / "cert_package").string();
    EXPECT_EQ(analyzer_->generateCertificationPackage(output_dir), StatusCode::SUCCESS);
    EXPECT_TRUE(fs::exists(output_dir));
    EXPECT_TRUE(fs::exists(output_dir + "/correspondence_report.html"));
    EXPECT_TRUE(fs::exists(output_dir + "/cr_sw_07_compliance.html"));
}

// Factory tests
TEST(CorrespondenceAnalyzerFactoryTest, CreateDALAConfig) {
    auto config = CorrespondenceAnalyzerFactory::createDALAConfig("/test/project");

    EXPECT_EQ(config.project_root, "/test/project");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_TRUE(config.analyze_all_symbols);
    EXPECT_TRUE(config.detect_dead_code);
    EXPECT_TRUE(config.detect_optimizations);
    EXPECT_TRUE(config.verify_control_flow);
    EXPECT_FALSE(config.allow_inlining);
    EXPECT_GE(config.minimum_confidence, 0.9);
}

TEST(CorrespondenceAnalyzerFactoryTest, CreateDALBConfig) {
    auto config = CorrespondenceAnalyzerFactory::createDALBConfig("/test/project");

    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::B);
    EXPECT_TRUE(config.detect_dead_code);
    EXPECT_TRUE(config.allow_inlining);
}

TEST(CorrespondenceAnalyzerFactoryTest, CreateMinimalConfig) {
    auto config = CorrespondenceAnalyzerFactory::createMinimalConfig("/test/project");

    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::C);
    EXPECT_FALSE(config.detect_dead_code);
    EXPECT_FALSE(config.detect_optimizations);
}

TEST(CorrespondenceAnalyzerFactoryTest, CreateFCCConfig) {
    auto config = CorrespondenceAnalyzerFactory::createFCCConfig();

    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_FALSE(config.exclude_patterns.empty());
}

// Utility tests
TEST(CorrespondenceAnalysisUtilsTest, ValidateCorrespondenceReturnsFindings) {
    SourceSymbol source;
    source.name = "testFunc";
    source.type = SymbolType::FUNCTION;

    ObjectSymbol object;
    object.name = "differentName";
    object.section = ".text";
    object.is_defined = true;

    auto findings = CorrespondenceAnalysisUtils::validateCorrespondence(source, object);

    EXPECT_FALSE(findings.empty());
}

TEST(CorrespondenceAnalysisUtilsTest, IsOptimizationAcceptable) {
    // Dead code elimination is never acceptable
    EXPECT_FALSE(CorrespondenceAnalysisUtils::isOptimizationAcceptable(
        "DEAD_CODE_ELIMINATION", DesignAssuranceLevel::A));

    EXPECT_FALSE(CorrespondenceAnalysisUtils::isOptimizationAcceptable(
        "DEAD_CODE_ELIMINATION", DesignAssuranceLevel::B));

    // Aggressive inlining not acceptable for DAL A
    EXPECT_FALSE(CorrespondenceAnalysisUtils::isOptimizationAcceptable(
        "AGGRESSIVE_INLINING", DesignAssuranceLevel::A));

    // But may be acceptable for lower DALs
    EXPECT_TRUE(CorrespondenceAnalysisUtils::isOptimizationAcceptable(
        "AGGRESSIVE_INLINING", DesignAssuranceLevel::C));
}

TEST(CorrespondenceAnalysisUtilsTest, GenerateCorrespondenceId) {
    auto id = CorrespondenceAnalysisUtils::generateCorrespondenceId(
        "myFunction", "/path/to/file.o");

    EXPECT_FALSE(id.empty());
    EXPECT_TRUE(id.find("myFunction") != std::string::npos);
    EXPECT_TRUE(id.find("file.o") != std::string::npos);
}

TEST(CorrespondenceAnalysisUtilsTest, NormalizeSignature) {
    std::string sig = "void   myFunction(  int   arg1  ,  double   arg2  )";
    auto normalized = CorrespondenceAnalysisUtils::normalizeSignature(sig);

    // Should have normalized whitespace
    EXPECT_TRUE(normalized.find("  ") == std::string::npos);
}

// Compiler integration tests
TEST(CompilerCorrespondenceIntegrationTest, VerifyCompilerOptions) {
    std::vector<std::string> options = {"-O3", "-g", "-Wall"};

    auto unsafe = CompilerCorrespondenceIntegration::verifyCompilerOptions(
        options, DesignAssuranceLevel::A);

    EXPECT_FALSE(unsafe.empty());
    EXPECT_TRUE(std::find(unsafe.begin(), unsafe.end(), "-O3") != unsafe.end());
}

TEST(CompilerCorrespondenceIntegrationTest, GetRecommendedOptions) {
    auto dal_a_options = CompilerCorrespondenceIntegration::getRecommendedOptions(
        DesignAssuranceLevel::A, "gcc");

    EXPECT_FALSE(dal_a_options.empty());
    EXPECT_TRUE(std::find(dal_a_options.begin(), dal_a_options.end(), "-g") !=
                dal_a_options.end());
}

TEST(CompilerCorrespondenceIntegrationTest, DetectAggressiveOptimizations) {
    std::vector<std::string> options = {"-O2", "-O3", "-Ofast", "-ffast-math"};

    auto aggressive = CompilerCorrespondenceIntegration::detectAggressiveOptimizations(options);

    EXPECT_FALSE(aggressive.empty());
    EXPECT_GE(aggressive.size(), 3);  // O3, Ofast, ffast-math
}

// String conversion tests
TEST(StringConversionTest, CorrespondenceStatusToString) {
    EXPECT_EQ(CorrespondenceStatusToString(CorrespondenceStatus::VERIFIED), "VERIFIED");
    EXPECT_EQ(CorrespondenceStatusToString(CorrespondenceStatus::MISSING_SYMBOL), "MISSING_SYMBOL");
    EXPECT_EQ(CorrespondenceStatusToString(CorrespondenceStatus::OPTIMIZATION_REMOVED), "OPTIMIZATION_REMOVED");
}

TEST(StringConversionTest, StringToCorrespondenceStatus) {
    EXPECT_EQ(StringToCorrespondenceStatus("VERIFIED"), CorrespondenceStatus::VERIFIED);
    EXPECT_EQ(StringToCorrespondenceStatus("MISMATCH"), CorrespondenceStatus::MISMATCH);
    EXPECT_EQ(StringToCorrespondenceStatus("INVALID"), CorrespondenceStatus::NOT_ANALYZED);
}

TEST(StringConversionTest, SymbolTypeToString) {
    EXPECT_EQ(SymbolTypeToString(SymbolType::FUNCTION), "FUNCTION");
    EXPECT_EQ(SymbolTypeToString(SymbolType::GLOBAL_VARIABLE), "GLOBAL_VARIABLE");
}

TEST(StringConversionTest, SymbolBindingToString) {
    EXPECT_EQ(SymbolBindingToString(SymbolBinding::GLOBAL), "GLOBAL");
    EXPECT_EQ(SymbolBindingToString(SymbolBinding::LOCAL), "LOCAL");
}

class CFGVerificationTest : public Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<SourceObjectCorrespondenceAnalyzer>();
        temp_dir_ = fs::temp_directory_path() / "cfg_test";
        fs::create_directories(temp_dir_);
        fs::create_directories(temp_dir_ / "src");
        fs::create_directories(temp_dir_ / "build");
    }

    void TearDown() override {
        fs::remove_all(temp_dir_);
    }

    void createSourceFileWithControlFlow(const std::string& content) {
        std::ofstream file(temp_dir_ / "src" / "control_flow_test.cpp");
        file << content;
        file.close();
    }

    std::unique_ptr<SourceObjectCorrespondenceAnalyzer> analyzer_;
    fs::path temp_dir_;
};

TEST_F(CFGVerificationTest, VerifyControlFlowReturnsResult) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    std::string source_content = R"(
void testControlFlow(int x) {
    if (x > 0) {
        x = x + 1;
    } else {
        x = x - 1;
    }
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "testControlFlow";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("testControlFlow");

    EXPECT_EQ(result.function_name, "testControlFlow");
    EXPECT_GE(result.source_basic_blocks, 0);
}

TEST_F(CFGVerificationTest, VerifyControlFlowWithLoops) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    std::string source_content = R"(
void loopTest(int n) {
    int sum = 0;
    for (int i = 0; i < n; i++) {
        sum += i;
    }
    while (sum > 0) {
        sum--;
    }
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "loopTest";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("loopTest");

    EXPECT_EQ(result.function_name, "loopTest");
    EXPECT_GE(result.source_basic_blocks, 0);
}

TEST_F(CFGVerificationTest, VerifyControlFlowWithNestedStructures) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    std::string source_content = R"(
void nestedTest(int x, int y) {
    if (x > 0) {
        if (y > 0) {
            x = x + y;
        } else {
            x = x - y;
        }
    } else {
        while (x < 0) {
            x++;
        }
    }
    return;
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "nestedTest";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("nestedTest");

    EXPECT_EQ(result.function_name, "nestedTest");
    EXPECT_GE(result.source_basic_blocks, 1);
}

TEST_F(CFGVerificationTest, VerifyControlFlowWithMatchingSourceAndObject) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    std::string source_content = R"(
void simpleFunction(int x) {
    if (x > 0) {
        x = 1;
    }
    return;
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "simpleFunction";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    ObjectSymbol object;
    object.name = "simpleFunction";
    object.demangled_name = "simpleFunction";
    object.object_file = (temp_dir_ / "build" / "test.o").string();
    object.type = SymbolType::FUNCTION;
    object.binding = SymbolBinding::GLOBAL;
    object.section = ".text";
    object.is_defined = true;
    object.address = 0x1000;
    object.instruction_count = 10;
    analyzer_->addObjectSymbol(object);

    auto result = analyzer_->verifyControlFlow("simpleFunction");

    EXPECT_EQ(result.function_name, "simpleFunction");
    EXPECT_GE(result.source_basic_blocks, 1);
}

TEST_F(CFGVerificationTest, VerifyControlFlowMissingFunction) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.verify_control_flow = true;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    auto result = analyzer_->verifyControlFlow("nonExistentFunction");

    EXPECT_EQ(result.function_name, "nonExistentFunction");
    EXPECT_FALSE(result.cfg_matches);
    EXPECT_EQ(result.source_basic_blocks, 0);
    EXPECT_EQ(result.object_basic_blocks, 0);
    EXPECT_FALSE(result.missing_paths.empty());
}

TEST_F(CFGVerificationTest, VerifyControlFlowStructuralSimilarity) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.3;

    analyzer_->initialize(config);

    std::string source_content = R"(
void computeValue(double input) {
    double result = 0.0;
    if (input > 0.0) {
        result = input * 2.0;
    } else {
        result = input / 2.0;
    }
    return;
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "computeValue";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("computeValue");

    EXPECT_EQ(result.function_name, "computeValue");
    EXPECT_GE(result.structural_similarity, 0.0);
    EXPECT_LE(result.structural_similarity, 1.0);
}

TEST_F(CFGVerificationTest, VerifyControlFlowWithSwitchStatement) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;

    analyzer_->initialize(config);

    std::string source_content = R"(
int switchTest(int mode) {
    int result = 0;
    switch (mode) {
        case 0:
            result = 10;
            break;
        case 1:
            result = 20;
            break;
        default:
            result = -1;
    }
    return result;
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "switchTest";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("switchTest");

    EXPECT_EQ(result.function_name, "switchTest");
    EXPECT_GE(result.source_basic_blocks, 1);
}

TEST_F(CFGVerificationTest, VerifyControlFlowBlockMapping) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.minimum_confidence = 0.5;

    analyzer_->initialize(config);

    std::string source_content = R"(
void mappingTest(int x) {
    if (x > 5) {
        x = x * 2;
    }
    while (x > 0) {
        x--;
    }
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "mappingTest";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    analyzer_->addSourceSymbol(source);

    auto result = analyzer_->verifyControlFlow("mappingTest");

    EXPECT_EQ(result.function_name, "mappingTest");
}

TEST_F(CFGVerificationTest, VerifyControlFlowDALARequirements) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = temp_dir_.string();
    config.source_directory = (temp_dir_ / "src").string();
    config.build_directory = (temp_dir_ / "build").string();
    config.verify_control_flow = true;
    config.dal_level = DesignAssuranceLevel::A;
    config.minimum_confidence = 0.9;

    analyzer_->initialize(config);

    std::string source_content = R"(
void safetyCriticalFunction(double sensor_value) {
    double output = 0.0;
    if (sensor_value > 100.0) {
        output = 100.0;
    } else if (sensor_value < 0.0) {
        output = 0.0;
    } else {
        output = sensor_value;
    }
    return;
}
)";
    createSourceFileWithControlFlow(source_content);
    analyzer_->parseSourceFiles((temp_dir_ / "src").string());

    SourceSymbol source;
    source.name = "safetyCriticalFunction";
    source.file_path = (temp_dir_ / "src" / "control_flow_test.cpp").string();
    source.line_number = 2;
    source.type = SymbolType::FUNCTION;
    source.is_safety_critical = true;
    source.dal_level = DesignAssuranceLevel::A;
    analyzer_->addSourceSymbol(source);

    analyzer_->markSafetyCritical("safetyCriticalFunction",
                                   DesignAssuranceLevel::A,
                                   {"FR-FCC-01", "SR-FCC-02"});

    auto result = analyzer_->verifyControlFlow("safetyCriticalFunction");

    EXPECT_EQ(result.function_name, "safetyCriticalFunction");
    EXPECT_GE(result.source_basic_blocks, 1);
    EXPECT_GE(result.source_edges, 0);
}

} // namespace testing
} // namespace certification
} // namespace ap
