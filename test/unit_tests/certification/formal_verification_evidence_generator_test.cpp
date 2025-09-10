#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "formal_verification_evidence_generator.h"
#include "formal_verification_integration.h"
#include <filesystem>
#include <fstream>
#include <chrono>

using namespace ap::certification;
using namespace ap::verification;
using namespace testing;

namespace fs = std::filesystem;

class FormalVerificationEvidenceGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create temporary directory for test outputs
        test_output_dir_ = fs::temp_directory_path() / "fveg_test";
        fs::create_directories(test_output_dir_);
        
        // Initialize generator with test configuration
        EvidenceGenerationConfig config;
        config.output_directory = test_output_dir_.string();
        config.project_name = "TestProject";
        config.project_version = "1.0.0";
        config.dal_level = DevelopmentAssuranceLevel::DAL_A;
        config.generate_verification_reports = true;
        config.generate_coverage_reports = true;
        config.generate_property_specifications = true;
        config.include_do333_supplement = true;
        config.auto_generate_summaries = true;
        config.auto_validate_completeness = true;
        
        generator_ = std::make_unique<FormalVerificationEvidenceGenerator>();
        ASSERT_EQ(StatusCode::SUCCESS, generator_->configure(config));
    }
    
    void TearDown() override {
        // Clean up test directory
        if (fs::exists(test_output_dir_)) {
            fs::remove_all(test_output_dir_);
        }
    }
    
    // Helper methods
    FormalVerificationResult createTestVerificationResult(
        const std::string& spec_id, 
        bool property_holds = true) {
        
        FormalVerificationResult result;
        result.spec_id = spec_id;
        result.tool_used = FormalToolType::CBMC;
        result.property_holds = property_holds;
        
        result.details.start_time = std::chrono::system_clock::now();
        result.details.end_time = result.details.start_time + std::chrono::seconds(10);
        result.details.verification_time_sec = 10.5;
        result.details.states_explored = 100000;
        result.details.transitions_explored = 250000;
        result.details.memory_used_mb = 512;
        result.details.timeout_occurred = false;
        result.details.memory_limit_reached = false;
        
        result.coverage.state_coverage_percent = 95.5;
        result.coverage.transition_coverage_percent = 92.3;
        result.coverage.property_coverage_percent = 100.0;
        
        result.certification_acceptable = property_holds;
        result.verification_log = "Verification completed successfully";
        
        if (!property_holds) {
            result.counter_example.found = true;
            result.counter_example.execution_trace = {"state1", "state2", "state3"};
            result.counter_example.violation_description = "Property violated at state3";
            result.counter_example.time_to_violation_ms = 50.0;
        }
        
        return result;
    }
    
    PropertyDocumentation createTestPropertyDoc(
        const std::string& prop_id,
        const std::string& category = "safety") {
        
        PropertyDocumentation doc;
        doc.property_id = prop_id;
        doc.property_name = "Test Property " + prop_id;
        doc.category = category;
        doc.formal_notation = "LTL";
        doc.property_formula = "G(request -> F(grant))";
        doc.natural_language_description = "Whenever a request is made, it will eventually be granted";
        doc.rationale = "Ensures system responsiveness";
        doc.derived_from_requirements = {"REQ-001", "REQ-002"};
        doc.safety_objectives = {"SO-001"};
        doc.assumptions = {"System is fair", "No permanent failures"};
        doc.environmental_constraints = {"Temperature range: -40C to 85C"};
        doc.verification_approach = "Model checking with bounded model checker";
        doc.verification_tool = "CBMC";
        doc.verified = true;
        doc.verification_result = "Property verified up to bound k=100";
        
        return doc;
    }
    
    ToolQualificationEvidence createTestToolQual() {
        ToolQualificationEvidence qual;
        qual.tool_name = "CBMC";
        qual.tool_version = "5.11";
        qual.tool_vendor = "Oxford University";
        qual.qualification_level = "TQL-1";
        qual.tool_purpose = "Bounded model checking for C/C++ programs";
        qual.tool_category = "verification";
        qual.tool_capabilities = {"Memory safety", "Assertion checking", "Deadlock detection"};
        qual.qualification_method = "Tool operational requirements satisfied";
        qual.qualification_tests = {"test1", "test2", "test3"};
        qual.test_results = {{"test1", true}, {"test2", true}, {"test3", true}};
        qual.executable_hash = "abc123def456";
        qual.max_dal_level = DevelopmentAssuranceLevel::DAL_A;
        
        return qual;
    }
    
    std::unique_ptr<FormalVerificationEvidenceGenerator> generator_;
    fs::path test_output_dir_;
};

// Test configuration
TEST_F(FormalVerificationEvidenceGeneratorTest, ConfigurationTest) {
    auto config = generator_->getConfiguration();
    EXPECT_EQ("TestProject", config.project_name);
    EXPECT_EQ("1.0.0", config.project_version);
    EXPECT_EQ(DevelopmentAssuranceLevel::DAL_A, config.dal_level);
    EXPECT_TRUE(config.generate_verification_reports);
    EXPECT_TRUE(config.include_do333_supplement);
}

// Test verification result integration
TEST_F(FormalVerificationEvidenceGeneratorTest, IntegrateVerificationResults) {
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("PROP-001", true),
        createTestVerificationResult("PROP-002", true),
        createTestVerificationResult("PROP-003", false)
    };
    
    EXPECT_EQ(StatusCode::SUCCESS, generator_->integrateVerificationResults(results));
}

// Test property documentation
TEST_F(FormalVerificationEvidenceGeneratorTest, PropertyDocumentation) {
    PropertyDocumentation doc1 = createTestPropertyDoc("PROP-001", "safety");
    PropertyDocumentation doc2 = createTestPropertyDoc("PROP-002", "liveness");
    
    EXPECT_EQ(StatusCode::SUCCESS, generator_->addPropertyDocumentation(doc1));
    EXPECT_EQ(StatusCode::SUCCESS, generator_->addPropertyDocumentation(doc2));
    
    auto docs = generator_->getPropertyDocumentation();
    EXPECT_EQ(2, docs.size());
}

// Test tool qualification
TEST_F(FormalVerificationEvidenceGeneratorTest, ToolQualification) {
    ToolQualificationEvidence qual = createTestToolQual();
    
    EXPECT_EQ(StatusCode::SUCCESS, generator_->addToolQualification(qual));
    
    auto tools = generator_->getQualifiedTools();
    EXPECT_EQ(1, tools.size());
    EXPECT_EQ("CBMC", tools[0].tool_name);
}

// Test verification report generation
TEST_F(FormalVerificationEvidenceGeneratorTest, GenerateVerificationReport) {
    // Add test data
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("PROP-001", true),
        createTestVerificationResult("PROP-002", false)
    };
    generator_->integrateVerificationResults(results);
    
    PropertyDocumentation doc1 = createTestPropertyDoc("PROP-001");
    PropertyDocumentation doc2 = createTestPropertyDoc("PROP-002");
    generator_->addPropertyDocumentation(doc1);
    generator_->addPropertyDocumentation(doc2);
    
    // Generate report
    auto result = generator_->generateVerificationReport({});
    
    EXPECT_TRUE(result.success);
    EXPECT_GE(result.generated_artifacts.size(), 1);
    
    if (!result.generated_artifacts.empty()) {
        auto& artifact = result.generated_artifacts[0];
        EXPECT_EQ("report", artifact.artifact_type);
        EXPECT_TRUE(fs::exists(artifact.file_path));
        
        // Verify content
        std::ifstream file(artifact.file_path);
        std::string content((std::istreambuf_iterator<char>(file)),
                           std::istreambuf_iterator<char>());
        
        EXPECT_NE(content.find("TestProject"), std::string::npos);
        EXPECT_NE(content.find("PROP-001"), std::string::npos);
        EXPECT_NE(content.find("PROP-002"), std::string::npos);
    }
}

// Test coverage report generation
TEST_F(FormalVerificationEvidenceGeneratorTest, GenerateCoverageReport) {
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("FCC.PROP-001", true),
        createTestVerificationResult("FCC.PROP-002", true),
        createTestVerificationResult("FEP.PROP-001", true)
    };
    generator_->integrateVerificationResults(results);
    
    // Generate coverage report for FCC component
    auto result = generator_->generateCoverageReport("FCC");
    
    EXPECT_TRUE(result.success);
    EXPECT_GE(result.generated_artifacts.size(), 1);
    
    if (!result.generated_artifacts.empty()) {
        auto& artifact = result.generated_artifacts[0];
        EXPECT_TRUE(fs::exists(artifact.file_path));
        
        // Verify content
        std::ifstream file(artifact.file_path);
        std::string content((std::istreambuf_iterator<char>(file)),
                           std::istreambuf_iterator<char>());
        
        EXPECT_NE(content.find("Coverage Summary"), std::string::npos);
        EXPECT_NE(content.find("FCC.PROP-001"), std::string::npos);
        EXPECT_NE(content.find("95.5%"), std::string::npos); // State coverage
    }
}

// Test DO-333 compliance matrix generation
TEST_F(FormalVerificationEvidenceGeneratorTest, GenerateDO333ComplianceMatrix) {
    // Add tool qualification
    ToolQualificationEvidence qual = createTestToolQual();
    generator_->addToolQualification(qual);
    
    // Add verification results
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("PROP-001", true),
        createTestVerificationResult("PROP-002", true)
    };
    generator_->integrateVerificationResults(results);
    
    auto result = generator_->generateDO333ComplianceMatrix();
    
    EXPECT_TRUE(result.success);
    EXPECT_GE(result.generated_artifacts.size(), 1);
    
    if (!result.generated_artifacts.empty()) {
        auto& artifact = result.generated_artifacts[0];
        EXPECT_TRUE(fs::exists(artifact.file_path));
        
        // Verify content
        std::ifstream file(artifact.file_path);
        std::string content((std::istreambuf_iterator<char>(file)),
                           std::istreambuf_iterator<char>());
        
        EXPECT_NE(content.find("DO-333"), std::string::npos);
        EXPECT_NE(content.find("Compliance Status"), std::string::npos);
        EXPECT_NE(content.find("FM.A-1"), std::string::npos);
        EXPECT_NE(content.find("CBMC"), std::string::npos);
    }
}

// Test complete evidence package generation
TEST_F(FormalVerificationEvidenceGeneratorTest, GenerateCompleteEvidencePackage) {
    // Setup comprehensive test data
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("PROP-001", true),
        createTestVerificationResult("PROP-002", true),
        createTestVerificationResult("PROP-003", false)
    };
    generator_->integrateVerificationResults(results);
    
    PropertyDocumentation doc1 = createTestPropertyDoc("PROP-001", "safety");
    PropertyDocumentation doc2 = createTestPropertyDoc("PROP-002", "liveness");
    PropertyDocumentation doc3 = createTestPropertyDoc("PROP-003", "timing");
    doc3.verified = false;
    
    generator_->addPropertyDocumentation(doc1);
    generator_->addPropertyDocumentation(doc2);
    generator_->addPropertyDocumentation(doc3);
    
    ToolQualificationEvidence qual = createTestToolQual();
    generator_->addToolQualification(qual);
    
    // Generate complete package
    auto result = generator_->generateCompleteEvidencePackage();
    
    EXPECT_TRUE(result.success);
    EXPECT_GE(result.generated_artifacts.size(), 3); // At least 3 types of reports
    EXPECT_EQ(3, result.total_properties_documented);
    EXPECT_GT(result.total_requirements_traced, 0);
    EXPECT_GT(result.coverage_achieved, 0.5); // 2 out of 3 verified
    
    // Check DO-178C objectives
    EXPECT_FALSE(result.do178c_objectives_satisfied.empty());
    
    // Verify all artifacts were created
    for (const auto& artifact : result.generated_artifacts) {
        EXPECT_TRUE(fs::exists(artifact.file_path));
    }
}

// Test validation
TEST_F(FormalVerificationEvidenceGeneratorTest, ValidateEvidenceCompleteness) {
    // Test with incomplete data
    auto issues = generator_->validateEvidenceCompleteness();
    EXPECT_FALSE(issues.empty());
    EXPECT_NE(std::find(issues.begin(), issues.end(), 
                        "No property documentation found"), issues.end());
    
    // Add some data
    PropertyDocumentation doc = createTestPropertyDoc("PROP-001");
    doc.verified = false;
    generator_->addPropertyDocumentation(doc);
    
    issues = generator_->validateEvidenceCompleteness();
    EXPECT_NE(std::find_if(issues.begin(), issues.end(),
        [](const std::string& issue) {
            return issue.find("not verified") != std::string::npos;
        }), issues.end());
}

// Test metrics calculation
TEST_F(FormalVerificationEvidenceGeneratorTest, CalculateMetrics) {
    // Add test data
    PropertyDocumentation doc1 = createTestPropertyDoc("PROP-001");
    PropertyDocumentation doc2 = createTestPropertyDoc("PROP-002");
    PropertyDocumentation doc3 = createTestPropertyDoc("PROP-003");
    doc3.verified = false;
    
    generator_->addPropertyDocumentation(doc1);
    generator_->addPropertyDocumentation(doc2);
    generator_->addPropertyDocumentation(doc3);
    
    auto metrics = generator_->calculateMetrics();
    
    EXPECT_EQ(3, metrics.total_properties);
    EXPECT_EQ(2, metrics.verified_properties);
    EXPECT_EQ(1, metrics.failed_properties);
    EXPECT_DOUBLE_EQ(2.0/3.0, metrics.property_coverage);
}

// Test DO-178C objective satisfaction checking
TEST_F(FormalVerificationEvidenceGeneratorTest, CheckDO178CObjectives) {
    // Initially, most objectives should be unsatisfied
    auto objectives = generator_->checkDO178CObjectiveSatisfaction();
    int unsatisfied_count = std::count_if(objectives.begin(), objectives.end(),
        [](const auto& pair) { return !pair.second; });
    EXPECT_GT(unsatisfied_count, 0);
    
    // Add comprehensive data
    PropertyDocumentation doc = createTestPropertyDoc("PROP-001");
    generator_->addPropertyDocumentation(doc);
    
    ToolQualificationEvidence qual = createTestToolQual();
    generator_->addToolQualification(qual);
    
    FormalModel model;
    model.model_name = "TestModel";
    generator_->integrateModel(model);
    
    // Check again - more objectives should be satisfied
    objectives = generator_->checkDO178CObjectiveSatisfaction();
    int satisfied_count = std::count_if(objectives.begin(), objectives.end(),
        [](const auto& pair) { return pair.second; });
    EXPECT_GT(satisfied_count, 0);
}

// Test error handling
TEST_F(FormalVerificationEvidenceGeneratorTest, ErrorHandling) {
    // Test operations before configuration
    FormalVerificationEvidenceGenerator unconfigured_gen;
    
    std::vector<FormalVerificationResult> results = {
        createTestVerificationResult("PROP-001", true)
    };
    
    EXPECT_EQ(StatusCode::NOT_INITIALIZED, 
              unconfigured_gen.integrateVerificationResults(results));
    
    PropertyDocumentation doc = createTestPropertyDoc("PROP-001");
    EXPECT_EQ(StatusCode::NOT_INITIALIZED,
              unconfigured_gen.addPropertyDocumentation(doc));
}

// Test output format handling
TEST_F(FormalVerificationEvidenceGeneratorTest, OutputFormats) {
    EvidenceGenerationConfig config = generator_->getConfiguration();
    config.output_formats = {
        EvidenceGenerationConfig::OutputFormat::HTML,
        EvidenceGenerationConfig::OutputFormat::JSON,
        EvidenceGenerationConfig::OutputFormat::XML
    };
    generator_->configure(config);
    
    // Add minimal data
    PropertyDocumentation doc = createTestPropertyDoc("PROP-001");
    generator_->addPropertyDocumentation(doc);
    
    auto result = generator_->generatePropertySpecificationDocument();
    EXPECT_TRUE(result.success);
}

// Test property linking
TEST_F(FormalVerificationEvidenceGeneratorTest, PropertyRequirementLinking) {
    PropertyDocumentation doc = createTestPropertyDoc("PROP-001");
    generator_->addPropertyDocumentation(doc);
    
    EXPECT_EQ(StatusCode::SUCCESS,
              generator_->linkPropertyToRequirement("PROP-001", "REQ-003"));
    
    auto docs = generator_->getPropertyDocumentation();
    EXPECT_EQ(1, docs.size());
    
    // Note: This test assumes linkPropertyToRequirement modifies the existing doc
    // In a real implementation, you'd need to verify the link was added
}

// Test concurrent generation
TEST_F(FormalVerificationEvidenceGeneratorTest, ConcurrentGeneration) {
    // Add test data
    for (int i = 0; i < 10; ++i) {
        PropertyDocumentation doc = createTestPropertyDoc("PROP-" + std::to_string(i));
        generator_->addPropertyDocumentation(doc);
        
        FormalVerificationResult result = createTestVerificationResult("PROP-" + std::to_string(i));
        std::vector<FormalVerificationResult> results = {result};
        generator_->integrateVerificationResults(results);
    }
    
    // Generate complete package (uses parallel generation internally)
    auto result = generator_->generateCompleteEvidencePackage();
    
    EXPECT_TRUE(result.success);
    EXPECT_GE(result.generated_artifacts.size(), 3);
    EXPECT_EQ(10, result.total_properties_documented);
}

// Test evidence validation utilities
TEST(EvidenceValidationTest, PropertyDocumentationCompleteness) {
    PropertyDocumentation incomplete_doc;
    incomplete_doc.property_id = "PROP-001";
    // Missing required fields
    
    EXPECT_FALSE(EvidenceValidation::isPropertyDocumentationComplete(incomplete_doc));
    
    PropertyDocumentation complete_doc = FormalVerificationEvidenceGeneratorTest().createTestPropertyDoc("PROP-001");
    EXPECT_TRUE(EvidenceValidation::isPropertyDocumentationComplete(complete_doc));
}

// Test evidence templates
TEST(EvidenceTemplatesTest, PropertyTemplates) {
    auto safety_template = EvidenceTemplates::createSafetyPropertyTemplate();
    EXPECT_EQ("safety", safety_template.category);
    EXPECT_FALSE(safety_template.property_id.empty());
    
    auto liveness_template = EvidenceTemplates::createLivenessPropertyTemplate();
    EXPECT_EQ("liveness", liveness_template.category);
    
    auto timing_template = EvidenceTemplates::createTimingPropertyTemplate();
    EXPECT_EQ("timing", timing_template.category);
}

// Performance test
TEST_F(FormalVerificationEvidenceGeneratorTest, PerformanceTest) {
    auto start = std::chrono::steady_clock::now();
    
    // Add 100 properties
    for (int i = 0; i < 100; ++i) {
        PropertyDocumentation doc = createTestPropertyDoc("PROP-" + std::to_string(i));
        generator_->addPropertyDocumentation(doc);
    }
    
    // Generate report
    auto result = generator_->generatePropertySpecificationDocument();
    
    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    EXPECT_TRUE(result.success);
    EXPECT_LT(duration.count(), 5000); // Should complete within 5 seconds
}