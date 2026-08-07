#include <gtest/gtest.h>
#include "qualified_wcet_tool_integration.h"
#include "formal_wcet_proof_generator.h"
#include "wcet_analysis_tools.h"
#include <filesystem>

namespace ap {
namespace test {

class QualifiedWCETToolIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        auto& tool_integration = QualifiedWCETToolIntegration::getInstance();
        tool_integration.clearResults();

        auto ait_config = QualifiedWCETToolFactory::createDefaultAiTConfig("ARM_Cortex_M7");
        auto ait_qual = QualifiedWCETToolFactory::createAiTQualificationRequirements("23.04", "QK-2023.04");
        tool_integration.configureAiT(ait_config, ait_qual);

        auto rapitime_config = QualifiedWCETToolFactory::createDefaultRapiTimeConfig("ARM_Cortex_A53");
        auto rapitime_qual = QualifiedWCETToolFactory::createRapiTimeQualificationRequirements("4.2");
        tool_integration.configureRapiTime(rapitime_config, rapitime_qual);

        auto boundt_config = QualifiedWCETToolFactory::createDefaultBoundTConfig("SPARC_LEON3");
        auto boundt_qual = QualifiedWCETToolFactory::createBoundTQualificationRequirements("4.4.3");
        tool_integration.configureBoundT(boundt_config, boundt_qual);

        auto otawa_config = QualifiedWCETToolFactory::createDefaultOTAWAConfig("arm_cortex_m4");
        auto otawa_qual = QualifiedWCETToolFactory::createOTAWAQualificationRequirements("2.0", "");
        tool_integration.configureOTAWA(otawa_config, otawa_qual);
    }

    void TearDown() override {
        std::filesystem::remove_all("/tmp/wcet_test_qualified");
    }

    FormalWCETProofGenerator::FormalCFGModel createSimpleCFGModel(
        const std::string& function_name) {

        FormalWCETProofGenerator::FormalCFGModel cfg;
        cfg.function_name = function_name;

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock entry;
        entry.id = "entry";
        entry.wcet_ns = 1000.0;
        entry.bcet_ns = 500.0;
        entry.successors = {"body"};
        entry.is_entry = true;
        entry.is_exit = false;
        cfg.blocks["entry"] = entry;
        cfg.entry_block = "entry";

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock body;
        body.id = "body";
        body.wcet_ns = 5000.0;
        body.bcet_ns = 2500.0;
        body.successors = {"exit"};
        body.is_entry = false;
        body.is_exit = false;
        cfg.blocks["body"] = body;

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock exit;
        exit.id = "exit";
        exit.wcet_ns = 500.0;
        exit.bcet_ns = 250.0;
        exit.successors = {};
        exit.is_entry = false;
        exit.is_exit = true;
        cfg.blocks["exit"] = exit;
        cfg.exit_blocks.insert("exit");

        cfg.edges["e0"] = {"entry", "body"};
        cfg.edges["e1"] = {"body", "exit"};

        return cfg;
    }

    FormalWCETProofGenerator::FormalCFGModel createLoopCFGModel(
        const std::string& function_name,
        int loop_bound) {

        FormalWCETProofGenerator::FormalCFGModel cfg;
        cfg.function_name = function_name;

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock entry;
        entry.id = "entry";
        entry.wcet_ns = 1000.0;
        entry.is_entry = true;
        entry.successors = {"loop_header"};
        cfg.blocks["entry"] = entry;
        cfg.entry_block = "entry";

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock loop_header;
        loop_header.id = "loop_header";
        loop_header.wcet_ns = 500.0;
        loop_header.successors = {"loop_body", "exit"};
        loop_header.loop_bound = loop_bound;
        cfg.blocks["loop_header"] = loop_header;
        cfg.loop_bounds["loop_header"] = loop_bound;

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock loop_body;
        loop_body.id = "loop_body";
        loop_body.wcet_ns = 2000.0;
        loop_body.successors = {"loop_header"};
        cfg.blocks["loop_body"] = loop_body;

        FormalWCETProofGenerator::FormalCFGModel::BasicBlock exit;
        exit.id = "exit";
        exit.wcet_ns = 500.0;
        exit.is_exit = true;
        cfg.blocks["exit"] = exit;
        cfg.exit_blocks.insert("exit");

        return cfg;
    }
};

TEST_F(QualifiedWCETToolIntegrationTest, InitializationTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();
    auto configured_tools = tool_integration.getConfiguredTools();

    EXPECT_FALSE(configured_tools.empty());
    EXPECT_TRUE(std::find(configured_tools.begin(), configured_tools.end(), "aiT") != configured_tools.end());
}

TEST_F(QualifiedWCETToolIntegrationTest, VerifyAiTQualificationTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    EXPECT_TRUE(tool_integration.verifyToolQualification("aiT"));

    auto evidence = tool_integration.getToolQualificationEvidence("aiT");
    EXPECT_TRUE(evidence.has_value());
    EXPECT_EQ(evidence->tool_name, "aiT (AbsInt)");
    EXPECT_EQ(evidence->tql, DO330ToolQualificationLevel::TQL_1);
    EXPECT_TRUE(evidence->qualification_valid);
}

TEST_F(QualifiedWCETToolIntegrationTest, VerifyRapiTimeQualificationTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    EXPECT_TRUE(tool_integration.verifyToolQualification("RapiTime"));

    auto evidence = tool_integration.getToolQualificationEvidence("RapiTime");
    EXPECT_TRUE(evidence.has_value());
    EXPECT_EQ(evidence->tql, DO330ToolQualificationLevel::TQL_5);
}

TEST_F(QualifiedWCETToolIntegrationTest, VerifyOTAWANotQualifiedTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    EXPECT_FALSE(tool_integration.verifyToolQualification("OTAWA"));

    auto evidence = tool_integration.getToolQualificationEvidence("OTAWA");
    EXPECT_TRUE(evidence.has_value());
    EXPECT_EQ(evidence->tql, DO330ToolQualificationLevel::NOT_QUALIFIED);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateAiTAnnotationsTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createLoopCFGModel("test_function", 10);
    std::map<std::string, int> loop_bounds = {{"loop_header", 10}};

    auto annotations = tool_integration.generateAiTAnnotations("test_function", cfg_model, loop_bounds);

    EXPECT_EQ(annotations.function_name, "test_function");
    EXPECT_FALSE(annotations.generated_ais_content.empty());

    EXPECT_NE(annotations.generated_ais_content.find("routine"), std::string::npos);
    EXPECT_NE(annotations.generated_ais_content.find("loop"), std::string::npos);
    EXPECT_NE(annotations.generated_ais_content.find("max 10"), std::string::npos);
    EXPECT_NE(annotations.generated_ais_content.find("area"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateRapiTimeProjectTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::vector<std::string> functions = {"func1", "func2"};
    std::map<std::string, double> bounds = {{"func1", 10000.0}, {"func2", 20000.0}};

    auto project = tool_integration.generateRapiTimeProject("TestProject", functions, bounds);

    EXPECT_EQ(project.project_name, "TestProject");
    EXPECT_EQ(project.entry_functions.size(), 2);
    EXPECT_DOUBLE_EQ(project.confidence_level, 0.999);
    EXPECT_EQ(project.minimum_test_runs, 100);

    EXPECT_FALSE(project.generated_rvs_content.empty());
    EXPECT_NE(project.generated_rvs_content.find("RapiTimeProject"), std::string::npos);
    EXPECT_NE(project.generated_rvs_content.find("HybridAnalysis"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateBoundTAssertionsTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createLoopCFGModel("control_law", 50);

    auto assertions = tool_integration.generateBoundTAssertions("control_law", cfg_model);

    EXPECT_EQ(assertions.function_name, "control_law");
    EXPECT_EQ(assertions.loop_max_iterations["loop_header"], 50);
    EXPECT_FALSE(assertions.generated_assert_content.empty());

    EXPECT_NE(assertions.generated_assert_content.find("entry control_law"), std::string::npos);
    EXPECT_NE(assertions.generated_assert_content.find("repeats at most 50"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateOTAWAFlowFactsTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createLoopCFGModel("sensor_fusion", 20);

    auto flow_facts = tool_integration.generateOTAWAFlowFacts("sensor_fusion", cfg_model);

    EXPECT_EQ(flow_facts.function_name, "sensor_fusion");
    EXPECT_EQ(flow_facts.loop_bounds["loop_header"], 20);
    EXPECT_FALSE(flow_facts.generated_ffx_content.empty());

    EXPECT_NE(flow_facts.generated_ffx_content.find("flowfacts"), std::string::npos);
    EXPECT_NE(flow_facts.generated_ffx_content.find("iteration max=\"20\""), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, RunAiTAnalysisTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createSimpleCFGModel("test_func");
    std::map<std::string, int> bounds;
    auto annotations = tool_integration.generateAiTAnnotations("test_func", cfg_model, bounds);

    auto result = tool_integration.runAiTAnalysis("test_func", "/path/to/binary", annotations);

    EXPECT_EQ(result.function_name, "test_func");
    EXPECT_EQ(result.qualified_tool_name, "aiT (AbsInt)");
    EXPECT_EQ(result.qualification_level, DO330ToolQualificationLevel::TQL_1);
    EXPECT_FALSE(result.analysis_successful);
    EXPECT_DOUBLE_EQ(result.wcet_time_ns, 0.0);
    EXPECT_FALSE(result.assumptions.empty());
    EXPECT_TRUE(result.certified_requirements.empty());
}

TEST_F(QualifiedWCETToolIntegrationTest, RunRapiTimeAnalysisTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto project = tool_integration.generateRapiTimeProject(
        "fcc_project", {"FlightControlComputer_executeCycle"}, {});

    auto result = tool_integration.runRapiTimeAnalysis(
        "FlightControlComputer_executeCycle", "/path/to/binary", project);

    EXPECT_EQ(result.function_name, "FlightControlComputer_executeCycle");
    EXPECT_EQ(result.qualified_tool_name, "RapiTime (Rapita Systems)");
    EXPECT_EQ(result.qualification_level, DO330ToolQualificationLevel::TQL_5);
    EXPECT_FALSE(result.analysis_successful);
}

TEST_F(QualifiedWCETToolIntegrationTest, RunMultiToolVerificationTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::vector<WCETToolIntegration::WCETTool> tools = {
        WCETToolIntegration::WCETTool::ABSINT_AIT,
        WCETToolIntegration::WCETTool::RAPITA_RAPIDTIME
    };

    auto result = tool_integration.runMultiToolVerification(
        "test_function", "/path/to/binary", tools);

    EXPECT_EQ(result.function_name, "test_function");
    EXPECT_EQ(result.tool_results.size(), 2);
    EXPECT_DOUBLE_EQ(result.maximum_wcet_ns, 0.0);
    EXPECT_DOUBLE_EQ(result.minimum_wcet_ns, 0.0);
    EXPECT_LE(result.minimum_wcet_ns, result.maximum_wcet_ns);
    EXPECT_EQ(result.consensus_wcet_ns, 0.0);
    EXPECT_TRUE(result.recommended_wcet_bound.empty());
}

TEST_F(QualifiedWCETToolIntegrationTest, MultiToolConsistencyCheckTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::vector<WCETToolIntegration::WCETTool> tools = {
        WCETToolIntegration::WCETTool::ABSINT_AIT,
        WCETToolIntegration::WCETTool::RAPITA_RAPIDTIME,
        WCETToolIntegration::WCETTool::BOUND_T
    };

    auto result = tool_integration.runMultiToolVerification(
        "critical_function", "/path/to/binary", tools);

    EXPECT_EQ(result.tool_results.size(), 3);

    bool all_successful = false;
    for (const auto& r : result.tool_results) {
        if (!r.analysis_successful) {
            all_successful = false;
            break;
        }
    }
    EXPECT_FALSE(all_successful);

    EXPECT_FALSE(result.results_consistent);
}

TEST_F(QualifiedWCETToolIntegrationTest, IntegrateWithFormalProofTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.analysis_id = "test_analysis_001";
    qualified_result.function_name = "FlightControlComputer_executeCycle";
    qualified_result.qualified_tool_name = "aiT (AbsInt)";
    qualified_result.qualification_level = DO330ToolQualificationLevel::TQL_1;
    qualified_result.wcet_time_ns = 15000000.0;
    qualified_result.analysis_successful = true;
    qualified_result.bounds_proven_safe = true;

    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "FlightControlComputer_executeCycle";
    timing_bound.wcet_bound_ns = 20000000.0;
    timing_bound.bcet_bound_ns = 5000000.0;

    auto proof = tool_integration.integrateWithFormalProof(qualified_result, timing_bound);

    EXPECT_EQ(proof.function_name, "FlightControlComputer_executeCycle");
    EXPECT_EQ(proof.dal_level, DesignAssuranceLevel::DAL_A);
    EXPECT_EQ(proof.status, FormalWCETProofGenerator::ProofStatus::VERIFIED);
    EXPECT_FALSE(proof.certifier_signature.empty());
    EXPECT_NE(proof.verification_output.find("aiT"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, IntegrateWithFormalProofFailedTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.function_name = "slow_function";
    qualified_result.qualified_tool_name = "aiT (AbsInt)";
    qualified_result.qualification_level = DO330ToolQualificationLevel::TQL_1;
    qualified_result.wcet_time_ns = 25000000.0;
    qualified_result.analysis_successful = true;
    qualified_result.bounds_proven_safe = true;

    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "slow_function";
    timing_bound.wcet_bound_ns = 20000000.0;

    auto proof = tool_integration.integrateWithFormalProof(qualified_result, timing_bound);

    EXPECT_EQ(proof.status, FormalWCETProofGenerator::ProofStatus::FAILED);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateCertificationEvidenceTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createSimpleCFGModel("test_func");
    std::map<std::string, int> bounds;
    auto annotations = tool_integration.generateAiTAnnotations("test_func", cfg_model, bounds);
    auto result = tool_integration.runAiTAnalysis("test_func", "/path/to/binary", annotations);

    std::vector<QualifiedWCETResult> results = {result};

    std::string output_dir = "/tmp/wcet_test_qualified";
    tool_integration.generateCertificationEvidence(results, output_dir);

    EXPECT_TRUE(std::filesystem::exists(output_dir + "/wcet_certification_evidence.xml"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/wcet_certification_report.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/cr_pt_05_compliance.txt"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/dr_fcc_04_compliance.txt"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/tool_outputs"));
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateCRPT05ComplianceReportTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult result1;
    result1.function_name = "func1";
    result1.qualified_tool_name = "aiT (AbsInt)";
    result1.qualification_level = DO330ToolQualificationLevel::TQL_1;
    result1.wcet_time_ns = 10000.0;
    result1.analysis_successful = true;
    result1.bounds_proven_safe = true;

    QualifiedWCETResult result2;
    result2.function_name = "func2";
    result2.qualified_tool_name = "RapiTime (Rapita Systems)";
    result2.qualification_level = DO330ToolQualificationLevel::TQL_5;
    result2.wcet_time_ns = 15000.0;
    result2.analysis_successful = true;
    result2.bounds_proven_safe = true;

    std::vector<QualifiedWCETResult> results = {result1, result2};

    auto report = tool_integration.generateCRPT05ComplianceReport(results);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
    EXPECT_NE(report.find("DO-330"), std::string::npos);
    EXPECT_NE(report.find("aiT"), std::string::npos);
    EXPECT_NE(report.find("RapiTime"), std::string::npos);
    EXPECT_NE(report.find("TQL"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE STATUS"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateDRFCC04ComplianceReportTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult result;
    result.function_name = "FlightControlComputer_executeCycle";
    result.qualified_tool_name = "aiT (AbsInt)";
    result.qualification_level = DO330ToolQualificationLevel::TQL_1;
    result.wcet_time_ns = 15000000.0;
    result.analysis_successful = true;
    result.bounds_proven_safe = true;

    std::vector<QualifiedWCETResult> results = {result};

    auto report = tool_integration.generateDRFCC04ComplianceReport(results);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-FCC-04"), std::string::npos);
    EXPECT_NE(report.find("FlightControlComputer_executeCycle"), std::string::npos);
    EXPECT_NE(report.find("CONSTRAINT"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, ValidateAgainstRequirementsPassTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult result;
    result.function_name = "FlightControlComputer_executeCycle";
    result.wcet_time_ns = 15000000.0;
    result.analysis_successful = true;
    result.bounds_proven_safe = true;

    auto requirements = QualifiedWCETToolFactory::getRequiredWCETBounds();

    EXPECT_TRUE(tool_integration.validateAgainstRequirements(result, requirements));
}

TEST_F(QualifiedWCETToolIntegrationTest, ValidateAgainstRequirementsFailTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    QualifiedWCETResult result;
    result.function_name = "FlightControlComputer_executeCycle";
    result.wcet_time_ns = 25000000.0;

    auto requirements = QualifiedWCETToolFactory::getRequiredWCETBounds();

    EXPECT_FALSE(tool_integration.validateAgainstRequirements(result, requirements));
}

TEST_F(QualifiedWCETToolIntegrationTest, FactoryDefaultConfigsTest) {
    auto ait_config = QualifiedWCETToolFactory::createDefaultAiTConfig("ARM_Cortex_M7");

    EXPECT_FALSE(ait_config.ait_executable_path.empty());
    EXPECT_TRUE(ait_config.enable_persistence_analysis);
    EXPECT_TRUE(ait_config.enable_value_analysis);

    auto rapitime_config = QualifiedWCETToolFactory::createDefaultRapiTimeConfig("ARM_Cortex_A53");

    EXPECT_FALSE(rapitime_config.rapitime_executable_path.empty());
    EXPECT_TRUE(rapitime_config.enable_hybrid_analysis);
    EXPECT_DOUBLE_EQ(rapitime_config.statistical_confidence_level, 0.999);
    EXPECT_EQ(rapitime_config.measurement_runs_required, 100);
}

TEST_F(QualifiedWCETToolIntegrationTest, FactoryQualificationRequirementsTest) {
    auto ait_qual = QualifiedWCETToolFactory::createAiTQualificationRequirements("23.04", "QK-2023.04");

    EXPECT_EQ(ait_qual.tool_name, "aiT (AbsInt)");
    EXPECT_EQ(ait_qual.qualification_level, DO330ToolQualificationLevel::TQL_1);
    EXPECT_FALSE(ait_qual.supported_targets.empty());
    EXPECT_FALSE(ait_qual.supported_compilers.empty());
    EXPECT_FALSE(ait_qual.known_limitations.empty());
    EXPECT_EQ(ait_qual.certification_authority_approval, "EASA/FAA");

    auto rapitime_qual = QualifiedWCETToolFactory::createRapiTimeQualificationRequirements("4.2");

    EXPECT_EQ(rapitime_qual.qualification_level, DO330ToolQualificationLevel::TQL_5);
    EXPECT_TRUE(rapitime_qual.requires_manual_review);
}

TEST_F(QualifiedWCETToolIntegrationTest, FactoryCriticalFunctionsTest) {
    auto functions = QualifiedWCETToolFactory::getAutopilotCriticalFunctions();

    EXPECT_FALSE(functions.empty());
    EXPECT_TRUE(std::find(functions.begin(), functions.end(),
                          "FlightControlComputer_executeCycle") != functions.end());
    EXPECT_TRUE(std::find(functions.begin(), functions.end(),
                          "StallProtection_detectStallCondition") != functions.end());
    EXPECT_TRUE(std::find(functions.begin(), functions.end(),
                          "FlightEnvelopeProtection_detectExceedance") != functions.end());
}

TEST_F(QualifiedWCETToolIntegrationTest, FactoryRequiredWCETBoundsTest) {
    auto bounds = QualifiedWCETToolFactory::getRequiredWCETBounds();

    EXPECT_FALSE(bounds.empty());

    EXPECT_DOUBLE_EQ(bounds["FlightControlComputer_executeCycle"], 20.0 * 1e6);
    EXPECT_DOUBLE_EQ(bounds["StallProtection_detectStallCondition"], 3.0 * 1e6);
    EXPECT_DOUBLE_EQ(bounds["SensorFusion_processSensorData"], 25.0 * 1e6);
}

TEST_F(QualifiedWCETToolIntegrationTest, FactoryDALAToolCombinationsTest) {
    auto combinations = QualifiedWCETToolFactory::getDALAToolCombinations();

    EXPECT_FALSE(combinations.empty());

    for (const auto& combo : combinations) {
        EXPECT_GE(combo.size(), 2);

        bool has_ait = std::find(combo.begin(), combo.end(),
                                  WCETToolIntegration::WCETTool::ABSINT_AIT) != combo.end();
        EXPECT_TRUE(has_ait);
    }
}

TEST_F(QualifiedWCETToolIntegrationTest, ParseAiTOutputTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::string mock_output =
        "aiT Analysis Report\n"
        "Function: test_function\n"
        "WCET = 15000 cycles\n"
        "BCET = 8000 cycles\n"
        "Analysis completed successfully\n";

    auto result = tool_integration.parseAiTOutput("test_function", mock_output, "");

    EXPECT_EQ(result.function_name, "test_function");
    EXPECT_DOUBLE_EQ(result.wcet_cycles, 15000.0);
    EXPECT_DOUBLE_EQ(result.bcet_cycles, 8000.0);
    EXPECT_TRUE(result.analysis_successful);
}

TEST_F(QualifiedWCETToolIntegrationTest, ParseRapiTimeOutputTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::string mock_output =
        "RapiTime Timing Report\n"
        "Function: sensor_fusion\n"
        "HWMT = 12.5 us\n"
        "Confidence = 99.9%\n";

    auto result = tool_integration.parseRapiTimeOutput("sensor_fusion", mock_output, "");

    EXPECT_EQ(result.function_name, "sensor_fusion");
    EXPECT_DOUBLE_EQ(result.wcet_time_ns, 12500.0);
    EXPECT_TRUE(result.analysis_successful);
}

TEST_F(QualifiedWCETToolIntegrationTest, QualifiedToolFormalProofBridgeTest) {
    auto& bridge = QualifiedToolFormalProofBridge::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.function_name = "test_func";
    qualified_result.wcet_time_ns = 10000.0;
    qualified_result.analysis_successful = true;
    qualified_result.bounds_proven_safe = true;
    qualified_result.qualification_level = DO330ToolQualificationLevel::TQL_1;
    qualified_result.certified_requirements = {"CR-PT-05"};

    FormalWCETProofGenerator::MachineVerifiableProof formal_proof;
    formal_proof.function_name = "test_func";
    formal_proof.status = FormalWCETProofGenerator::ProofStatus::VERIFIED;
    formal_proof.timing_bound.wcet_bound_ns = 10500.0;
    formal_proof.certified_requirements = {"CR-PT-05", "DR-FCC-04"};

    std::vector<QualifiedWCETResult> qualified_results = {qualified_result};
    std::vector<FormalWCETProofGenerator::MachineVerifiableProof> formal_proofs = {formal_proof};

    auto package = bridge.generateCombinedEvidence(qualified_results, formal_proofs, "TestSystem");

    EXPECT_EQ(package.system_name, "TestSystem");
    EXPECT_EQ(package.dal_level, DesignAssuranceLevel::DAL_A);
    EXPECT_FALSE(package.assumptions.empty());
    EXPECT_TRUE(package.requirement_coverage["CR-PT-05"]);
}

TEST_F(QualifiedWCETToolIntegrationTest, CrossValidateResultsPassTest) {
    auto& bridge = QualifiedToolFormalProofBridge::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.function_name = "test_func";
    qualified_result.wcet_time_ns = 10000.0;
    qualified_result.analysis_successful = true;
    qualified_result.bounds_proven_safe = true;

    FormalWCETProofGenerator::MachineVerifiableProof formal_proof;
    formal_proof.function_name = "test_func";
    formal_proof.timing_bound.wcet_bound_ns = 10500.0;

    EXPECT_TRUE(bridge.crossValidateResults(qualified_result, formal_proof, 10.0));
}

TEST_F(QualifiedWCETToolIntegrationTest, CrossValidateResultsFailTest) {
    auto& bridge = QualifiedToolFormalProofBridge::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.function_name = "test_func";
    qualified_result.wcet_time_ns = 20000.0;

    FormalWCETProofGenerator::MachineVerifiableProof formal_proof;
    formal_proof.function_name = "test_func";
    formal_proof.timing_bound.wcet_bound_ns = 10000.0;

    EXPECT_FALSE(bridge.crossValidateResults(qualified_result, formal_proof, 10.0));
}

TEST_F(QualifiedWCETToolIntegrationTest, GenerateCertificationRationaleTest) {
    auto& bridge = QualifiedToolFormalProofBridge::getInstance();

    QualifiedWCETResult qualified_result;
    qualified_result.function_name = "FlightControlComputer_executeCycle";
    qualified_result.qualified_tool_name = "aiT (AbsInt)";
    qualified_result.qualification_level = DO330ToolQualificationLevel::TQL_1;
    qualified_result.qualification_kit_id = "QK-2023.04";
    qualified_result.wcet_time_ns = 15000000.0;
    qualified_result.analysis_successful = true;
    qualified_result.bounds_proven_safe = true;

    FormalWCETProofGenerator::MachineVerifiableProof formal_proof;
    formal_proof.function_name = "FlightControlComputer_executeCycle";
    formal_proof.status = FormalWCETProofGenerator::ProofStatus::VERIFIED;
    formal_proof.timing_bound.wcet_bound_ns = 20000000.0;

    std::vector<QualifiedWCETResult> qualified_results = {qualified_result};
    std::vector<FormalWCETProofGenerator::MachineVerifiableProof> formal_proofs = {formal_proof};

    auto rationale = bridge.generateCertificationRationale(qualified_results, formal_proofs);

    EXPECT_FALSE(rationale.empty());
    EXPECT_NE(rationale.find("CERTIFICATION RATIONALE"), std::string::npos);
    EXPECT_NE(rationale.find("DO-330"), std::string::npos);
    EXPECT_NE(rationale.find("aiT"), std::string::npos);
    EXPECT_NE(rationale.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(rationale.find("DR-FCC-04"), std::string::npos);
    EXPECT_NE(rationale.find("CROSS VALIDATION"), std::string::npos);
    EXPECT_NE(rationale.find("CERTIFICATION RECOMMENDATION"), std::string::npos);
}

TEST_F(QualifiedWCETToolIntegrationTest, ClearResultsTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    auto cfg_model = createSimpleCFGModel("test_func");
    std::map<std::string, int> bounds;
    auto annotations = tool_integration.generateAiTAnnotations("test_func", cfg_model, bounds);
    tool_integration.runAiTAnalysis("test_func", "/path/to/binary", annotations);

    EXPECT_FALSE(tool_integration.getAllResults().empty());

    tool_integration.clearResults();

    EXPECT_TRUE(tool_integration.getAllResults().empty());
}

TEST_F(QualifiedWCETToolIntegrationTest, ExportQualificationArtifactsTest) {
    auto& tool_integration = QualifiedWCETToolIntegration::getInstance();

    std::string output_dir = "/tmp/wcet_test_qualified/qualification";
    tool_integration.exportQualificationArtifacts("aiT", output_dir);

    EXPECT_TRUE(std::filesystem::exists(output_dir + "/aiT_qualification.xml"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/aiT_qualification.html"));
}

} // namespace test
} // namespace ap
