#include <gtest/gtest.h>
#include "formal_wcet_proof_generator.h"
#include "wcet_analysis_tools.h"
#include <filesystem>

namespace ap {
namespace test {

class FormalWCETProofGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        auto& generator = FormalWCETProofGenerator::getInstance();
        generator.clearProofs();

        FormalWCETProofGenerator::ProofGeneratorConfig config;
        config.enabled_provers = {FormalWCETProofGenerator::ProverBackend::INTERNAL};
        config.generate_z3_proofs = true;
        config.generate_coq_proofs = true;
        config.generate_isabelle_proofs = true;
        config.prover_timeout_seconds = 60.0;
        config.target_dal = DesignAssuranceLevel::DAL_A;
        config.output_directory = "/tmp/wcet_test_proofs";
        generator.configure(config);
    }

    void TearDown() override {
        std::filesystem::remove_all("/tmp/wcet_test_proofs");
    }

    WCETAnalysisTools::CodeStructureModel createSimpleCFGModel() {
        WCETAnalysisTools::CodeStructureModel model;

        WCETAnalysisTools::CodeStructureModel::CodeBlock entry;
        entry.id = "entry";
        entry.function_name = "test_function";
        entry.base_wcet = 1000.0;
        entry.next_blocks = {"body"};
        entry.has_loop = false;
        model.blocks["entry"] = entry;
        model.entry_points.insert("entry");

        WCETAnalysisTools::CodeStructureModel::CodeBlock body;
        body.id = "body";
        body.function_name = "test_function";
        body.base_wcet = 5000.0;
        body.next_blocks = {"exit"};
        body.has_loop = false;
        model.blocks["body"] = body;

        WCETAnalysisTools::CodeStructureModel::CodeBlock exit_block;
        exit_block.id = "exit";
        exit_block.function_name = "test_function";
        exit_block.base_wcet = 500.0;
        exit_block.next_blocks = {};
        exit_block.has_loop = false;
        model.blocks["exit"] = exit_block;

        return model;
    }

    WCETAnalysisTools::CodeStructureModel createLoopCFGModel() {
        WCETAnalysisTools::CodeStructureModel model;

        WCETAnalysisTools::CodeStructureModel::CodeBlock entry;
        entry.id = "entry";
        entry.function_name = "loop_function";
        entry.base_wcet = 1000.0;
        entry.next_blocks = {"loop_header"};
        entry.has_loop = false;
        model.blocks["entry"] = entry;
        model.entry_points.insert("entry");

        WCETAnalysisTools::CodeStructureModel::CodeBlock loop_header;
        loop_header.id = "loop_header";
        loop_header.function_name = "loop_function";
        loop_header.base_wcet = 500.0;
        loop_header.next_blocks = {"loop_body", "exit"};
        loop_header.has_loop = true;
        loop_header.max_loop_iterations = 10;
        model.blocks["loop_header"] = loop_header;

        WCETAnalysisTools::CodeStructureModel::CodeBlock loop_body;
        loop_body.id = "loop_body";
        loop_body.function_name = "loop_function";
        loop_body.base_wcet = 2000.0;
        loop_body.next_blocks = {"loop_header"};
        loop_body.has_loop = false;
        model.blocks["loop_body"] = loop_body;

        WCETAnalysisTools::CodeStructureModel::CodeBlock exit_block;
        exit_block.id = "exit";
        exit_block.function_name = "loop_function";
        exit_block.base_wcet = 500.0;
        exit_block.next_blocks = {};
        exit_block.has_loop = false;
        model.blocks["exit"] = exit_block;

        return model;
    }
};

TEST_F(FormalWCETProofGeneratorTest, InitializationTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto proofs = generator.getAllProofs();
    EXPECT_TRUE(proofs.empty());
}

TEST_F(FormalWCETProofGeneratorTest, BuildFormalCFGModelTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createSimpleCFGModel();

    auto cfg_model = generator.buildFormalCFGModel("test_function", code_model);

    EXPECT_EQ(cfg_model.function_name, "test_function");
    EXPECT_EQ(cfg_model.blocks.size(), 3);
    EXPECT_EQ(cfg_model.entry_block, "entry");
    EXPECT_EQ(cfg_model.exit_blocks.size(), 1);
    EXPECT_TRUE(cfg_model.exit_blocks.count("exit") > 0);

    EXPECT_DOUBLE_EQ(cfg_model.blocks["entry"].wcet_ns, 1000.0);
    EXPECT_DOUBLE_EQ(cfg_model.blocks["body"].wcet_ns, 5000.0);
    EXPECT_DOUBLE_EQ(cfg_model.blocks["exit"].wcet_ns, 500.0);
}

TEST_F(FormalWCETProofGeneratorTest, BuildFormalCFGModelWithLoopTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createLoopCFGModel();

    auto cfg_model = generator.buildFormalCFGModel("loop_function", code_model);

    EXPECT_EQ(cfg_model.function_name, "loop_function");
    EXPECT_EQ(cfg_model.blocks.size(), 4);
    EXPECT_TRUE(cfg_model.loop_bounds.count("loop_header") > 0);
    EXPECT_EQ(cfg_model.loop_bounds["loop_header"], 10);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateZ3ProofScriptTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createSimpleCFGModel();
    auto cfg_model = generator.buildFormalCFGModel("test_function", code_model);

    double wcet_bound_ns = 10000.0;
    auto z3_script = generator.generateZ3ProofScript("test_function", cfg_model, wcet_bound_ns);

    EXPECT_FALSE(z3_script.smt_lib2_content.empty());
    EXPECT_EQ(z3_script.logic, "QF_LRA");
    EXPECT_EQ(z3_script.expected_result, "unsat");

    EXPECT_NE(z3_script.smt_lib2_content.find("(set-logic QF_LRA)"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("x_entry"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("x_body"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("x_exit"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("wcet_total"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("(check-sat)"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateCoqProofScriptTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createSimpleCFGModel();
    auto cfg_model = generator.buildFormalCFGModel("test_function", code_model);

    double wcet_bound_ns = 10000.0;
    auto coq_script = generator.generateCoqProofScript("test_function", cfg_model, wcet_bound_ns);

    EXPECT_FALSE(coq_script.coq_content.empty());
    EXPECT_EQ(coq_script.main_theorem, "wcet_bound_test_function");
    EXPECT_TRUE(coq_script.is_constructive);

    EXPECT_NE(coq_script.coq_content.find("Require Import"), std::string::npos);
    EXPECT_NE(coq_script.coq_content.find("Inductive block_id"), std::string::npos);
    EXPECT_NE(coq_script.coq_content.find("Definition block_wcet"), std::string::npos);
    EXPECT_NE(coq_script.coq_content.find("Theorem"), std::string::npos);
    EXPECT_NE(coq_script.coq_content.find("Proof"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateIsabelleProofScriptTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createSimpleCFGModel();
    auto cfg_model = generator.buildFormalCFGModel("test_function", code_model);

    double wcet_bound_ns = 10000.0;
    auto isabelle_script = generator.generateIsabelleProofScript("test_function", cfg_model, wcet_bound_ns);

    EXPECT_FALSE(isabelle_script.thy_content.empty());
    EXPECT_EQ(isabelle_script.theory_name, "WCET_test_function");
    EXPECT_EQ(isabelle_script.main_theorem, "wcet_bound");

    EXPECT_NE(isabelle_script.thy_content.find("theory WCET_test_function"), std::string::npos);
    EXPECT_NE(isabelle_script.thy_content.find("imports Main"), std::string::npos);
    EXPECT_NE(isabelle_script.thy_content.find("datatype block_id"), std::string::npos);
    EXPECT_NE(isabelle_script.thy_content.find("fun block_wcet"), std::string::npos);
    EXPECT_NE(isabelle_script.thy_content.find("theorem wcet_bound"), std::string::npos);
    EXPECT_NE(isabelle_script.thy_content.find("end"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateWCETProofTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createSimpleCFGModel();

    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    timing_bound.bcet_bound_ns = 3000.0;
    timing_bound.bound_expression = "wcet(test_function) <= 10us";
    timing_bound.includes_cache_analysis = false;
    timing_bound.includes_pipeline_effects = false;

    auto proof = generator.generateWCETProof("test_function", code_model, timing_bound);

    EXPECT_EQ(proof.function_name, "test_function");
    EXPECT_EQ(proof.timing_bound.wcet_bound_ns, 10000.0);
    EXPECT_FALSE(proof.proof_id.empty());
    EXPECT_TRUE(proof.z3_proof.has_value());
    EXPECT_TRUE(proof.coq_proof.has_value());
    EXPECT_TRUE(proof.isabelle_proof.has_value());
    EXPECT_FALSE(proof.certified_requirements.empty());
}

TEST_F(FormalWCETProofGeneratorTest, Generate40HzRateProofTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    double wcet_ns = 10.0 * 1e6;  // 10 ms
    double jitter_ns = 2.0 * 1e6;  // 2 ms

    auto rate_proof = generator.generate40HzRateProof("sensor_interface", wcet_ns, jitter_ns);

    EXPECT_EQ(rate_proof.monitor_id, "sensor_interface");
    EXPECT_DOUBLE_EQ(rate_proof.required_rate_hz, 40.0);
    EXPECT_GT(rate_proof.proven_min_rate_hz, 0.0);
    EXPECT_FALSE(rate_proof.z3_proof_script.empty());

    double expected_rate = 1e9 / (wcet_ns + jitter_ns);
    EXPECT_NEAR(rate_proof.proven_min_rate_hz, expected_rate, 0.1);

    EXPECT_NE(rate_proof.z3_proof_script.find("40 Hz"), std::string::npos);
    EXPECT_NE(rate_proof.z3_proof_script.find("wcet"), std::string::npos);
    EXPECT_NE(rate_proof.z3_proof_script.find("jitter"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, Generate40HzRateProofVerifiedTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    double wcet_ns = 5.0 * 1e6;   // 5 ms
    double jitter_ns = 1.0 * 1e6; // 1 ms

    auto rate_proof = generator.generate40HzRateProof("fast_sensor", wcet_ns, jitter_ns);

    EXPECT_GT(rate_proof.proven_min_rate_hz, 40.0);
    EXPECT_EQ(rate_proof.status, FormalWCETProofGenerator::ProofStatus::VERIFIED);
}

TEST_F(FormalWCETProofGeneratorTest, Generate40HzRateProofFailedTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    double wcet_ns = 20.0 * 1e6;  // 20 ms
    double jitter_ns = 10.0 * 1e6; // 10 ms

    auto rate_proof = generator.generate40HzRateProof("slow_sensor", wcet_ns, jitter_ns);

    EXPECT_LT(rate_proof.proven_min_rate_hz, 40.0);
    EXPECT_EQ(rate_proof.status, FormalWCETProofGenerator::ProofStatus::FAILED);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateIPETFormulationTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createLoopCFGModel();
    auto cfg_model = generator.buildFormalCFGModel("loop_function", code_model);

    double wcet_bound_ns = 50000.0;
    auto ipet = generator.generateIPETFormulation(cfg_model, wcet_bound_ns);

    EXPECT_FALSE(ipet.empty());
    EXPECT_NE(ipet.find("Maximize"), std::string::npos);
    EXPECT_NE(ipet.find("Subject To"), std::string::npos);
    EXPECT_NE(ipet.find("entry"), std::string::npos);
    EXPECT_NE(ipet.find("loop_header"), std::string::npos);
    EXPECT_NE(ipet.find("Integer"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, GenerateCertificationPackageTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    timing_bound.bcet_bound_ns = 3000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    generator.generate40HzRateProof("sensor_monitor", 5.0e6, 1.0e6);

    auto package = generator.generateCertificationPackage("TestSystem", {"test_function"});

    EXPECT_EQ(package.system_name, "TestSystem");
    EXPECT_FALSE(package.wcet_proofs.empty());
    EXPECT_FALSE(package.rate_proofs.empty());
    EXPECT_FALSE(package.xml_manifest.empty());
    EXPECT_FALSE(package.html_report.empty());
    EXPECT_FALSE(package.assumptions.empty());
    EXPECT_FALSE(package.certification_statement.empty());
}

TEST_F(FormalWCETProofGeneratorTest, ValidateCertificationPackageTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    timing_bound.bcet_bound_ns = 3000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    auto package = generator.generateCertificationPackage("TestSystem", {"test_function"});

    bool valid = generator.validateCertificationPackage(package);
    EXPECT_TRUE(valid);
}

TEST_F(FormalWCETProofGeneratorTest, ExportCertificationPackageTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    timing_bound.bcet_bound_ns = 3000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    auto package = generator.generateCertificationPackage("TestSystem", {"test_function"});

    std::string output_dir = "/tmp/wcet_test_proofs";
    generator.exportCertificationPackage(package, output_dir);

    EXPECT_TRUE(std::filesystem::exists(output_dir + "/manifest.xml"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/verification_report.html"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/z3_proofs"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/coq_proofs"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/isabelle_proofs"));
}

TEST_F(FormalWCETProofGeneratorTest, GenerateCRPT05ComplianceReportTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    timing_bound.bcet_bound_ns = 3000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    auto package = generator.generateCertificationPackage("TestSystem", {"test_function"});
    auto report = generator.generateCRPT05ComplianceReport(package);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
    EXPECT_NE(report.find("VERIFICATION METHOD"), std::string::npos);
    EXPECT_NE(report.find("WCET PROOFS GENERATED"), std::string::npos);
    EXPECT_NE(report.find("REQUIREMENT COVERAGE"), std::string::npos);
    EXPECT_NE(report.find("ASSUMPTIONS"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, GetProofTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    auto proof = generator.getProof("test_function");
    EXPECT_TRUE(proof.has_value());
    EXPECT_EQ(proof->function_name, "test_function");

    auto missing_proof = generator.getProof("nonexistent_function");
    EXPECT_FALSE(missing_proof.has_value());
}

TEST_F(FormalWCETProofGeneratorTest, ClearProofsTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound;
    timing_bound.function_name = "test_function";
    timing_bound.wcet_bound_ns = 10000.0;
    generator.generateWCETProof("test_function", code_model, timing_bound);

    EXPECT_FALSE(generator.getAllProofs().empty());

    generator.clearProofs();

    EXPECT_TRUE(generator.getAllProofs().empty());
}

TEST_F(FormalWCETProofGeneratorTest, FactoryDALAConfigTest) {
    auto config = AutopilotWCETProofFactory::createDALAConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::DAL_A);
    EXPECT_TRUE(config.generate_z3_proofs);
    EXPECT_TRUE(config.generate_coq_proofs);
    EXPECT_TRUE(config.generate_isabelle_proofs);
    EXPECT_TRUE(config.cross_validate_proofs);
    EXPECT_TRUE(config.include_cache_model);
    EXPECT_TRUE(config.include_pipeline_model);
    EXPECT_EQ(config.enabled_provers.size(), 3);
}

TEST_F(FormalWCETProofGeneratorTest, FactoryDALBConfigTest) {
    auto config = AutopilotWCETProofFactory::createDALBConfig();

    EXPECT_EQ(config.target_dal, DesignAssuranceLevel::DAL_B);
    EXPECT_TRUE(config.generate_z3_proofs);
    EXPECT_FALSE(config.generate_coq_proofs);
    EXPECT_FALSE(config.generate_isabelle_proofs);
    EXPECT_FALSE(config.cross_validate_proofs);
}

TEST_F(FormalWCETProofGeneratorTest, FactoryFCCTimingBoundTest) {
    auto bound = AutopilotWCETProofFactory::createFCCTimingBound();

    EXPECT_EQ(bound.function_name, "FlightControlComputer_executeCycle");
    EXPECT_DOUBLE_EQ(bound.wcet_bound_ns, 20.0 * 1e6);  // 20 ms
    EXPECT_TRUE(bound.includes_cache_analysis);
    EXPECT_TRUE(bound.includes_pipeline_effects);
    EXPECT_FALSE(bound.assumptions.empty());
}

TEST_F(FormalWCETProofGeneratorTest, FactorySensorFusionTimingBoundTest) {
    auto bound = AutopilotWCETProofFactory::createSensorFusionTimingBound();

    EXPECT_EQ(bound.function_name, "SensorFusion_processSensorData");
    EXPECT_DOUBLE_EQ(bound.wcet_bound_ns, 25.0 * 1e6);  // 25 ms
    EXPECT_FALSE(bound.loop_bounds.empty());
}

TEST_F(FormalWCETProofGeneratorTest, FactoryFEPTimingBoundTest) {
    auto bound = AutopilotWCETProofFactory::createFEPTimingBound();

    EXPECT_EQ(bound.function_name, "FlightEnvelopeProtection_detectExceedance");
    EXPECT_DOUBLE_EQ(bound.wcet_bound_ns, 5.0 * 1e6);  // 5 ms
}

TEST_F(FormalWCETProofGeneratorTest, FactoryStallProtectionTimingBoundTest) {
    auto bound = AutopilotWCETProofFactory::createStallProtectionTimingBound();

    EXPECT_EQ(bound.function_name, "StallProtection_detectStallCondition");
    EXPECT_DOUBLE_EQ(bound.wcet_bound_ns, 3.0 * 1e6);  // 3 ms
}

TEST_F(FormalWCETProofGeneratorTest, FactoryCriticalFunctionNamesTest) {
    auto names = AutopilotWCETProofFactory::getCriticalFunctionNames();

    EXPECT_FALSE(names.empty());
    EXPECT_TRUE(std::find(names.begin(), names.end(),
                          "FlightControlComputer_executeCycle") != names.end());
    EXPECT_TRUE(std::find(names.begin(), names.end(),
                          "StallProtection_detectStallCondition") != names.end());
}

TEST_F(FormalWCETProofGeneratorTest, FactoryRequiredWCETBoundsTest) {
    auto bounds = AutopilotWCETProofFactory::getRequiredWCETBounds();

    EXPECT_FALSE(bounds.empty());
    EXPECT_DOUBLE_EQ(bounds["FlightControlComputer_executeCycle"], 20.0 * 1e6);
    EXPECT_DOUBLE_EQ(bounds["StallProtection_detectStallCondition"], 3.0 * 1e6);
}

TEST_F(FormalWCETProofGeneratorTest, Z3ProofScriptWithLoopsTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();
    auto code_model = createLoopCFGModel();
    auto cfg_model = generator.buildFormalCFGModel("loop_function", code_model);

    double wcet_bound_ns = 100000.0;
    auto z3_script = generator.generateZ3ProofScript("loop_function", cfg_model, wcet_bound_ns);

    EXPECT_NE(z3_script.smt_lib2_content.find("loop_header"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("loop_body"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("Loop bound"), std::string::npos);
    EXPECT_NE(z3_script.smt_lib2_content.find("<= 10"), std::string::npos);
}

TEST_F(FormalWCETProofGeneratorTest, MultipleProofsTest) {
    auto& generator = FormalWCETProofGenerator::getInstance();

    auto code_model1 = createSimpleCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound1;
    timing_bound1.function_name = "function1";
    timing_bound1.wcet_bound_ns = 10000.0;
    generator.generateWCETProof("function1", code_model1, timing_bound1);

    auto code_model2 = createLoopCFGModel();
    FormalWCETProofGenerator::FormalTimingBound timing_bound2;
    timing_bound2.function_name = "function2";
    timing_bound2.wcet_bound_ns = 50000.0;
    generator.generateWCETProof("function2", code_model2, timing_bound2);

    auto all_proofs = generator.getAllProofs();
    EXPECT_EQ(all_proofs.size(), 2);

    auto proof1 = generator.getProof("function1");
    auto proof2 = generator.getProof("function2");
    EXPECT_TRUE(proof1.has_value());
    EXPECT_TRUE(proof2.has_value());
    EXPECT_EQ(proof1->timing_bound.wcet_bound_ns, 10000.0);
    EXPECT_EQ(proof2->timing_bound.wcet_bound_ns, 50000.0);
}

} // namespace test
} // namespace ap
