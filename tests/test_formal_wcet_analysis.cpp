#include <gtest/gtest.h>
#include "formal_wcet_analysis.h"
#include "ilp_solver.h"
#include "smt_solver.h"
#include "wcet_analysis_tools.h"
#include <cmath>
#include <chrono>

namespace ap {
namespace testing {

class ILPSolverTest : public ::testing::Test {
protected:
    void SetUp() override {
        solver_ = std::make_unique<ILPSolver>();
    }

    std::unique_ptr<ILPSolver> solver_;
};

TEST_F(ILPSolverTest, CreateProblem) {
    solver_->createProblem("test_problem", ILPSolver::OptimizationDirection::MAXIMIZE);
    EXPECT_TRUE(solver_->hasProblem());
}

TEST_F(ILPSolverTest, AddVariables) {
    solver_->createProblem("test", ILPSolver::OptimizationDirection::MAXIMIZE);
    solver_->addVariable("x1", ILPSolver::VariableType::INTEGER, 10.0, 0.0, 100.0);
    solver_->addVariable("x2", ILPSolver::VariableType::INTEGER, 5.0, 0.0, 50.0);

    EXPECT_EQ(solver_->getVariableCount(), 2);
}

TEST_F(ILPSolverTest, AddConstraints) {
    solver_->createProblem("test", ILPSolver::OptimizationDirection::MAXIMIZE);
    solver_->addVariable("x1", ILPSolver::VariableType::INTEGER, 10.0, 0.0, 100.0);

    std::map<std::string, double> coeffs = {{"x1", 1.0}};
    solver_->addConstraint("c1", coeffs, ILPSolver::ConstraintSense::LESS_EQUAL, 50.0);

    EXPECT_EQ(solver_->getConstraintCount(), 1);
}

TEST_F(ILPSolverTest, SolveProblem) {
    solver_->createProblem("test", ILPSolver::OptimizationDirection::MAXIMIZE);
    solver_->addVariable("x1", ILPSolver::VariableType::INTEGER, 10.0, 0.0, 100.0);

    std::map<std::string, double> coeffs = {{"x1", 1.0}};
    solver_->addConstraint("c1", coeffs, ILPSolver::ConstraintSense::LESS_EQUAL, 50.0);

    ILPSolver::Solution solution = solver_->solve();

    EXPECT_TRUE(solution.status == ILPSolver::SolverStatus::OPTIMAL ||
                solution.status == ILPSolver::SolverStatus::FEASIBLE);
}

TEST_F(ILPSolverTest, ExportToLPFormat) {
    solver_->createProblem("test", ILPSolver::OptimizationDirection::MAXIMIZE);
    solver_->addVariable("x1", ILPSolver::VariableType::INTEGER, 10.0, 0.0, 100.0);

    std::string lp_format = solver_->exportToLPFormat();
    EXPECT_FALSE(lp_format.empty());
    EXPECT_NE(lp_format.find("Maximize"), std::string::npos);
}

TEST_F(ILPSolverTest, Clear) {
    solver_->createProblem("test", ILPSolver::OptimizationDirection::MAXIMIZE);
    solver_->addVariable("x1", ILPSolver::VariableType::INTEGER, 10.0, 0.0, 100.0);
    solver_->clear();

    EXPECT_FALSE(solver_->hasProblem());
    EXPECT_EQ(solver_->getVariableCount(), 0);
}

class SMTSolverTest : public ::testing::Test {
protected:
    void SetUp() override {
        solver_ = std::make_unique<SMTSolver>();
    }

    std::unique_ptr<SMTSolver> solver_;
};

TEST_F(SMTSolverTest, DeclareVariables) {
    solver_->declareReal("x");
    solver_->declareInt("y");
    solver_->declareBool("b");

    EXPECT_EQ(solver_->getVariableCount(), 3);
}

TEST_F(SMTSolverTest, AssertFormulas) {
    solver_->declareReal("x");
    solver_->assertFormula(SMTSolver::ge("x", SMTSolver::realConst(0.0)));
    solver_->assertFormula(SMTSolver::le("x", SMTSolver::realConst(10.0)));

    EXPECT_EQ(solver_->getAssertionCount(), 2);
}

TEST_F(SMTSolverTest, CheckSat) {
    solver_->setLogic(SMTSolver::Logic::QF_LRA);
    solver_->declareReal("x");
    solver_->assertFormula(SMTSolver::ge("x", SMTSolver::realConst(0.0)));
    solver_->assertFormula(SMTSolver::le("x", SMTSolver::realConst(10.0)));

    SMTSolver::Result result = solver_->checkSat();

    EXPECT_EQ(result.status, SMTSolver::SolverResult::SAT);
}

TEST_F(SMTSolverTest, ExpressionBuilding) {
    std::string eq = SMTSolver::eq("x", "y");
    EXPECT_EQ(eq, "(= x y)");

    std::string lt = SMTSolver::lt("x", "y");
    EXPECT_EQ(lt, "(< x y)");

    std::string add = SMTSolver::add("x", "y");
    EXPECT_EQ(add, "(+ x y)");

    std::string land = SMTSolver::land("a", "b");
    EXPECT_EQ(land, "(and a b)");

    std::string lor = SMTSolver::lor("a", "b");
    EXPECT_EQ(lor, "(or a b)");

    std::string lnot = SMTSolver::lnot("a");
    EXPECT_EQ(lnot, "(not a)");
}

TEST_F(SMTSolverTest, PushPop) {
    solver_->declareReal("x");
    solver_->assertFormula(SMTSolver::ge("x", SMTSolver::realConst(0.0)));

    solver_->push();
    solver_->assertFormula(SMTSolver::le("x", SMTSolver::realConst(5.0)));
    EXPECT_EQ(solver_->getAssertionCount(), 2);

    solver_->pop();
    EXPECT_EQ(solver_->getAssertionCount(), 1);
}

TEST_F(SMTSolverTest, ExportToSMTLIB2) {
    solver_->setLogic(SMTSolver::Logic::QF_LRA);
    solver_->declareReal("x");
    solver_->assertFormula(SMTSolver::ge("x", SMTSolver::realConst(0.0)));

    std::string smtlib = solver_->exportToSMTLIB2();
    EXPECT_FALSE(smtlib.empty());
    EXPECT_NE(smtlib.find("set-logic"), std::string::npos);
    EXPECT_NE(smtlib.find("declare-fun"), std::string::npos);
    EXPECT_NE(smtlib.find("assert"), std::string::npos);
}

class WCETILPFormulatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        formulator_ = std::make_unique<WCETILPFormulator>();
    }

    std::unique_ptr<WCETILPFormulator> formulator_;
};

TEST_F(WCETILPFormulatorTest, AddBlocks) {
    WCETILPFormulator::BlockVariable block1;
    block1.block_id = "B1";
    block1.variable_name = "B1_x";
    block1.execution_time_ns = 1000.0;
    block1.is_entry = true;
    block1.is_exit = false;

    WCETILPFormulator::BlockVariable block2;
    block2.block_id = "B2";
    block2.variable_name = "B2_x";
    block2.execution_time_ns = 2000.0;
    block2.is_entry = false;
    block2.is_exit = true;

    formulator_->addBlock(block1);
    formulator_->addBlock(block2);

    ILPSolver::Problem problem = formulator_->generateProblem("test_func");
    EXPECT_EQ(problem.variables.size(), 2);
}

TEST_F(WCETILPFormulatorTest, AddFlowConstraint) {
    WCETILPFormulator::FlowConstraint fc;
    fc.name = "flow_B1";
    fc.source_block = "B1";
    fc.successor_blocks = {"B2", "B3"};

    formulator_->addFlowConstraint(fc);

    ILPSolver::Problem problem = formulator_->generateProblem("test_func");
    EXPECT_GE(problem.constraints.size(), 1);
}

TEST_F(WCETILPFormulatorTest, AddLoopBound) {
    WCETILPFormulator::LoopBoundConstraint lc;
    lc.loop_header = "L1_header";
    lc.loop_body = "L1_body";
    lc.max_iterations = 10;

    formulator_->addLoopBound(lc);

    ILPSolver::Problem problem = formulator_->generateProblem("test_func");
    EXPECT_GE(problem.constraints.size(), 1);
}

class TimingConstraintSolverTest : public ::testing::Test {
protected:
    void SetUp() override {
        solver_ = std::make_unique<TimingConstraintSolver>();
    }

    std::unique_ptr<TimingConstraintSolver> solver_;
};

TEST_F(TimingConstraintSolverTest, AddTaskModel) {
    TimingConstraintSolver::TaskModel task;
    task.name = "FCC_Cycle";
    task.wcet_ns = 15.0 * 1e6;
    task.bcet_ns = 5.0 * 1e6;
    task.period_ns = 20.0 * 1e6;
    task.deadline_ns = 20.0 * 1e6;
    task.priority = 10;

    solver_->addTaskModel(task);

    TimingConstraintSolver::TimingConstraint constraint;
    constraint.id = "FCC-WCET";
    constraint.type = TimingConstraintSolver::ConstraintType::EXECUTION_BOUND;
    constraint.subject = "FCC_Cycle";
    constraint.bound_ns = 20.0 * 1e6;

    solver_->addConstraint(constraint);

    auto result = solver_->verify();
    EXPECT_TRUE(result.all_constraints_satisfied);
}

TEST_F(TimingConstraintSolverTest, VerifyResponseTimeBound) {
    TimingConstraintSolver::TaskModel task1;
    task1.name = "HighPriority";
    task1.wcet_ns = 5.0 * 1e6;
    task1.period_ns = 20.0 * 1e6;
    task1.deadline_ns = 20.0 * 1e6;
    task1.priority = 20;

    TimingConstraintSolver::TaskModel task2;
    task2.name = "LowPriority";
    task2.wcet_ns = 10.0 * 1e6;
    task2.period_ns = 50.0 * 1e6;
    task2.deadline_ns = 50.0 * 1e6;
    task2.priority = 5;

    solver_->addTaskModel(task1);
    solver_->addTaskModel(task2);

    TimingConstraintSolver::TimingConstraint constraint;
    constraint.id = "LowPriority-Response";
    constraint.type = TimingConstraintSolver::ConstraintType::RESPONSE_TIME_BOUND;
    constraint.subject = "LowPriority";
    constraint.bound_ns = 50.0 * 1e6;

    solver_->addConstraint(constraint);

    auto result = solver_->verify();
    EXPECT_TRUE(result.all_constraints_satisfied);
}

TEST_F(TimingConstraintSolverTest, ComputeResponseTimeBounds) {
    TimingConstraintSolver::TaskModel task;
    task.name = "Task1";
    task.wcet_ns = 10.0 * 1e6;
    task.period_ns = 50.0 * 1e6;
    task.priority = 10;

    solver_->addTaskModel(task);

    auto bounds = solver_->computeResponseTimeBounds();
    EXPECT_GT(bounds["Task1"], 0.0);
}

TEST_F(TimingConstraintSolverTest, GenerateProofCertificate) {
    TimingConstraintSolver::TaskModel task;
    task.name = "Task1";
    task.wcet_ns = 10.0 * 1e6;
    task.period_ns = 50.0 * 1e6;
    task.priority = 10;

    solver_->addTaskModel(task);

    std::string cert = solver_->generateProofCertificate();
    EXPECT_FALSE(cert.empty());
    EXPECT_NE(cert.find("PROOF CERTIFICATE"), std::string::npos);
}

class FormalWCETAnalysisTest : public ::testing::Test {
protected:
    void SetUp() override {
        formal_wcet_ = &FormalWCETAnalysis::getInstance();

        code_model_.blocks["entry"] = WCETAnalysisTools::CodeStructureModel::CodeBlock{
            "entry", 0x1000, 0x1100, "test_func", "entry code",
            1000.0, {"B1"}, false, false, 0, 0
        };
        code_model_.blocks["B1"] = WCETAnalysisTools::CodeStructureModel::CodeBlock{
            "B1", 0x1100, 0x1200, "test_func", "block 1",
            2000.0, {"B2", "B3"}, true, false, 0, 0
        };
        code_model_.blocks["B2"] = WCETAnalysisTools::CodeStructureModel::CodeBlock{
            "B2", 0x1200, 0x1300, "test_func", "block 2",
            1500.0, {"exit"}, false, false, 0, 0
        };
        code_model_.blocks["B3"] = WCETAnalysisTools::CodeStructureModel::CodeBlock{
            "B3", 0x1300, 0x1400, "test_func", "block 3",
            3000.0, {"exit"}, false, true, 10, 1
        };
        code_model_.blocks["exit"] = WCETAnalysisTools::CodeStructureModel::CodeBlock{
            "exit", 0x1400, 0x1500, "test_func", "exit code",
            500.0, {}, false, false, 0, 0
        };

        code_model_.entry_points.insert("entry");
        code_model_.edges["entry"] = {"B1"};
        code_model_.edges["B1"] = {"B2", "B3"};
        code_model_.edges["B2"] = {"exit"};
        code_model_.edges["B3"] = {"exit"};
    }

    FormalWCETAnalysis* formal_wcet_;
    WCETAnalysisTools::CodeStructureModel code_model_;
};

TEST_F(FormalWCETAnalysisTest, AddConstraint) {
    FormalWCETAnalysis::FormalConstraint constraint;
    constraint.id = "TEST-WCET-001";
    constraint.type = FormalWCETAnalysis::ConstraintType::EXECUTION_TIME_BOUND;
    constraint.scope = "test_func";
    constraint.bound_ns = 50000.0;
    constraint.dal = DevelopmentAssuranceLevel::DAL_A;
    constraint.verified = false;

    formal_wcet_->addConstraint(constraint);

    auto assumptions = formal_wcet_->getVerificationAssumptions();
    EXPECT_FALSE(assumptions.empty());
}

TEST_F(FormalWCETAnalysisTest, AnalyzeFunctionWithILP) {
    FormalWCETAnalysis::VerificationOptions options;
    options.primary_technique = FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING;
    options.produce_proof_certificates = true;
    options.max_path_length = 100;
    options.timeout_seconds = 60.0;

    formal_wcet_->configure(options);

    auto proof = formal_wcet_->analyzeFunctionFormally("test_func", code_model_);

    EXPECT_EQ(proof.function_name, "test_func");
    EXPECT_EQ(proof.technique_used, FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING);
    EXPECT_TRUE(proof.is_sound);
    EXPECT_GT(proof.proven_wcet_bound_ns, 0.0);
}

TEST_F(FormalWCETAnalysisTest, AnalyzeFunctionWithSMT) {
    FormalWCETAnalysis::VerificationOptions options;
    options.primary_technique = FormalWCETAnalysis::FormalTechnique::CONSTRAINT_SOLVING;
    options.produce_proof_certificates = true;

    formal_wcet_->configure(options);

    auto proof = formal_wcet_->analyzeFunctionFormally("test_func_smt", code_model_);

    EXPECT_EQ(proof.technique_used, FormalWCETAnalysis::FormalTechnique::CONSTRAINT_SOLVING);
    EXPECT_TRUE(proof.is_sound);
}

TEST_F(FormalWCETAnalysisTest, AbstractControlFlow) {
    auto abstraction = formal_wcet_->abstractControlFlow(code_model_);

    EXPECT_EQ(abstraction.states.size(), code_model_.blocks.size());
    EXPECT_EQ(abstraction.entry_state, "entry");
    EXPECT_TRUE(abstraction.exit_states.count("exit") > 0);
}

TEST_F(FormalWCETAnalysisTest, CheckPathFeasibility) {
    std::vector<std::string> feasible_path = {"entry", "B1", "B2", "exit"};

    auto result = formal_wcet_->checkPathFeasibility(feasible_path, code_model_);

    EXPECT_TRUE(result.is_feasible);
    EXPECT_GT(result.path_wcet_ns, 0.0);
}

TEST_F(FormalWCETAnalysisTest, CheckInfeasiblePath) {
    std::vector<std::string> infeasible_path = {"entry", "B2", "B1"};

    auto result = formal_wcet_->checkPathFeasibility(infeasible_path, code_model_);

    EXPECT_FALSE(result.is_feasible);
}

TEST_F(FormalWCETAnalysisTest, GenerateILPFormulation) {
    auto formulation = formal_wcet_->generateILPFormulation("test_func", code_model_);

    EXPECT_EQ(formulation.decision_variables.size(), code_model_.blocks.size());
    EXPECT_EQ(formulation.objective_coefficients.size(), code_model_.blocks.size());
}

TEST_F(FormalWCETAnalysisTest, SolveWCETWithILP) {
    auto formulation = formal_wcet_->generateILPFormulation("test_func", code_model_);

    double wcet = formal_wcet_->solveWCETWithILP(formulation);

    EXPECT_GT(wcet, 0.0);
}

TEST_F(FormalWCETAnalysisTest, GenerateProofCertificate) {
    FormalWCETAnalysis::VerificationOptions options;
    options.primary_technique = FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING;
    options.produce_proof_certificates = true;

    formal_wcet_->configure(options);

    auto proof = formal_wcet_->analyzeFunctionFormally("test_func_cert", code_model_);
    std::string certificate = formal_wcet_->generateProofCertificate(proof);

    EXPECT_FALSE(certificate.empty());
    EXPECT_NE(certificate.find("FORMAL WCET PROOF CERTIFICATE"), std::string::npos);
    EXPECT_NE(certificate.find("test_func_cert"), std::string::npos);
}

TEST_F(FormalWCETAnalysisTest, CrossValidate) {
    auto proofs = formal_wcet_->crossValidate("test_func");

    EXPECT_GE(proofs.size(), 1);

    for (const auto& proof : proofs) {
        EXPECT_TRUE(proof.is_sound);
    }
}

TEST_F(FormalWCETAnalysisTest, HasValidProof) {
    FormalWCETAnalysis::VerificationOptions options;
    options.primary_technique = FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING;

    formal_wcet_->configure(options);

    formal_wcet_->analyzeFunctionFormally("validated_func", code_model_);

    EXPECT_TRUE(formal_wcet_->hasValidProof("validated_func"));
    EXPECT_FALSE(formal_wcet_->hasValidProof("nonexistent_func"));
}

class AutopilotFormalWCETTest : public ::testing::Test {
protected:
    void SetUp() override {
        formal_wcet_ = &FormalWCETAnalysis::getInstance();
    }

    FormalWCETAnalysis* formal_wcet_;
};

TEST_F(AutopilotFormalWCETTest, RegisterFCCConstraints) {
    AutopilotFormalWCET::registerFCCFormalConstraints(*formal_wcet_);

    auto report = formal_wcet_->verifyAllConstraints();
    EXPECT_FALSE(report.all_constraints.empty());

    bool found_fcc_constraint = false;
    for (const auto& constraint : report.all_constraints) {
        if (constraint.id.find("FCC") != std::string::npos) {
            found_fcc_constraint = true;
            break;
        }
    }
    EXPECT_TRUE(found_fcc_constraint);
}

TEST_F(AutopilotFormalWCETTest, RegisterSensorFusionConstraints) {
    AutopilotFormalWCET::registerSensorFusionConstraints(*formal_wcet_);

    auto report = formal_wcet_->verifyAllConstraints();

    bool found_sensor_constraint = false;
    for (const auto& constraint : report.all_constraints) {
        if (constraint.id.find("SIF") != std::string::npos) {
            found_sensor_constraint = true;
            break;
        }
    }
    EXPECT_TRUE(found_sensor_constraint);
}

TEST_F(AutopilotFormalWCETTest, RegisterFEPConstraints) {
    AutopilotFormalWCET::registerFEPConstraints(*formal_wcet_);

    auto report = formal_wcet_->verifyAllConstraints();

    bool found_fep_constraint = false;
    for (const auto& constraint : report.all_constraints) {
        if (constraint.id.find("FEP") != std::string::npos) {
            found_fep_constraint = true;
            EXPECT_EQ(constraint.dal, DevelopmentAssuranceLevel::DAL_A);
            break;
        }
    }
    EXPECT_TRUE(found_fep_constraint);
}

TEST_F(AutopilotFormalWCETTest, RegisterStallProtectionConstraints) {
    AutopilotFormalWCET::registerStallProtectionConstraints(*formal_wcet_);

    auto report = formal_wcet_->verifyAllConstraints();

    bool found_sp_constraint = false;
    for (const auto& constraint : report.all_constraints) {
        if (constraint.id.find("SP") != std::string::npos) {
            found_sp_constraint = true;
            EXPECT_EQ(constraint.dal, DevelopmentAssuranceLevel::DAL_A);
            break;
        }
    }
    EXPECT_TRUE(found_sp_constraint);
}

TEST(FormalWCETTimingRequirements, PR_FCC_01_CycleTime) {
    FormalWCETAnalysis& formal_wcet = FormalWCETAnalysis::getInstance();

    FormalWCETAnalysis::FormalConstraint constraint;
    constraint.id = "PR-FCC-01-FORMAL";
    constraint.type = FormalWCETAnalysis::ConstraintType::EXECUTION_TIME_BOUND;
    constraint.scope = "FlightControlComputer::executeCycle";
    constraint.bound_ns = 20.0 * 1e6;
    constraint.formal_expression = "wcet(executeCycle) <= 20ms";
    constraint.dal = DevelopmentAssuranceLevel::DAL_A;

    formal_wcet.addConstraint(constraint);

    auto assumptions = formal_wcet.getVerificationAssumptions();
    EXPECT_FALSE(assumptions.empty());
}

TEST(FormalWCETTimingRequirements, PR_FCC_02_LoopDelay) {
    FormalWCETAnalysis& formal_wcet = FormalWCETAnalysis::getInstance();

    FormalWCETAnalysis::FormalConstraint constraint;
    constraint.id = "PR-FCC-02-FORMAL";
    constraint.type = FormalWCETAnalysis::ConstraintType::LATENCY_BOUND;
    constraint.scope = "FlightControlComputer";
    constraint.bound_ns = 40.0 * 1e6;
    constraint.formal_expression = "latency(sensor_input, actuator_command) <= 40ms";
    constraint.dal = DevelopmentAssuranceLevel::DAL_A;

    formal_wcet.addConstraint(constraint);

    auto assumptions = formal_wcet.getVerificationAssumptions();
    bool has_timing_assumption = false;
    for (const auto& a : assumptions) {
        if (a.find("execution") != std::string::npos ||
            a.find("timing") != std::string::npos) {
            has_timing_assumption = true;
            break;
        }
    }
    EXPECT_TRUE(has_timing_assumption);
}

TEST(FormalWCETTimingRequirements, PR_FEP_01_ResponseTime) {
    FormalWCETAnalysis& formal_wcet = FormalWCETAnalysis::getInstance();

    FormalWCETAnalysis::FormalConstraint constraint;
    constraint.id = "PR-FEP-01-FORMAL";
    constraint.type = FormalWCETAnalysis::ConstraintType::RESPONSE_TIME_BOUND;
    constraint.scope = "FlightEnvelopeProtection";
    constraint.bound_ns = 200.0 * 1e6;
    constraint.formal_expression = "response_time(envelope_exceedance) <= 200ms";
    constraint.dal = DevelopmentAssuranceLevel::DAL_A;

    formal_wcet.addConstraint(constraint);

    auto assumptions = formal_wcet.getVerificationAssumptions();
    EXPECT_FALSE(assumptions.empty());
}

TEST(FormalWCETTimingRequirements, CR_PT_05_WCETAnalysis) {
    FormalWCETAnalysis& formal_wcet = FormalWCETAnalysis::getInstance();

    FormalWCETAnalysis::VerificationOptions options;
    options.primary_technique = FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING;
    options.produce_proof_certificates = true;
    options.consider_hardware_model = false;
    options.timeout_seconds = 300.0;

    formal_wcet.configure(options);

    auto report = formal_wcet.verifyAllConstraints();

    EXPECT_FALSE(report.verification_assumptions.empty());
}

} // namespace testing
} // namespace ap
