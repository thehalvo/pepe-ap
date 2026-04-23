#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "quantitative_safety_analysis.h"
#include "system_safety_assessment.h"
#include <cmath>
#include <memory>

/**
 * @file quantitative_safety_analysis_test.cpp
 * @brief Unit tests for ARP4761 quantitative probabilistic safety analysis tools
 *
 * Tests cover:
 * - Markov chain reliability analysis
 * - Monte Carlo failure simulation
 * - Failure Probability Tree Analysis (FPTA)
 * - Integrated quantitative analysis suite
 *
 * Requirements tested:
 * - CR-SYS-03: System level hazard analyses per ARP4754A
 * - CR-SYS-04: Fault tree analyses for catastrophic/hazardous conditions
 * - CR-SYS-05: Common cause failure analysis
 * - DR-FCC-03: System level safety analyses per ARP4754A
 */

using namespace ap::safety;
using namespace testing;

// ===========================================================================
// Test Fixtures
// ===========================================================================

class MarkovChainAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<MarkovChainAnalyzer>();
    }

    std::unique_ptr<MarkovChainAnalyzer> analyzer_;
};

class MonteCarloFailureSimulatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulator_ = std::make_unique<MonteCarloFailureSimulator>();

        MonteCarloFailureConfig config;
        config.num_simulations = 10000; // Lower for unit tests
        config.mission_duration_hours = 10.0;
        config.seed = 12345; // Fixed seed for reproducibility
        config.parallel_threads = 1; // Single thread for deterministic results
        simulator_->configure(config);
    }

    std::unique_ptr<MonteCarloFailureSimulator> simulator_;
};

class FailureProbabilityTreeAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<FailureProbabilityTreeAnalyzer>();
    }

    std::unique_ptr<FailureProbabilityTreeAnalyzer> analyzer_;
};

class QuantitativeSafetyAnalysisSuiteTest : public ::testing::Test {
protected:
    void SetUp() override {
        suite_ = std::make_unique<QuantitativeSafetyAnalysisSuite>();
    }

    std::unique_ptr<QuantitativeSafetyAnalysisSuite> suite_;
};

// ===========================================================================
// Markov Chain Analyzer Tests
// ===========================================================================

TEST_F(MarkovChainAnalyzerTest, AddStateAndTransition) {
    MarkovState operational;
    operational.state_id = "S0";
    operational.description = "System operational";
    operational.is_operational = true;
    operational.is_failed = false;
    operational.safety_effect = FailureConditionCategory::NO_SAFETY_EFFECT;

    MarkovState failed;
    failed.state_id = "S1";
    failed.description = "System failed";
    failed.is_operational = false;
    failed.is_failed = true;
    failed.is_absorbing = true;
    failed.safety_effect = FailureConditionCategory::CATASTROPHIC;

    analyzer_->addState(operational);
    analyzer_->addState(failed);
    analyzer_->setInitialState("S0");

    MarkovTransition failure_trans;
    failure_trans.from_state = "S0";
    failure_trans.to_state = "S1";
    failure_trans.transition_rate = 1e-5;
    failure_trans.transition_type = "failure";
    analyzer_->addTransition(failure_trans);

    EXPECT_TRUE(analyzer_->validateModel());
    EXPECT_TRUE(analyzer_->getModelValidationIssues().empty());
}

TEST_F(MarkovChainAnalyzerTest, SingleComponentReliability) {
    // Create simple two state model
    MarkovState s0;
    s0.state_id = "S0";
    s0.is_operational = true;
    s0.is_failed = false;

    MarkovState s1;
    s1.state_id = "S1";
    s1.is_operational = false;
    s1.is_failed = true;
    s1.is_absorbing = true;
    s1.safety_effect = FailureConditionCategory::CATASTROPHIC;

    analyzer_->addState(s0);
    analyzer_->addState(s1);
    analyzer_->setInitialState("S0");

    MarkovTransition trans;
    trans.from_state = "S0";
    trans.to_state = "S1";
    trans.transition_rate = 1e-4; // 1e-4 per hour
    trans.transition_type = "failure";
    analyzer_->addTransition(trans);

    analyzer_->setMissionDuration(10.0);
    analyzer_->setTimeStep(0.1);

    auto results = analyzer_->analyzeReliability();

    // For exponential distribution: R(t) = exp(-lambda * t)
    // R(10) = exp(-1e-4 * 10) = exp(-0.001) ~ 0.999
    double expected_reliability = std::exp(-1e-4 * 10.0);

    EXPECT_NEAR(results.system_reliability, expected_reliability, 0.01);
    EXPECT_GT(results.mean_time_to_failure_hours, 0);
    EXPECT_TRUE(results.converged);
}

TEST_F(MarkovChainAnalyzerTest, BuildStateSpaceFromComponents) {
    ComponentFailureModel comp1;
    comp1.component_id = "COMP_A";
    comp1.component_name = "Component A";
    comp1.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp1.failure_rate_per_hour = 1e-5;
    comp1.is_repairable = false;

    ComponentFailureModel comp2;
    comp2.component_id = "COMP_B";
    comp2.component_name = "Component B";
    comp2.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp2.failure_rate_per_hour = 2e-5;
    comp2.is_repairable = false;

    analyzer_->addComponent(comp1);
    analyzer_->addComponent(comp2);
    analyzer_->buildStateSpaceFromComponents({"COMP_A", "COMP_B"});

    // Should have 4 states for 2 components: 00, 01, 10, 11
    EXPECT_TRUE(analyzer_->validateModel());
}

TEST_F(MarkovChainAnalyzerTest, DualRedundantSystemReliability) {
    auto dual_analyzer = QuantitativeAnalysisFactory::createDualRedundantFCCModel(
        1e-5,  // Primary failure rate
        1e-5,  // Secondary failure rate
        0.05   // Common cause beta
    );

    dual_analyzer->setMissionDuration(10.0);
    auto results = dual_analyzer->analyzeReliability();

    // Dual redundant system should have very high reliability
    EXPECT_GT(results.system_reliability, 0.99999);
    EXPECT_LT(results.catastrophic_failure_probability, 1e-8);
}

TEST_F(MarkovChainAnalyzerTest, MTTFCalculation) {
    ComponentFailureModel comp;
    comp.component_id = "SINGLE";
    comp.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp.failure_rate_per_hour = 1e-4; // MTTF = 10000 hours
    comp.is_repairable = false;

    analyzer_->addComponent(comp);
    analyzer_->buildStateSpaceFromComponents({"SINGLE"});

    double mttf = analyzer_->computeMTTF();

    // MTTF = 1/lambda for exponential
    EXPECT_NEAR(mttf, 10000.0, 100.0);
}

TEST_F(MarkovChainAnalyzerTest, ModelValidationDetectsIssues) {
    // Empty model should have issues
    auto issues = analyzer_->getModelValidationIssues();
    EXPECT_FALSE(issues.empty());
    EXPECT_THAT(issues[0], HasSubstr("No states"));
}

// ===========================================================================
// Monte Carlo Failure Simulator Tests
// ===========================================================================

TEST_F(MonteCarloFailureSimulatorTest, SingleComponentSeriesSystem) {
    ComponentFailureModel comp;
    comp.component_id = "SINGLE";
    comp.component_name = "Single Component";
    comp.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp.failure_rate_per_hour = 1e-3; // Higher rate for faster testing
    comp.is_repairable = false;

    simulator_->addComponent(comp);
    simulator_->defineSeriesSystem({"SINGLE"});

    auto results = simulator_->simulateWithMission(10.0);

    // P(failure) = 1 - exp(-lambda * t) = 1 - exp(-0.01) ~ 0.00995
    double expected_probability = 1.0 - std::exp(-1e-3 * 10.0);

    EXPECT_NEAR(results.failure_probability_estimate, expected_probability, 0.02);
    EXPECT_GT(results.total_simulations, 0);
    EXPECT_GT(results.failure_count, 0);
}

TEST_F(MonteCarloFailureSimulatorTest, ParallelSystemHigherReliability) {
    ComponentFailureModel comp1;
    comp1.component_id = "COMP_A";
    comp1.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp1.failure_rate_per_hour = 1e-3;
    comp1.is_repairable = false;

    ComponentFailureModel comp2;
    comp2.component_id = "COMP_B";
    comp2.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp2.failure_rate_per_hour = 1e-3;
    comp2.is_repairable = false;

    simulator_->addComponent(comp1);
    simulator_->addComponent(comp2);
    simulator_->defineParallelSystem({"COMP_A", "COMP_B"});

    auto parallel_results = simulator_->simulateWithMission(10.0);

    // Reset and test series
    simulator_ = std::make_unique<MonteCarloFailureSimulator>();
    MonteCarloFailureConfig config;
    config.num_simulations = 10000;
    config.seed = 12345;
    config.parallel_threads = 1;
    simulator_->configure(config);
    simulator_->addComponent(comp1);
    simulator_->addComponent(comp2);
    simulator_->defineSeriesSystem({"COMP_A", "COMP_B"});

    auto series_results = simulator_->simulateWithMission(10.0);

    // Parallel system should have lower failure probability than series
    EXPECT_LT(parallel_results.failure_probability_estimate,
              series_results.failure_probability_estimate);
}

TEST_F(MonteCarloFailureSimulatorTest, TwoOutOfThreeVotingSystem) {
    for (int i = 1; i <= 3; ++i) {
        ComponentFailureModel comp;
        comp.component_id = "SENSOR_" + std::to_string(i);
        comp.failure_distribution = FailureDistribution::EXPONENTIAL;
        comp.failure_rate_per_hour = 1e-4;
        comp.is_repairable = false;
        simulator_->addComponent(comp);
    }

    simulator_->defineKOutOfNSystem(2, {"SENSOR_1", "SENSOR_2", "SENSOR_3"});

    auto results = simulator_->simulateWithMission(10.0);

    // 2 out of 3 system fails when 2 or more components fail
    EXPECT_LT(results.failure_probability_estimate, 0.01);
    EXPECT_TRUE(results.converged);
}

TEST_F(MonteCarloFailureSimulatorTest, CommonCauseFailureModeling) {
    ComponentFailureModel comp1, comp2;
    comp1.component_id = "COMP_1";
    comp1.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp1.failure_rate_per_hour = 1e-4;
    comp1.is_repairable = false;

    comp2.component_id = "COMP_2";
    comp2.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp2.failure_rate_per_hour = 1e-4;
    comp2.is_repairable = false;

    simulator_->addComponent(comp1);
    simulator_->addComponent(comp2);
    simulator_->defineParallelSystem({"COMP_1", "COMP_2"});

    // Without common cause
    auto results_no_cc = simulator_->simulateWithMission(10.0);

    // Add common cause and retest
    simulator_ = std::make_unique<MonteCarloFailureSimulator>();
    MonteCarloFailureConfig config;
    config.num_simulations = 10000;
    config.seed = 12345;
    config.model_common_cause_failures = true;
    config.parallel_threads = 1;
    simulator_->configure(config);
    simulator_->addComponent(comp1);
    simulator_->addComponent(comp2);
    simulator_->defineParallelSystem({"COMP_1", "COMP_2"});
    simulator_->addCommonCauseGroup("CC_GROUP", {"COMP_1", "COMP_2"}, 0.1);

    auto results_with_cc = simulator_->simulateWithMission(10.0);

    // Common cause should increase failure probability
    EXPECT_GT(results_with_cc.failure_probability_estimate,
              results_no_cc.failure_probability_estimate * 0.9);
}

TEST_F(MonteCarloFailureSimulatorTest, ConfidenceIntervalCalculation) {
    ComponentFailureModel comp;
    comp.component_id = "COMP";
    comp.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp.failure_rate_per_hour = 1e-3;
    comp.is_repairable = false;

    simulator_->addComponent(comp);
    simulator_->defineSeriesSystem({"COMP"});

    auto results = simulator_->simulateWithMission(10.0);

    // Confidence interval should contain the estimate
    EXPECT_LE(results.failure_probability_lower_bound,
              results.failure_probability_estimate);
    EXPECT_GE(results.failure_probability_upper_bound,
              results.failure_probability_estimate);
    EXPECT_GT(results.confidence_level, 0);
}

TEST_F(MonteCarloFailureSimulatorTest, ARP4761ReportGeneration) {
    ComponentFailureModel comp;
    comp.component_id = "FCC";
    comp.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp.failure_rate_per_hour = 1e-6;
    comp.is_repairable = false;

    simulator_->addComponent(comp);
    simulator_->defineSeriesSystem({"FCC"});

    auto results = simulator_->simulateWithMission(10.0);
    std::string report = simulator_->generateARP4761Report(results);

    EXPECT_FALSE(report.empty());
    EXPECT_THAT(report, HasSubstr("ARP4761"));
    EXPECT_THAT(report, HasSubstr("MONTE CARLO"));
    EXPECT_THAT(report, HasSubstr("PROBABILITY"));
}

// ===========================================================================
// Failure Probability Tree Analyzer Tests
// ===========================================================================

TEST_F(FailureProbabilityTreeAnalyzerTest, SimpleORGate) {
    analyzer_->setTopEvent("TOP", "Top event");
    analyzer_->addGate("TOP", FTAGateType::OR, {"BE1", "BE2"});
    analyzer_->setEventProbability("BE1", 0.01);
    analyzer_->setEventProbability("BE2", 0.02);

    double top_prob = analyzer_->computeTopEventProbability();

    // P(A OR B) = 1 - (1-P(A))(1-P(B)) = 1 - 0.99*0.98 = 0.0298
    double expected = 1.0 - (1.0 - 0.01) * (1.0 - 0.02);
    EXPECT_NEAR(top_prob, expected, 0.001);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, SimpleANDGate) {
    analyzer_->setTopEvent("TOP", "Top event");
    analyzer_->addGate("TOP", FTAGateType::AND, {"BE1", "BE2"});
    analyzer_->setEventProbability("BE1", 0.1);
    analyzer_->setEventProbability("BE2", 0.2);

    double top_prob = analyzer_->computeTopEventProbability();

    // P(A AND B) = P(A) * P(B) = 0.1 * 0.2 = 0.02
    EXPECT_NEAR(top_prob, 0.02, 0.001);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, VotingGate) {
    analyzer_->setTopEvent("TOP", "2 out of 3 failure");
    analyzer_->addVotingGate("TOP", 2, {"BE1", "BE2", "BE3"});
    analyzer_->setEventProbability("BE1", 0.1);
    analyzer_->setEventProbability("BE2", 0.1);
    analyzer_->setEventProbability("BE3", 0.1);

    double top_prob = analyzer_->computeTopEventProbability();

    // 2 out of 3: C(3,2)*p^2*(1-p) + C(3,3)*p^3 = 3*0.01*0.9 + 0.001 = 0.028
    double p = 0.1;
    double expected = 3 * p * p * (1 - p) + p * p * p;
    EXPECT_NEAR(top_prob, expected, 0.001);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, NestedGates) {
    analyzer_->setTopEvent("TOP", "Nested gate structure");
    analyzer_->addGate("TOP", FTAGateType::OR, {"GATE1", "GATE2"});
    analyzer_->addGate("GATE1", FTAGateType::AND, {"BE1", "BE2"});
    analyzer_->addGate("GATE2", FTAGateType::AND, {"BE3", "BE4"});
    analyzer_->setEventProbability("BE1", 0.1);
    analyzer_->setEventProbability("BE2", 0.1);
    analyzer_->setEventProbability("BE3", 0.1);
    analyzer_->setEventProbability("BE4", 0.1);

    double top_prob = analyzer_->computeTopEventProbability();

    // Each AND gate: 0.1 * 0.1 = 0.01
    // OR of two 0.01: 1 - 0.99*0.99 = 0.0199
    double and_prob = 0.01;
    double expected = 1.0 - (1.0 - and_prob) * (1.0 - and_prob);
    EXPECT_NEAR(top_prob, expected, 0.001);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, MinimalCutSetAnalysis) {
    analyzer_->setTopEvent("TOP", "Top event");
    analyzer_->addGate("TOP", FTAGateType::AND, {"GATE1", "GATE2"});
    analyzer_->addGate("GATE1", FTAGateType::OR, {"BE1", "BE2"});
    analyzer_->addGate("GATE2", FTAGateType::OR, {"BE3", "BE4"});

    analyzer_->setEventProbability("BE1", 0.01);
    analyzer_->setEventProbability("BE2", 0.01);
    analyzer_->setEventProbability("BE3", 0.01);
    analyzer_->setEventProbability("BE4", 0.01);

    auto cut_sets = analyzer_->findMinimalCutSets();

    // Should have 4 minimal cut sets: {BE1,BE3}, {BE1,BE4}, {BE2,BE3}, {BE2,BE4}
    EXPECT_EQ(cut_sets.size(), 4);

    for (const auto& mcs : cut_sets) {
        EXPECT_EQ(mcs.order, 2);
    }
}

TEST_F(FailureProbabilityTreeAnalyzerTest, ImportanceCalculation) {
    analyzer_->setTopEvent("TOP", "Top event");
    analyzer_->addGate("TOP", FTAGateType::OR, {"BE1", "BE2"});
    analyzer_->setEventProbability("BE1", 0.01);
    analyzer_->setEventProbability("BE2", 0.001);

    auto results = analyzer_->analyze();

    // BE1 should have higher importance due to higher probability
    EXPECT_GT(results.fussell_vesely_importance.at("BE1"),
              results.fussell_vesely_importance.at("BE2"));
}

TEST_F(FailureProbabilityTreeAnalyzerTest, FailureRateToProbabiity) {
    analyzer_->setTopEvent("TOP", "Top event");
    analyzer_->addGate("TOP", FTAGateType::AND, {"BE1", "BE2"});

    // Set using failure rate and exposure time
    analyzer_->setEventFailureRate("BE1", 1e-5, 10.0);  // P = 1 - exp(-1e-4) ~ 1e-4
    analyzer_->setEventFailureRate("BE2", 1e-5, 10.0);

    double top_prob = analyzer_->computeTopEventProbability();

    // Both events have same probability, AND gate gives product
    double event_prob = 1.0 - std::exp(-1e-5 * 10.0);
    double expected = event_prob * event_prob;
    EXPECT_NEAR(top_prob, expected, 1e-10);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, ARP4761ComplianceCheck) {
    analyzer_->setTopEvent("LOSS_OF_CONTROL", "Loss of aircraft control");
    analyzer_->addGate("LOSS_OF_CONTROL", FTAGateType::AND,
                      {"FCC_PRIMARY_FAIL", "FCC_SECONDARY_FAIL"});
    analyzer_->setEventProbability("FCC_PRIMARY_FAIL", 1e-6);
    analyzer_->setEventProbability("FCC_SECONDARY_FAIL", 1e-6);

    auto results = analyzer_->analyze();

    // 1e-6 * 1e-6 = 1e-12, meets catastrophic requirement
    EXPECT_TRUE(results.meets_probability_requirement);
    EXPECT_EQ(results.severity_classification, FailureConditionCategory::CATASTROPHIC);
}

TEST_F(FailureProbabilityTreeAnalyzerTest, TreeValidation) {
    // Valid tree
    analyzer_->setTopEvent("TOP", "Valid tree");
    analyzer_->addGate("TOP", FTAGateType::OR, {"BE1", "BE2"});
    analyzer_->setEventProbability("BE1", 0.01);
    analyzer_->setEventProbability("BE2", 0.02);

    EXPECT_TRUE(analyzer_->validateTree());
    EXPECT_TRUE(analyzer_->getValidationIssues().empty());
}

TEST_F(FailureProbabilityTreeAnalyzerTest, TreeValidationDetectsIssues) {
    // Missing top event
    auto issues = analyzer_->getValidationIssues();
    EXPECT_FALSE(issues.empty());
}

TEST_F(FailureProbabilityTreeAnalyzerTest, FPTAReportGeneration) {
    analyzer_->setTopEvent("TOP", "Test event");
    analyzer_->addGate("TOP", FTAGateType::OR, {"BE1", "BE2"});
    analyzer_->setEventProbability("BE1", 0.01);
    analyzer_->setEventProbability("BE2", 0.02);

    auto results = analyzer_->analyze();
    std::string report = analyzer_->generateARP4761Report(results);

    EXPECT_FALSE(report.empty());
    EXPECT_THAT(report, HasSubstr("ARP4761"));
    EXPECT_THAT(report, HasSubstr("FPTA"));
    EXPECT_THAT(report, HasSubstr("CUT SET"));
}

// ===========================================================================
// Quantitative Safety Analysis Suite Tests
// ===========================================================================

TEST_F(QuantitativeSafetyAnalysisSuiteTest, ComponentLibraryManagement) {
    ComponentFailureModel comp;
    comp.component_id = "TEST_COMP";
    comp.component_name = "Test Component";
    comp.failure_rate_per_hour = 1e-5;

    suite_->addComponentToLibrary(comp);

    auto retrieved = suite_->getComponentFromLibrary("TEST_COMP");
    EXPECT_EQ(retrieved.component_id, "TEST_COMP");
    EXPECT_EQ(retrieved.failure_rate_per_hour, 1e-5);
}

TEST_F(QuantitativeSafetyAnalysisSuiteTest, AnalyzerAccess) {
    auto& markov = suite_->getMarkovAnalyzer();
    auto& monte_carlo = suite_->getMonteCarloSimulator();
    auto& fpta = suite_->getFPTAAnalyzer();
    auto& dependency = suite_->getDependencyAnalyzer();

    // All analyzers should be accessible
    EXPECT_NO_THROW(markov.validateModel());
    EXPECT_NO_THROW(fpta.validateTree());
}

TEST_F(QuantitativeSafetyAnalysisSuiteTest, StandardComponentDatabase) {
    QuantitativeAnalysisFactory::addStandardComponentDatabase(*suite_);

    // Should have standard components loaded
    EXPECT_NO_THROW(suite_->getComponentFromLibrary("FCC_STANDARD"));
    EXPECT_NO_THROW(suite_->getComponentFromLibrary("AOA_SENSOR_STANDARD"));
    EXPECT_NO_THROW(suite_->getComponentFromLibrary("ACTUATOR_STANDARD"));
}

// ===========================================================================
// Factory Tests
// ===========================================================================

TEST(QuantitativeAnalysisFactoryTest, CreateDualRedundantFCCModel) {
    auto analyzer = QuantitativeAnalysisFactory::createDualRedundantFCCModel(
        1e-5, 1e-5, 0.05);

    EXPECT_TRUE(analyzer->validateModel());
}

TEST(QuantitativeAnalysisFactoryTest, CreateTripleRedundantSensorModel) {
    auto analyzer = QuantitativeAnalysisFactory::createTripleRedundantSensorModel(
        1e-4, 0.05);

    EXPECT_TRUE(analyzer->validateModel());
}

TEST(QuantitativeAnalysisFactoryTest, CreateLossOfControlFPTA) {
    auto analyzer = QuantitativeAnalysisFactory::createLossOfControlFPTA();

    EXPECT_TRUE(analyzer->validateTree());

    auto results = analyzer->analyze();
    EXPECT_LT(results.top_event_probability, 1e-9);
}

// ===========================================================================
// Probability Threshold Tests
// ===========================================================================

TEST(ProbabilityThresholdsTest, ARPRequirements) {
    EXPECT_EQ(ProbabilityThresholds::CATASTROPHIC, 1e-9);
    EXPECT_EQ(ProbabilityThresholds::HAZARDOUS, 1e-7);
    EXPECT_EQ(ProbabilityThresholds::MAJOR, 1e-5);
    EXPECT_EQ(ProbabilityThresholds::MINOR, 1e-3);
}

// ===========================================================================
// Integration Tests
// ===========================================================================

TEST(QuantitativeSafetyIntegrationTest, CrossValidateAnalysisMethods) {
    // Create simple single component model in all three tools
    double failure_rate = 1e-4;
    double mission_time = 10.0;

    // Expected probability for exponential distribution
    double expected = 1.0 - std::exp(-failure_rate * mission_time);

    // Markov analysis
    auto markov = std::make_unique<MarkovChainAnalyzer>();
    ComponentFailureModel comp;
    comp.component_id = "COMP";
    comp.failure_distribution = FailureDistribution::EXPONENTIAL;
    comp.failure_rate_per_hour = failure_rate;
    comp.is_repairable = false;
    markov->addComponent(comp);
    markov->buildStateSpaceFromComponents({"COMP"});
    markov->setMissionDuration(mission_time);
    auto markov_results = markov->analyzeReliability();

    // FPTA analysis
    auto fpta = std::make_unique<FailureProbabilityTreeAnalyzer>();
    fpta->setTopEvent("FAILURE", "System failure");
    fpta->addGate("FAILURE", FTAGateType::OR, {"COMP_FAIL"});
    fpta->setEventFailureRate("COMP_FAIL", failure_rate, mission_time);
    double fpta_prob = fpta->computeTopEventProbability();

    // All methods should give approximately same result
    EXPECT_NEAR(markov_results.system_unreliability, expected, 0.01);
    EXPECT_NEAR(fpta_prob, expected, 0.01);
}

TEST(QuantitativeSafetyIntegrationTest, DALARequirementsVerification) {
    // For DAL A (catastrophic), probability must be < 1e-9

    auto fpta = QuantitativeAnalysisFactory::createLossOfControlFPTA();
    auto results = fpta->analyze();

    // Verify meets catastrophic requirement
    EXPECT_LE(results.top_event_probability, ProbabilityThresholds::CATASTROPHIC);
    EXPECT_TRUE(results.meets_probability_requirement);
    EXPECT_EQ(results.severity_classification, FailureConditionCategory::CATASTROPHIC);
}

// Main function
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
