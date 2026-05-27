/**
 * @file fault_tree_analysis_generator_test.cpp
 * @brief Unit tests for FaultTreeAnalysisGenerator
 *
 * Tests the formal FTA generator for DO-178C/ARP4761 certification per CR-SYS-04.
 */

#include <gtest/gtest.h>
#include "fault_tree_analysis_generator.h"
#include <cmath>
#include <fstream>
#include <filesystem>

using namespace fta;

class FaultTreeAnalysisGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        fta_ = std::make_unique<FaultTreeAnalysisGenerator>("Test System");
    }

    void TearDown() override {
        fta_.reset();
    }

    void buildSimpleOrTree() {
        fta_->setTopEvent("TOP", "Top Event", "Test top event", GateType::OR);

        BasicEvent be1;
        be1.event_id = "BE1";
        be1.name = "Basic Event 1";
        be1.probability = 0.01;
        fta_->addBasicEvent(be1);

        BasicEvent be2;
        be2.event_id = "BE2";
        be2.name = "Basic Event 2";
        be2.probability = 0.02;
        fta_->addBasicEvent(be2);

        fta_->setGateInputs("TOP", {"BE1", "BE2"});
    }

    void buildSimpleAndTree() {
        fta_->setTopEvent("TOP", "Top Event", "Test top event", GateType::AND);

        BasicEvent be1;
        be1.event_id = "BE1";
        be1.name = "Basic Event 1";
        be1.probability = 0.01;
        fta_->addBasicEvent(be1);

        BasicEvent be2;
        be2.event_id = "BE2";
        be2.name = "Basic Event 2";
        be2.probability = 0.02;
        fta_->addBasicEvent(be2);

        fta_->setGateInputs("TOP", {"BE1", "BE2"});
    }

    void buildTwoLevelTree() {
        fta_->setTopEvent("TOP", "Top Event", "Top level event", GateType::OR);

        GateEvent int1;
        int1.event_id = "INT1";
        int1.name = "Intermediate 1";
        int1.event_type = EventType::INTERMEDIATE;
        int1.gate_type = GateType::AND;
        fta_->addGateEvent(int1);

        GateEvent int2;
        int2.event_id = "INT2";
        int2.name = "Intermediate 2";
        int2.event_type = EventType::INTERMEDIATE;
        int2.gate_type = GateType::AND;
        fta_->addGateEvent(int2);

        fta_->setGateInputs("TOP", {"INT1", "INT2"});

        BasicEvent be1;
        be1.event_id = "BE1";
        be1.name = "Basic Event 1";
        be1.probability = 0.01;
        fta_->addBasicEvent(be1);

        BasicEvent be2;
        be2.event_id = "BE2";
        be2.name = "Basic Event 2";
        be2.probability = 0.01;
        fta_->addBasicEvent(be2);

        BasicEvent be3;
        be3.event_id = "BE3";
        be3.name = "Basic Event 3";
        be3.probability = 0.01;
        fta_->addBasicEvent(be3);

        BasicEvent be4;
        be4.event_id = "BE4";
        be4.name = "Basic Event 4";
        be4.probability = 0.01;
        fta_->addBasicEvent(be4);

        fta_->setGateInputs("INT1", {"BE1", "BE2"});
        fta_->setGateInputs("INT2", {"BE3", "BE4"});
    }

    std::unique_ptr<FaultTreeAnalysisGenerator> fta_;
};

TEST_F(FaultTreeAnalysisGeneratorTest, Constructor) {
    EXPECT_EQ(fta_->getSystemName(), "Test System");
    EXPECT_EQ(fta_->getBasicEventCount(), 0);
    EXPECT_EQ(fta_->getGateEventCount(), 0);
}

TEST_F(FaultTreeAnalysisGeneratorTest, SetTopEvent) {
    fta_->setTopEvent("TOP_001", "Loss of Control", "Complete loss of system control", GateType::OR);

    EXPECT_EQ(fta_->getGateEventCount(), 1);
    auto gate_ids = fta_->getGateEventIds();
    EXPECT_EQ(gate_ids.size(), 1);
    EXPECT_EQ(gate_ids[0], "TOP_001");
}

TEST_F(FaultTreeAnalysisGeneratorTest, AddBasicEvent) {
    BasicEvent be;
    be.event_id = "BE_001";
    be.name = "Hardware Failure";
    be.description = "Primary hardware component failure";
    be.probability = 1e-5;
    be.data_source = "Industry data";

    fta_->addBasicEvent(be);

    EXPECT_EQ(fta_->getBasicEventCount(), 1);
    auto basic_ids = fta_->getBasicEventIds();
    EXPECT_EQ(basic_ids.size(), 1);
    EXPECT_EQ(basic_ids[0], "BE_001");
}

TEST_F(FaultTreeAnalysisGeneratorTest, SimpleOrGateCutSets) {
    buildSimpleOrTree();

    auto cut_sets = fta_->findMinimalCutSets();

    EXPECT_EQ(cut_sets.size(), 2);
    for (const auto& mcs : cut_sets) {
        EXPECT_EQ(mcs.order, 1);
        EXPECT_TRUE(mcs.is_single_point_failure);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, SimpleAndGateCutSets) {
    buildSimpleAndTree();

    auto cut_sets = fta_->findMinimalCutSets();

    EXPECT_EQ(cut_sets.size(), 1);
    EXPECT_EQ(cut_sets[0].order, 2);
    EXPECT_FALSE(cut_sets[0].is_single_point_failure);
    EXPECT_EQ(cut_sets[0].basic_events.size(), 2);
}

TEST_F(FaultTreeAnalysisGeneratorTest, TwoLevelTreeCutSets) {
    buildTwoLevelTree();

    auto cut_sets = fta_->findMinimalCutSets();

    EXPECT_EQ(cut_sets.size(), 2);
    for (const auto& mcs : cut_sets) {
        EXPECT_EQ(mcs.order, 2);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, OrGateProbability) {
    buildSimpleOrTree();

    double prob = fta_->computeTopEventProbability();

    double expected = 1.0 - (1.0 - 0.01) * (1.0 - 0.02);
    EXPECT_NEAR(prob, expected, 1e-10);
}

TEST_F(FaultTreeAnalysisGeneratorTest, AndGateProbability) {
    buildSimpleAndTree();

    double prob = fta_->computeTopEventProbability();

    double expected = 0.01 * 0.02;
    EXPECT_NEAR(prob, expected, 1e-10);
}

TEST_F(FaultTreeAnalysisGeneratorTest, TwoLevelProbability) {
    buildTwoLevelTree();

    double prob = fta_->computeTopEventProbabilityRareEvent();

    double int1_prob = 0.01 * 0.01;
    double int2_prob = 0.01 * 0.01;
    double expected = int1_prob + int2_prob;
    EXPECT_NEAR(prob, expected, 1e-10);
}

TEST_F(FaultTreeAnalysisGeneratorTest, VotingGateCutSets) {
    fta_->clear();
    fta_->setSystemName("Voting Test");

    GateEvent top;
    top.event_id = "TOP";
    top.name = "Voting Gate";
    top.description = "2 of 3 voting gate test";
    top.event_type = EventType::TOP;
    top.gate_type = GateType::VOTING;
    top.voting_k = 2;
    top.voting_n = 3;
    fta_->addGateEvent(top);

    BasicEvent be1, be2, be3;
    be1.event_id = "BE1";
    be1.name = "Event 1";
    be1.probability = 0.1;
    be2.event_id = "BE2";
    be2.name = "Event 2";
    be2.probability = 0.1;
    be3.event_id = "BE3";
    be3.name = "Event 3";
    be3.probability = 0.1;

    fta_->addBasicEvent(be1);
    fta_->addBasicEvent(be2);
    fta_->addBasicEvent(be3);

    fta_->setGateInputs("TOP", {"BE1", "BE2", "BE3"});

    auto cut_sets = fta_->findMinimalCutSets();

    EXPECT_EQ(cut_sets.size(), 3);
    for (const auto& mcs : cut_sets) {
        EXPECT_EQ(mcs.order, 2);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, CutSetAbsorption) {
    fta_->setTopEvent("TOP", "Absorption Test", "Test minimal cut set absorption", GateType::OR);

    GateEvent int1;
    int1.event_id = "INT1";
    int1.name = "Intermediate";
    int1.event_type = EventType::INTERMEDIATE;
    int1.gate_type = GateType::AND;
    fta_->addGateEvent(int1);

    BasicEvent be1, be2;
    be1.event_id = "BE1";
    be1.name = "Event 1";
    be1.probability = 0.01;
    be2.event_id = "BE2";
    be2.name = "Event 2";
    be2.probability = 0.01;

    fta_->addBasicEvent(be1);
    fta_->addBasicEvent(be2);

    fta_->setGateInputs("TOP", {"INT1", "BE1"});
    fta_->setGateInputs("INT1", {"BE1", "BE2"});

    auto cut_sets = fta_->findMinimalCutSets();

    EXPECT_EQ(cut_sets.size(), 1);
    EXPECT_EQ(cut_sets[0].order, 1);
    EXPECT_EQ(cut_sets[0].basic_events[0], "BE1");
}

TEST_F(FaultTreeAnalysisGeneratorTest, ImportanceMeasures) {
    buildTwoLevelTree();

    auto measures = fta_->computeImportanceMeasures();

    EXPECT_EQ(measures.size(), 4);

    for (const auto& [event_id, im] : measures) {
        EXPECT_GE(im.fussell_vesely, 0.0);
        EXPECT_LE(im.fussell_vesely, 1.0);
        EXPECT_GE(im.birnbaum, 0.0);
        EXPECT_GE(im.risk_achievement_worth, 1.0);
        EXPECT_GE(im.risk_reduction_worth, 1.0);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, EventRanking) {
    buildTwoLevelTree();

    auto ranked = fta_->rankBasicEventsByImportance();

    EXPECT_EQ(ranked.size(), 4);

    for (size_t i = 1; i < ranked.size(); ++i) {
        EXPECT_GE(ranked[i-1].second, ranked[i].second);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, SeverityRequirements) {
    fta_->setSeverityCategory(SeverityCategory::CATASTROPHIC);
    auto results = fta_->analyze();
    EXPECT_NEAR(results.probability_requirement, 1e-9, 1e-15);

    fta_->setSeverityCategory(SeverityCategory::HAZARDOUS);
    results = fta_->analyze();
    EXPECT_NEAR(results.probability_requirement, 1e-7, 1e-13);

    fta_->setSeverityCategory(SeverityCategory::MAJOR);
    results = fta_->analyze();
    EXPECT_NEAR(results.probability_requirement, 1e-5, 1e-11);
}

TEST_F(FaultTreeAnalysisGeneratorTest, ComplianceCheck) {
    buildSimpleAndTree();
    fta_->setSeverityCategory(SeverityCategory::CATASTROPHIC);

    auto results = fta_->analyze();

    double prob = 0.01 * 0.02;
    if (prob <= 1e-9) {
        EXPECT_TRUE(results.meets_requirement);
    } else {
        EXPECT_FALSE(results.meets_requirement);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, Traceability) {
    buildSimpleOrTree();

    fta_->linkEventToHazard("TOP", "HAZ-001");
    fta_->linkEventToHazard("BE1", "HAZ-002");
    fta_->linkEventToRequirement("TOP", "SR-FCC-01");
    fta_->linkEventToRequirement("BE1", "FR-FCC-02");

    auto results = fta_->analyze();

    EXPECT_GE(results.traced_hazards.size(), 1);
    EXPECT_GE(results.traced_requirements.size(), 1);
}

TEST_F(FaultTreeAnalysisGeneratorTest, CommonCauseGroup) {
    fta_->setTopEvent("TOP", "CCF Test", "Common cause failure test", GateType::AND);

    BasicEvent be1, be2;
    be1.event_id = "BE1";
    be1.name = "Component 1";
    be1.probability = 0.01;
    be2.event_id = "BE2";
    be2.name = "Component 2";
    be2.probability = 0.01;

    fta_->addBasicEvent(be1);
    fta_->addBasicEvent(be2);
    fta_->setGateInputs("TOP", {"BE1", "BE2"});

    fta_->addCommonCauseGroup("CCG1", {"BE1", "BE2"}, 0.1);

    auto results = fta_->analyze();

    EXPECT_GT(results.common_cause_fraction, 0.0);
}

TEST_F(FaultTreeAnalysisGeneratorTest, ValidationErrors) {
    auto errors = fta_->getValidationErrors();
    EXPECT_FALSE(errors.empty());

    fta_->setTopEvent("TOP", "Test", "Test", GateType::OR);

    BasicEvent be;
    be.event_id = "BE1";
    be.probability = 0.01;
    fta_->addBasicEvent(be);

    fta_->setGateInputs("TOP", {"BE1", "NONEXISTENT"});

    errors = fta_->getValidationErrors();
    EXPECT_FALSE(errors.empty());
}

TEST_F(FaultTreeAnalysisGeneratorTest, GenerateSVG) {
    buildTwoLevelTree();

    std::string svg = fta_->generateFaultTreeSVG();

    EXPECT_FALSE(svg.empty());
    EXPECT_NE(svg.find("<?xml"), std::string::npos);
    EXPECT_NE(svg.find("<svg"), std::string::npos);
    EXPECT_NE(svg.find("</svg>"), std::string::npos);
    EXPECT_NE(svg.find("Fault Tree Analysis"), std::string::npos);
}

TEST_F(FaultTreeAnalysisGeneratorTest, GenerateDOT) {
    buildTwoLevelTree();

    std::string dot = fta_->generateFaultTreeDOT();

    EXPECT_FALSE(dot.empty());
    EXPECT_NE(dot.find("digraph"), std::string::npos);
    EXPECT_NE(dot.find("TOP"), std::string::npos);
}

TEST_F(FaultTreeAnalysisGeneratorTest, GenerateARP4761Report) {
    buildTwoLevelTree();
    fta_->setSeverityCategory(SeverityCategory::HAZARDOUS);

    auto results = fta_->analyze();

    FTAReportConfig config;
    config.title = "Test FTA Report";
    config.document_number = "FTA-TEST-001";
    config.revision = "A";
    config.author = "Test";
    config.include_cut_sets = true;
    config.include_importance = true;
    config.include_traceability = true;
    config.max_cut_sets_displayed = 20;

    std::string report = fta_->generateARP4761Report(results, config);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("ARP4761"), std::string::npos);
    EXPECT_NE(report.find("MINIMAL CUT SET"), std::string::npos);
    EXPECT_NE(report.find("IMPORTANCE"), std::string::npos);
}

TEST_F(FaultTreeAnalysisGeneratorTest, AnalyzeFullResults) {
    buildTwoLevelTree();
    fta_->setSeverityCategory(SeverityCategory::MAJOR);

    auto results = fta_->analyze();

    EXPECT_FALSE(results.analysis_id.empty());
    EXPECT_FALSE(results.analysis_date.empty());
    EXPECT_EQ(results.system_name, "Test System");
    EXPECT_EQ(results.top_event_id, "TOP");

    EXPECT_GT(results.top_event_probability, 0.0);
    EXPECT_LT(results.top_event_probability, 1.0);

    EXPECT_EQ(results.total_cut_sets, 2);
    EXPECT_EQ(results.single_point_failures, 0);

    EXPECT_EQ(results.importance_measures.size(), 4);
    EXPECT_EQ(results.ranked_basic_events.size(), 4);

    EXPECT_GT(results.computation_time_seconds, 0.0);
    EXPECT_FALSE(results.calculation_method.empty());
}

TEST_F(FaultTreeAnalysisGeneratorTest, ClearAndRebuild) {
    buildSimpleOrTree();
    EXPECT_EQ(fta_->getBasicEventCount(), 2);
    EXPECT_EQ(fta_->getGateEventCount(), 1);

    fta_->clear();
    EXPECT_EQ(fta_->getBasicEventCount(), 0);
    EXPECT_EQ(fta_->getGateEventCount(), 0);

    buildSimpleAndTree();
    EXPECT_EQ(fta_->getBasicEventCount(), 2);
    EXPECT_EQ(fta_->getGateEventCount(), 1);
}

class AutopilotFTAFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(AutopilotFTAFactoryTest, CreateFCCFailureFTA) {
    auto fta = AutopilotFTAFactory::createFCCFailureFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_GT(fta->getBasicEventCount(), 0);
    EXPECT_GT(fta->getGateEventCount(), 0);

    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_GT(results.total_cut_sets, 0);
}

TEST_F(AutopilotFTAFactoryTest, CreateStallProtectionFTA) {
    auto fta = AutopilotFTAFactory::createStallProtectionFailureFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_FALSE(results.compliance_statement.empty());
}

TEST_F(AutopilotFTAFactoryTest, CreateEnvelopeProtectionFTA) {
    auto fta = AutopilotFTAFactory::createEnvelopeProtectionFailureFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_GT(results.total_cut_sets, 0);
}

TEST_F(AutopilotFTAFactoryTest, CreateSensorFusionFTA) {
    auto fta = AutopilotFTAFactory::createSensorFusionFailureFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_EQ(results.severity, SeverityCategory::HAZARDOUS);
}

TEST_F(AutopilotFTAFactoryTest, CreateModeManagerFTA) {
    auto fta = AutopilotFTAFactory::createModeManagerFailureFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_GT(results.traced_requirements.size(), 0);
}

TEST_F(AutopilotFTAFactoryTest, CreateCompleteCatastrophicFTA) {
    auto fta = AutopilotFTAFactory::createCompleteCatastrophicFTA();

    EXPECT_NE(fta, nullptr);
    EXPECT_TRUE(fta->validateTree());

    auto results = fta->analyze();
    EXPECT_EQ(results.severity, SeverityCategory::CATASTROPHIC);
    EXPECT_NEAR(results.probability_requirement, 1e-9, 1e-15);
}

TEST_F(AutopilotFTAFactoryTest, AllFactoriesProduceValidSVG) {
    auto fcc = AutopilotFTAFactory::createFCCFailureFTA();
    auto stall = AutopilotFTAFactory::createStallProtectionFailureFTA();
    auto fep = AutopilotFTAFactory::createEnvelopeProtectionFailureFTA();
    auto sensor = AutopilotFTAFactory::createSensorFusionFailureFTA();

    std::string fcc_svg = fcc->generateFaultTreeSVG();
    std::string stall_svg = stall->generateFaultTreeSVG();
    std::string fep_svg = fep->generateFaultTreeSVG();
    std::string sensor_svg = sensor->generateFaultTreeSVG();

    EXPECT_NE(fcc_svg.find("<svg"), std::string::npos);
    EXPECT_NE(stall_svg.find("<svg"), std::string::npos);
    EXPECT_NE(fep_svg.find("<svg"), std::string::npos);
    EXPECT_NE(sensor_svg.find("<svg"), std::string::npos);
}

TEST(FTAUtilityFunctionsTest, GateTypeConversions) {
    EXPECT_EQ(gateTypeToString(GateType::AND), "AND");
    EXPECT_EQ(gateTypeToString(GateType::OR), "OR");
    EXPECT_EQ(gateTypeToString(GateType::XOR), "XOR");
    EXPECT_EQ(gateTypeToString(GateType::VOTING), "VOTE");

    EXPECT_EQ(stringToGateType("AND"), GateType::AND);
    EXPECT_EQ(stringToGateType("OR"), GateType::OR);
}

TEST(FTAUtilityFunctionsTest, EventTypeConversions) {
    EXPECT_EQ(eventTypeToString(EventType::TOP), "TOP");
    EXPECT_EQ(eventTypeToString(EventType::BASIC), "BASIC");
    EXPECT_EQ(eventTypeToString(EventType::INTERMEDIATE), "INTERMEDIATE");

    EXPECT_EQ(stringToEventType("TOP"), EventType::TOP);
    EXPECT_EQ(stringToEventType("BASIC"), EventType::BASIC);
}

TEST(FTAUtilityFunctionsTest, SeverityCategoryConversions) {
    EXPECT_EQ(severityCategoryToString(SeverityCategory::CATASTROPHIC), "Catastrophic");
    EXPECT_EQ(severityCategoryToString(SeverityCategory::HAZARDOUS), "Hazardous");
    EXPECT_EQ(severityCategoryToString(SeverityCategory::MAJOR), "Major");

    EXPECT_EQ(stringToSeverityCategory("Catastrophic"), SeverityCategory::CATASTROPHIC);
    EXPECT_EQ(stringToSeverityCategory("Hazardous"), SeverityCategory::HAZARDOUS);
}

TEST_F(FaultTreeAnalysisGeneratorTest, ExportToJSON) {
    buildTwoLevelTree();

    std::string temp_path = "/tmp/fta_test_export.json";
    bool success = fta_->exportToJSON(temp_path);

    EXPECT_TRUE(success);

    std::ifstream file(temp_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("\"system_name\""), std::string::npos);
    EXPECT_NE(content.find("\"gate_events\""), std::string::npos);
    EXPECT_NE(content.find("\"basic_events\""), std::string::npos);

    std::remove(temp_path.c_str());
}

TEST_F(FaultTreeAnalysisGeneratorTest, ExportResultsToJSON) {
    buildTwoLevelTree();
    auto results = fta_->analyze();

    std::string temp_path = "/tmp/fta_results_test.json";
    bool success = fta_->exportResultsToJSON(temp_path, results);

    EXPECT_TRUE(success);

    std::ifstream file(temp_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("\"analysis_id\""), std::string::npos);
    EXPECT_NE(content.find("\"top_event_probability\""), std::string::npos);

    std::remove(temp_path.c_str());
}

TEST_F(FaultTreeAnalysisGeneratorTest, ExportToHTML) {
    buildTwoLevelTree();
    auto results = fta_->analyze();

    std::string temp_path = "/tmp/fta_test_report.html";
    bool success = fta_->exportToHTML(temp_path, results);

    EXPECT_TRUE(success);

    std::ifstream file(temp_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("<!DOCTYPE html>"), std::string::npos);
    EXPECT_NE(content.find("Fault Tree Analysis Report"), std::string::npos);
    EXPECT_NE(content.find("<svg"), std::string::npos);

    std::remove(temp_path.c_str());
}

TEST_F(FaultTreeAnalysisGeneratorTest, UncertaintyAnalysis) {
    buildTwoLevelTree();

    for (const auto& id : fta_->getBasicEventIds()) {
        fta_->setEventUncertainty(id, 0.005, 0.02, 2.0);
    }

    auto uncertainty = fta_->analyzeUncertainty(1000);

    EXPECT_GT(uncertainty.mean_probability, 0.0);
    EXPECT_GT(uncertainty.median_probability, 0.0);
    EXPECT_GT(uncertainty.std_deviation, 0.0);
    EXPECT_LT(uncertainty.percentile_5, uncertainty.percentile_95);
    EXPECT_GT(uncertainty.error_factor, 1.0);
    EXPECT_EQ(uncertainty.monte_carlo_samples, 1000);
}

TEST_F(FaultTreeAnalysisGeneratorTest, FailureRateConversion) {
    fta_->setTopEvent("TOP", "Test", "Test", GateType::OR);

    BasicEvent be;
    be.event_id = "BE1";
    be.name = "Component";
    be.probability = 0.0;
    fta_->addBasicEvent(be);

    double failure_rate = 1e-5;
    double exposure_time = 10.0;
    fta_->setEventFailureRate("BE1", failure_rate, exposure_time);

    fta_->setGateInputs("TOP", {"BE1"});

    double prob = fta_->computeTopEventProbability();

    double expected = 1.0 - std::exp(-failure_rate * exposure_time);
    EXPECT_NEAR(prob, expected, 1e-10);
}

TEST_F(FaultTreeAnalysisGeneratorTest, DominantCutSets) {
    buildTwoLevelTree();

    double threshold = 1e-6;
    auto dominant = fta_->findDominantCutSets(threshold);

    for (const auto& mcs : dominant) {
        EXPECT_GE(mcs.probability, threshold);
    }
}

TEST_F(FaultTreeAnalysisGeneratorTest, TraceabilityMatrix) {
    buildSimpleOrTree();
    fta_->linkEventToHazard("TOP", "HAZ-001");
    fta_->linkEventToRequirement("BE1", "SR-FCC-01");

    std::string matrix = fta_->generateTraceabilityMatrix();

    EXPECT_FALSE(matrix.empty());
    EXPECT_NE(matrix.find("HAZ-001"), std::string::npos);
    EXPECT_NE(matrix.find("SR-FCC-01"), std::string::npos);
}

TEST_F(FaultTreeAnalysisGeneratorTest, CutSetReport) {
    buildTwoLevelTree();

    auto cut_sets = fta_->findMinimalCutSets();
    std::string report = fta_->generateCutSetReport(cut_sets);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("MINIMAL CUT SET REPORT"), std::string::npos);
    EXPECT_NE(report.find("Total Cut Sets:"), std::string::npos);
}

TEST_F(FaultTreeAnalysisGeneratorTest, ImportanceReport) {
    buildTwoLevelTree();

    auto measures = fta_->computeImportanceMeasures();
    std::string report = fta_->generateImportanceReport(measures);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IMPORTANCE ANALYSIS REPORT"), std::string::npos);
    EXPECT_NE(report.find("Fussell Vesely"), std::string::npos);
}
