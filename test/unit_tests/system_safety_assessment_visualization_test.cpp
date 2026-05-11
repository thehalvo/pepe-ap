/**
 * @file system_safety_assessment_visualization_test.cpp
 * @brief Unit tests for SystemSafetyAssessment graphical visualization capabilities
 *
 * Tests FHA and Fault Tree diagram generation in SVG, DOT, and PNG formats
 * per CR-SYS-03, CR-SYS-04, and CR-DEL-03 requirements for certification
 * documentation packages.
 */

#include <gtest/gtest.h>
#include <fstream>
#include <filesystem>
#include <regex>
#include "system_safety_assessment.h"

namespace ap {
namespace safety {
namespace test {

class SystemSafetyAssessmentVisualizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_unique<SystemSafetyAssessment>("Test Autopilot System");
        addTestHazards();
    }

    void TearDown() override {
        cleanupTestFiles();
    }

    void addTestHazards() {
        FunctionalHazard hazard1;
        hazard1.function_id = "FCC-CTRL-001";
        hazard1.function_description = "Primary flight control";
        hazard1.hazard_description = "Loss of pitch control authority";
        hazard1.severity = FailureConditionCategory::CATASTROPHIC;
        hazard1.operational_impact = "Inability to control aircraft attitude";
        hazard1.crew_actions = "Manual reversion";
        ssa_->addFunctionalHazard(hazard1);

        FunctionalHazard hazard2;
        hazard2.function_id = "FCC-CTRL-002";
        hazard2.function_description = "Roll control function";
        hazard2.hazard_description = "Uncommanded roll input";
        hazard2.severity = FailureConditionCategory::HAZARDOUS;
        hazard2.operational_impact = "Unexpected bank angle changes";
        hazard2.crew_actions = "Autopilot disconnect";
        ssa_->addFunctionalHazard(hazard2);

        FunctionalHazard hazard3;
        hazard3.function_id = "FEP-PROT-001";
        hazard3.function_description = "Envelope protection";
        hazard3.hazard_description = "False overspeed protection activation";
        hazard3.severity = FailureConditionCategory::MAJOR;
        hazard3.operational_impact = "Unwanted speed reduction";
        hazard3.crew_actions = "Override protection";
        ssa_->addFunctionalHazard(hazard3);

        FunctionalHazard hazard4;
        hazard4.function_id = "AFDM-MODE-001";
        hazard4.function_description = "Mode management";
        hazard4.hazard_description = "Incorrect mode annunciation";
        hazard4.severity = FailureConditionCategory::MINOR;
        hazard4.operational_impact = "Crew confusion";
        hazard4.crew_actions = "Verify mode status";
        ssa_->addFunctionalHazard(hazard4);
    }

    void cleanupTestFiles() {
        std::vector<std::string> test_files = {
            "/tmp/test_fha.svg",
            "/tmp/test_fha.dot",
            "/tmp/test_fha.png",
            "/tmp/test_fta.svg",
            "/tmp/test_fta.dot",
            "/tmp/test_fta.png"
        };
        for (const auto& file : test_files) {
            std::remove(file.c_str());
        }
        std::filesystem::remove_all("/tmp/test_cert_package");
    }

    std::unique_ptr<SystemSafetyAssessment> ssa_;
};

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramSVGGeneratesValidSVG) {
    DiagramConfiguration config;
    config.width = 1000;
    config.height = 800;
    config.show_legend = true;

    std::string svg = ssa_->generateFHADiagramSVG(config);

    EXPECT_FALSE(svg.empty());
    EXPECT_NE(svg.find("<?xml"), std::string::npos);
    EXPECT_NE(svg.find("<svg"), std::string::npos);
    EXPECT_NE(svg.find("</svg>"), std::string::npos);
    EXPECT_NE(svg.find("Functional Hazard Assessment"), std::string::npos);
    EXPECT_NE(svg.find("Test Autopilot System"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramSVGContainsSeverityColors) {
    std::string svg = ssa_->generateFHADiagramSVG();

    EXPECT_NE(svg.find("catastrophicGrad"), std::string::npos);
    EXPECT_NE(svg.find("hazardousGrad"), std::string::npos);
    EXPECT_NE(svg.find("majorGrad"), std::string::npos);
    EXPECT_NE(svg.find("minorGrad"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramSVGContainsAllHazards) {
    std::string svg = ssa_->generateFHADiagramSVG();

    EXPECT_NE(svg.find("FCC-CTRL-001"), std::string::npos);
    EXPECT_NE(svg.find("FCC-CTRL-002"), std::string::npos);
    EXPECT_NE(svg.find("FEP-PROT-001"), std::string::npos);
    EXPECT_NE(svg.find("AFDM-MODE-001"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramSVGIncludesARP4754AReference) {
    std::string svg = ssa_->generateFHADiagramSVG();

    EXPECT_NE(svg.find("ARP4754A"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramDOTGeneratesValidDOT) {
    std::string dot = ssa_->generateFHADiagramDOT();

    EXPECT_FALSE(dot.empty());
    EXPECT_NE(dot.find("digraph FHA"), std::string::npos);
    EXPECT_NE(dot.find("rankdir=TB"), std::string::npos);
    EXPECT_NE(dot.find("Test Autopilot System"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramDOTContainsSeveritySubgraphs) {
    std::string dot = ssa_->generateFHADiagramDOT();

    EXPECT_NE(dot.find("Catastrophic"), std::string::npos);
    EXPECT_NE(dot.find("Hazardous"), std::string::npos);
    EXPECT_NE(dot.find("Major"), std::string::npos);
    EXPECT_NE(dot.find("Minor"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FHADiagramDOTHasLegend) {
    std::string dot = ssa_->generateFHADiagramDOT();

    EXPECT_NE(dot.find("cluster_legend"), std::string::npos);
    EXPECT_NE(dot.find("Severity Legend"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ExportFHADiagramSVGWritesFile) {
    std::string filepath = "/tmp/test_fha.svg";

    bool result = ssa_->exportFHADiagram(filepath, DiagramOutputFormat::SVG);

    EXPECT_TRUE(result);
    EXPECT_TRUE(std::filesystem::exists(filepath));

    std::ifstream file(filepath);
    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("<svg"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ExportFHADiagramDOTWritesFile) {
    std::string filepath = "/tmp/test_fha.dot";

    bool result = ssa_->exportFHADiagram(filepath, DiagramOutputFormat::DOT);

    EXPECT_TRUE(result);
    EXPECT_TRUE(std::filesystem::exists(filepath));

    std::ifstream file(filepath);
    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("digraph"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, BuildDefaultFaultTreeCreatesStructure) {
    ssa_->buildDefaultFaultTree();

    auto events = ssa_->getFaultTreeEvents();

    EXPECT_FALSE(events.empty());
    EXPECT_GE(events.size(), 5);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, BuildDefaultFaultTreeHasTopEvent) {
    ssa_->buildDefaultFaultTree();

    auto events = ssa_->getFaultTreeEvents();

    bool has_top = false;
    for (const auto& [id, event] : events) {
        if (event.event_type == FaultTreeEventType::TOP) {
            has_top = true;
            break;
        }
    }
    EXPECT_TRUE(has_top);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, BuildDefaultFaultTreeHasBasicEvents) {
    ssa_->buildDefaultFaultTree();

    auto events = ssa_->getFaultTreeEvents();

    int basic_count = 0;
    for (const auto& [id, event] : events) {
        if (event.event_type == FaultTreeEventType::BASIC) {
            basic_count++;
        }
    }
    EXPECT_GE(basic_count, 3);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, CalculateTopEventProbabilityReturnsValue) {
    ssa_->buildDefaultFaultTree();

    double probability = ssa_->calculateTopEventProbability();

    EXPECT_GT(probability, 0.0);
    EXPECT_LT(probability, 1.0);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FindMinimalCutSetsReturnsNonEmpty) {
    ssa_->buildDefaultFaultTree();

    auto cut_sets = ssa_->findMinimalCutSets();

    EXPECT_FALSE(cut_sets.empty());
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramSVGGeneratesValidSVG) {
    ssa_->buildDefaultFaultTree();

    std::string svg = ssa_->generateFaultTreeDiagramSVG();

    EXPECT_FALSE(svg.empty());
    EXPECT_NE(svg.find("<?xml"), std::string::npos);
    EXPECT_NE(svg.find("<svg"), std::string::npos);
    EXPECT_NE(svg.find("Fault Tree Analysis"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramSVGContainsGates) {
    ssa_->buildDefaultFaultTree();

    std::string svg = ssa_->generateFaultTreeDiagramSVG();

    bool has_gate = svg.find("AND") != std::string::npos ||
                   svg.find("OR") != std::string::npos;
    EXPECT_TRUE(has_gate);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramSVGIncludesProbabilities) {
    ssa_->buildDefaultFaultTree();
    DiagramConfiguration config;
    config.show_probabilities = true;

    std::string svg = ssa_->generateFaultTreeDiagramSVG("", config);

    EXPECT_NE(svg.find("1.0e"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramSVGIncludesLegend) {
    ssa_->buildDefaultFaultTree();
    DiagramConfiguration config;
    config.show_legend = true;

    std::string svg = ssa_->generateFaultTreeDiagramSVG("", config);

    EXPECT_NE(svg.find("Legend"), std::string::npos);
    EXPECT_NE(svg.find("Top Event"), std::string::npos);
    EXPECT_NE(svg.find("Basic Event"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramSVGIncludesARP4761Reference) {
    ssa_->buildDefaultFaultTree();

    std::string svg = ssa_->generateFaultTreeDiagramSVG();

    EXPECT_NE(svg.find("ARP4761"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramDOTGeneratesValidDOT) {
    ssa_->buildDefaultFaultTree();

    std::string dot = ssa_->generateFaultTreeDiagramDOT();

    EXPECT_FALSE(dot.empty());
    EXPECT_NE(dot.find("digraph FaultTree"), std::string::npos);
    EXPECT_NE(dot.find("Fault Tree Analysis"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramDOTContainsGateNodes) {
    ssa_->buildDefaultFaultTree();

    std::string dot = ssa_->generateFaultTreeDiagramDOT();

    EXPECT_NE(dot.find("gate_"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, FaultTreeDiagramDOTHasEventShapes) {
    ssa_->buildDefaultFaultTree();

    std::string dot = ssa_->generateFaultTreeDiagramDOT();

    EXPECT_NE(dot.find("shape=box"), std::string::npos);
    EXPECT_NE(dot.find("shape=circle"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ExportFaultTreeDiagramSVGWritesFile) {
    ssa_->buildDefaultFaultTree();
    std::string filepath = "/tmp/test_fta.svg";

    bool result = ssa_->exportFaultTreeDiagram(filepath, DiagramOutputFormat::SVG);

    EXPECT_TRUE(result);
    EXPECT_TRUE(std::filesystem::exists(filepath));
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ExportFaultTreeDiagramDOTWritesFile) {
    ssa_->buildDefaultFaultTree();
    std::string filepath = "/tmp/test_fta.dot";

    bool result = ssa_->exportFaultTreeDiagram(filepath, DiagramOutputFormat::DOT);

    EXPECT_TRUE(result);
    EXPECT_TRUE(std::filesystem::exists(filepath));
}

TEST_F(SystemSafetyAssessmentVisualizationTest, EmptyFaultTreeGeneratesPlaceholderSVG) {
    std::string svg = ssa_->generateFaultTreeDiagramSVG();

    EXPECT_NE(svg.find("No fault tree events defined"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ClearFaultTreeRemovesAllEvents) {
    ssa_->buildDefaultFaultTree();
    EXPECT_FALSE(ssa_->getFaultTreeEvents().empty());

    ssa_->clearFaultTree();

    EXPECT_TRUE(ssa_->getFaultTreeEvents().empty());
}

TEST_F(SystemSafetyAssessmentVisualizationTest, AddCustomFaultTreeEvent) {
    FaultTreeEvent event;
    event.event_id = "CUSTOM_001";
    event.event_name = "Custom Failure";
    event.event_type = FaultTreeEventType::BASIC;
    event.probability = 1e-6;
    event.is_common_cause = false;

    ssa_->addFaultTreeEvent(event);

    auto events = ssa_->getFaultTreeEvents();
    EXPECT_EQ(events.count("CUSTOM_001"), 1);
    EXPECT_DOUBLE_EQ(events["CUSTOM_001"].probability, 1e-6);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, GenerateCertificationDiagramPackageCreatesDirectory) {
    ssa_->buildDefaultFaultTree();
    std::string output_dir = "/tmp/test_cert_package";

    bool result = ssa_->generateCertificationDiagramPackage(output_dir);

    EXPECT_TRUE(result);
    EXPECT_TRUE(std::filesystem::exists(output_dir));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/fha_diagram.svg"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/fha_diagram.dot"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/fta_diagram.svg"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/fta_diagram.dot"));
    EXPECT_TRUE(std::filesystem::exists(output_dir + "/diagram_index.html"));
}

TEST_F(SystemSafetyAssessmentVisualizationTest, CertificationPackageIndexContainsBothDiagrams) {
    ssa_->buildDefaultFaultTree();
    std::string output_dir = "/tmp/test_cert_package";

    ssa_->generateCertificationDiagramPackage(output_dir);

    std::ifstream file(output_dir + "/diagram_index.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("Functional Hazard Assessment"), std::string::npos);
    EXPECT_NE(content.find("Fault Tree Analysis"), std::string::npos);
    EXPECT_NE(content.find("fha_diagram.svg"), std::string::npos);
    EXPECT_NE(content.find("fta_diagram.svg"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, DiagramConfigurationAffectsOutput) {
    DiagramConfiguration config1;
    config1.show_legend = true;
    config1.show_probabilities = true;

    DiagramConfiguration config2;
    config2.show_legend = false;
    config2.show_probabilities = false;

    ssa_->buildDefaultFaultTree();

    std::string svg1 = ssa_->generateFaultTreeDiagramSVG("", config1);
    std::string svg2 = ssa_->generateFaultTreeDiagramSVG("", config2);

    bool svg1_has_legend = svg1.find("Legend") != std::string::npos;
    bool svg2_has_legend = svg2.find("Legend") != std::string::npos;

    EXPECT_TRUE(svg1_has_legend);
    EXPECT_FALSE(svg2_has_legend);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, SpecialCharactersEscapedInSVG) {
    FunctionalHazard hazard;
    hazard.function_id = "TEST<>&\"'";
    hazard.function_description = "Test with special chars: <>&";
    hazard.hazard_description = "Contains XML entities";
    hazard.severity = FailureConditionCategory::MAJOR;
    hazard.operational_impact = "Impact description";
    hazard.crew_actions = "None";
    ssa_->addFunctionalHazard(hazard);

    std::string svg = ssa_->generateFHADiagramSVG();

    EXPECT_NE(svg.find("&lt;"), std::string::npos);
    EXPECT_NE(svg.find("&gt;"), std::string::npos);
    EXPECT_NE(svg.find("&amp;"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, SpecialCharactersEscapedInDOT) {
    FunctionalHazard hazard;
    hazard.function_id = "TEST\"\\n";
    hazard.function_description = "Test with quotes";
    hazard.hazard_description = "Contains DOT special chars";
    hazard.severity = FailureConditionCategory::MINOR;
    hazard.operational_impact = "Impact";
    hazard.crew_actions = "None";
    ssa_->addFunctionalHazard(hazard);

    std::string dot = ssa_->generateFHADiagramDOT();

    EXPECT_NE(dot.find("\\\""), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, CommonCauseEventsMarkedInFaultTree) {
    ssa_->buildDefaultFaultTree();

    auto events = ssa_->getFaultTreeEvents();

    bool has_common_cause = false;
    for (const auto& [id, event] : events) {
        if (event.is_common_cause) {
            has_common_cause = true;
            break;
        }
    }
    EXPECT_TRUE(has_common_cause);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, CommonCauseIndicatorInSVG) {
    ssa_->buildDefaultFaultTree();

    std::string svg = ssa_->generateFaultTreeDiagramSVG();

    EXPECT_NE(svg.find("Common Cause"), std::string::npos);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ANDGateCalculationCorrect) {
    ssa_->clearFaultTree();

    FaultTreeEvent top;
    top.event_id = "TOP";
    top.event_name = "Top Event";
    top.event_type = FaultTreeEventType::TOP;
    top.gate_type = FaultTreeGateType::AND;
    top.input_events = {"BE1", "BE2"};
    top.probability = 0.0;

    FaultTreeEvent be1;
    be1.event_id = "BE1";
    be1.event_name = "Basic 1";
    be1.event_type = FaultTreeEventType::BASIC;
    be1.probability = 0.01;

    FaultTreeEvent be2;
    be2.event_id = "BE2";
    be2.event_name = "Basic 2";
    be2.event_type = FaultTreeEventType::BASIC;
    be2.probability = 0.01;

    ssa_->addFaultTreeEvent(top);
    ssa_->addFaultTreeEvent(be1);
    ssa_->addFaultTreeEvent(be2);

    double probability = ssa_->calculateTopEventProbability();

    EXPECT_NEAR(probability, 0.0001, 1e-10);
}

TEST_F(SystemSafetyAssessmentVisualizationTest, ORGateCalculationCorrect) {
    ssa_->clearFaultTree();

    FaultTreeEvent top;
    top.event_id = "TOP";
    top.event_name = "Top Event";
    top.event_type = FaultTreeEventType::TOP;
    top.gate_type = FaultTreeGateType::OR;
    top.input_events = {"BE1", "BE2"};
    top.probability = 0.0;

    FaultTreeEvent be1;
    be1.event_id = "BE1";
    be1.event_name = "Basic 1";
    be1.event_type = FaultTreeEventType::BASIC;
    be1.probability = 0.01;

    FaultTreeEvent be2;
    be2.event_id = "BE2";
    be2.event_name = "Basic 2";
    be2.event_type = FaultTreeEventType::BASIC;
    be2.probability = 0.01;

    ssa_->addFaultTreeEvent(top);
    ssa_->addFaultTreeEvent(be1);
    ssa_->addFaultTreeEvent(be2);

    double probability = ssa_->calculateTopEventProbability();

    EXPECT_NEAR(probability, 0.0199, 1e-4);
}

} // namespace test
} // namespace safety
} // namespace ap