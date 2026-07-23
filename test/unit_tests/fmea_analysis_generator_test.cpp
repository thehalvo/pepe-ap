/**
 * @file fmea_analysis_generator_test.cpp
 * @brief Unit tests for FMEA/FMECA Analysis Generator
 *
 * Tests RPN calculation, criticality analysis, importance measures,
 * Monte Carlo uncertainty analysis, and report generation per ARP4761
 * and MIL-STD-1629A requirements.
 */

#include <gtest/gtest.h>
#include "fmea_analysis_generator.h"
#include <cmath>
#include <fstream>
#include <filesystem>

namespace fmea {
namespace test {

class FMEAAnalysisGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        generator_ = std::make_unique<FMEAAnalysisGenerator>("Test System");
        generator_->setOperatingTime(1.0);
        generator_->setRPNThreshold(100);
    }

    void TearDown() override {
        generator_.reset();
    }

    void addBasicTestMode() {
        FailureMode mode;
        mode.failure_mode_id = "FM-001";
        mode.component_id = "COMP-001";
        mode.component_name = "Test Component";
        mode.failure_mode_description = "Test failure mode";
        mode.category = FailureModeCategory::NO_OUTPUT;
        mode.failure_cause = "Test cause";
        mode.local_effect = "Local test effect";
        mode.end_effect = "End test effect";
        mode.severity_category = SeverityCategory::MAJOR;
        mode.severity_rating = SeverityRating::HIGH;
        mode.occurrence_rating = OccurrenceRating::LOW;
        mode.detection_rating = DetectionRating::MODERATE;
        mode.failure_rate = 1e-5;
        mode.mode_failure_probability = 0.5;
        mode.conditional_probability = 0.8;
        mode.detection_method = "BIT";
        mode.is_single_point_failure = false;
        generator_->addFailureMode(mode);
    }

    std::unique_ptr<FMEAAnalysisGenerator> generator_;
};

TEST_F(FMEAAnalysisGeneratorTest, Initialization) {
    EXPECT_EQ(generator_->getSystemName(), "Test System");
    EXPECT_EQ(generator_->getFailureModeCount(), 0);
}

TEST_F(FMEAAnalysisGeneratorTest, AddFailureMode) {
    addBasicTestMode();
    EXPECT_EQ(generator_->getFailureModeCount(), 1);

    auto ids = generator_->getFailureModeIds();
    ASSERT_EQ(ids.size(), 1);
    EXPECT_EQ(ids[0], "FM-001");
}

TEST_F(FMEAAnalysisGeneratorTest, RPNCalculation) {
    addBasicTestMode();

    RPNResult rpn = generator_->calculateRPN("FM-001");

    EXPECT_EQ(rpn.failure_mode_id, "FM-001");
    EXPECT_EQ(rpn.severity, 7);
    EXPECT_EQ(rpn.occurrence, 4);
    EXPECT_EQ(rpn.detection, 5);
    EXPECT_EQ(rpn.rpn, 7 * 4 * 5);
}

TEST_F(FMEAAnalysisGeneratorTest, RPNThreshold) {
    FailureMode high_rpn_mode;
    high_rpn_mode.failure_mode_id = "FM-HIGH";
    high_rpn_mode.component_id = "COMP-001";
    high_rpn_mode.component_name = "High Risk Component";
    high_rpn_mode.failure_mode_description = "High risk failure";
    high_rpn_mode.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    high_rpn_mode.occurrence_rating = OccurrenceRating::MODERATE;
    high_rpn_mode.detection_rating = DetectionRating::VERY_LOW;
    high_rpn_mode.failure_rate = 1e-4;
    generator_->addFailureMode(high_rpn_mode);

    RPNResult rpn = generator_->calculateRPN("FM-HIGH");

    EXPECT_EQ(rpn.rpn, 10 * 6 * 7);
    EXPECT_TRUE(rpn.requires_action);
    EXPECT_EQ(rpn.risk_level, RiskLevel::CRITICAL);
}

TEST_F(FMEAAnalysisGeneratorTest, RiskLevelClassification) {
    struct TestCase {
        SeverityRating sev;
        OccurrenceRating occ;
        DetectionRating det;
        RiskLevel expected;
    };

    std::vector<TestCase> cases = {
        {SeverityRating::NONE, OccurrenceRating::ALMOST_IMPOSSIBLE, DetectionRating::ALMOST_CERTAIN, RiskLevel::LOW},
        {SeverityRating::MODERATE, OccurrenceRating::MODERATE, DetectionRating::MODERATE, RiskLevel::MEDIUM},
        {SeverityRating::VERY_HIGH, OccurrenceRating::HIGH, DetectionRating::LOW, RiskLevel::HIGH},
        {SeverityRating::HAZARDOUS_NO_WARNING, OccurrenceRating::HIGH, DetectionRating::REMOTE, RiskLevel::CRITICAL}
    };

    for (size_t i = 0; i < cases.size(); ++i) {
        FailureMode mode;
        mode.failure_mode_id = "FM-RISK-" + std::to_string(i);
        mode.component_id = "COMP-" + std::to_string(i);
        mode.component_name = "Risk Test " + std::to_string(i);
        mode.failure_mode_description = "Risk test";
        mode.severity_rating = cases[i].sev;
        mode.occurrence_rating = cases[i].occ;
        mode.detection_rating = cases[i].det;
        mode.failure_rate = 1e-5;
        generator_->addFailureMode(mode);

        RPNResult rpn = generator_->calculateRPN(mode.failure_mode_id);
        EXPECT_EQ(rpn.risk_level, cases[i].expected)
            << "Failed for case " << i;
    }
}

TEST_F(FMEAAnalysisGeneratorTest, ModeCriticalityCalculation) {
    FailureMode mode;
    mode.failure_mode_id = "FM-CRIT";
    mode.component_id = "COMP-CRIT";
    mode.component_name = "Criticality Test";
    mode.failure_mode_description = "Test criticality calculation";
    mode.severity_category = SeverityCategory::HAZARDOUS;
    mode.severity_rating = SeverityRating::VERY_HIGH;
    mode.occurrence_rating = OccurrenceRating::LOW;
    mode.detection_rating = DetectionRating::MODERATE;
    mode.failure_rate = 1e-5;
    mode.mode_failure_probability = 0.4;
    mode.conditional_probability = 0.6;
    mode.exposure_time = 1.0;
    generator_->addFailureMode(mode);

    ModeCriticalityNumber crit = generator_->calculateModeCriticality("FM-CRIT");

    EXPECT_EQ(crit.failure_mode_id, "FM-CRIT");
    EXPECT_DOUBLE_EQ(crit.alpha, 0.4);
    EXPECT_DOUBLE_EQ(crit.beta, 0.6);
    EXPECT_DOUBLE_EQ(crit.lambda, 1e-5);
    EXPECT_DOUBLE_EQ(crit.operating_time, 1.0);

    double expected_cm = 0.4 * 0.6 * 1e-5 * 1.0;
    EXPECT_DOUBLE_EQ(crit.criticality_number, expected_cm);
}

TEST_F(FMEAAnalysisGeneratorTest, ItemCriticalityCalculation) {
    FailureMode mode1;
    mode1.failure_mode_id = "FM-ITEM-1";
    mode1.component_id = "ITEM-001";
    mode1.component_name = "Shared Item";
    mode1.failure_mode_description = "Mode 1";
    mode1.severity_category = SeverityCategory::MAJOR;
    mode1.failure_rate = 1e-5;
    mode1.mode_failure_probability = 0.3;
    mode1.conditional_probability = 0.5;
    generator_->addFailureMode(mode1);

    FailureMode mode2;
    mode2.failure_mode_id = "FM-ITEM-2";
    mode2.component_id = "ITEM-001";
    mode2.component_name = "Shared Item";
    mode2.failure_mode_description = "Mode 2";
    mode2.severity_category = SeverityCategory::MAJOR;
    mode2.failure_rate = 2e-5;
    mode2.mode_failure_probability = 0.4;
    mode2.conditional_probability = 0.6;
    generator_->addFailureMode(mode2);

    ItemCriticalityNumber item_crit = generator_->calculateItemCriticality("ITEM-001");

    EXPECT_EQ(item_crit.item_id, "ITEM-001");
    EXPECT_EQ(item_crit.contributing_modes.size(), 2);

    double cm1 = 0.3 * 0.5 * 1e-5 * 1.0;
    double cm2 = 0.4 * 0.6 * 2e-5 * 1.0;
    EXPECT_NEAR(item_crit.total_criticality, cm1 + cm2, 1e-12);
}

TEST_F(FMEAAnalysisGeneratorTest, SinglePointFailureDetection) {
    FailureMode spf_mode;
    spf_mode.failure_mode_id = "FM-SPF";
    spf_mode.component_id = "COMP-SPF";
    spf_mode.component_name = "SPF Component";
    spf_mode.failure_mode_description = "Single point failure";
    spf_mode.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    spf_mode.occurrence_rating = OccurrenceRating::REMOTE;
    spf_mode.detection_rating = DetectionRating::HIGH;
    spf_mode.failure_rate = 1e-6;
    spf_mode.is_single_point_failure = true;
    generator_->addFailureMode(spf_mode);

    addBasicTestMode();

    auto spfs = generator_->getSinglePointFailures();

    ASSERT_EQ(spfs.size(), 1);
    EXPECT_EQ(spfs[0].failure_mode_id, "FM-SPF");
}

TEST_F(FMEAAnalysisGeneratorTest, CommonCauseGrouping) {
    FailureMode mode1;
    mode1.failure_mode_id = "FM-CC-1";
    mode1.component_id = "COMP-CC-1";
    mode1.component_name = "CC Component 1";
    mode1.failure_mode_description = "Common cause 1";
    mode1.severity_rating = SeverityRating::HIGH;
    mode1.occurrence_rating = OccurrenceRating::LOW;
    mode1.detection_rating = DetectionRating::MODERATE;
    mode1.failure_rate = 1e-5;
    generator_->addFailureMode(mode1);

    FailureMode mode2;
    mode2.failure_mode_id = "FM-CC-2";
    mode2.component_id = "COMP-CC-2";
    mode2.component_name = "CC Component 2";
    mode2.failure_mode_description = "Common cause 2";
    mode2.severity_rating = SeverityRating::HIGH;
    mode2.occurrence_rating = OccurrenceRating::LOW;
    mode2.detection_rating = DetectionRating::MODERATE;
    mode2.failure_rate = 1e-5;
    generator_->addFailureMode(mode2);

    generator_->addCommonCauseGroup("CCG-001", {"FM-CC-1", "FM-CC-2"});

    auto ccfs = generator_->getCommonCauseFailures();

    EXPECT_EQ(ccfs.size(), 2);
    for (const auto& ccf : ccfs) {
        EXPECT_TRUE(ccf.is_common_cause);
        EXPECT_EQ(ccf.common_cause_group, "CCG-001");
    }
}

TEST_F(FMEAAnalysisGeneratorTest, ImportanceMeasures) {
    FailureMode high_imp;
    high_imp.failure_mode_id = "FM-HIGH-IMP";
    high_imp.component_id = "COMP-HIGH";
    high_imp.component_name = "High Importance";
    high_imp.failure_mode_description = "High importance mode";
    high_imp.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    high_imp.occurrence_rating = OccurrenceRating::MODERATE;
    high_imp.detection_rating = DetectionRating::REMOTE;
    high_imp.failure_rate = 1e-4;
    high_imp.mode_failure_probability = 0.8;
    high_imp.conditional_probability = 0.9;
    generator_->addFailureMode(high_imp);

    FailureMode low_imp;
    low_imp.failure_mode_id = "FM-LOW-IMP";
    low_imp.component_id = "COMP-LOW";
    low_imp.component_name = "Low Importance";
    low_imp.failure_mode_description = "Low importance mode";
    low_imp.severity_rating = SeverityRating::MINOR;
    low_imp.occurrence_rating = OccurrenceRating::ALMOST_IMPOSSIBLE;
    low_imp.detection_rating = DetectionRating::ALMOST_CERTAIN;
    low_imp.failure_rate = 1e-7;
    low_imp.mode_failure_probability = 0.1;
    low_imp.conditional_probability = 0.1;
    generator_->addFailureMode(low_imp);

    auto importance = generator_->calculateImportanceMeasures();

    ASSERT_EQ(importance.size(), 2);
    EXPECT_EQ(importance[0].failure_mode_id, "FM-HIGH-IMP");
    EXPECT_GT(importance[0].risk_contribution, importance[1].risk_contribution);
    EXPECT_EQ(importance[0].pareto_rank, 1);
}

TEST_F(FMEAAnalysisGeneratorTest, ParetoAnalysis) {
    for (int i = 0; i < 10; ++i) {
        FailureMode mode;
        mode.failure_mode_id = "FM-PARETO-" + std::to_string(i);
        mode.component_id = "COMP-" + std::to_string(i);
        mode.component_name = "Pareto Component " + std::to_string(i);
        mode.failure_mode_description = "Pareto test mode";
        mode.severity_rating = static_cast<SeverityRating>(1 + i % 10);
        mode.occurrence_rating = static_cast<OccurrenceRating>(1 + (i * 3) % 10);
        mode.detection_rating = static_cast<DetectionRating>(1 + (i * 7) % 10);
        mode.failure_rate = 1e-5 * (i + 1);
        mode.mode_failure_probability = 0.1 * (i + 1);
        mode.conditional_probability = 0.5;
        generator_->addFailureMode(mode);
    }

    auto pareto = generator_->performParetoAnalysis();

    EXPECT_EQ(pareto.size(), 10);

    for (size_t i = 1; i < pareto.size(); ++i) {
        EXPECT_GE(pareto[i].second, pareto[i-1].second)
            << "Cumulative percentages should be monotonically increasing";
    }

    EXPECT_NEAR(pareto.back().second, 100.0, 0.1);
}

TEST_F(FMEAAnalysisGeneratorTest, RiskMatrixGeneration) {
    FailureMode cat_mode;
    cat_mode.failure_mode_id = "FM-CAT";
    cat_mode.component_id = "COMP-CAT";
    cat_mode.component_name = "Catastrophic";
    cat_mode.failure_mode_description = "Catastrophic mode";
    cat_mode.severity_category = SeverityCategory::CATASTROPHIC;
    cat_mode.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    cat_mode.occurrence_rating = OccurrenceRating::MODERATE;
    cat_mode.detection_rating = DetectionRating::MODERATE;
    cat_mode.failure_rate = 1e-6;
    generator_->addFailureMode(cat_mode);

    auto matrix = generator_->generateRiskMatrix();

    EXPECT_EQ(matrix.size(), 10);
    EXPECT_EQ(matrix[0].size(), 5);

    uint32_t total_modes = 0;
    for (const auto& row : matrix) {
        for (const auto& cell : row) {
            total_modes += cell.failure_mode_count;
        }
    }
    EXPECT_EQ(total_modes, 1);
}

TEST_F(FMEAAnalysisGeneratorTest, MonteCarloUncertaintyAnalysis) {
    FailureMode mode;
    mode.failure_mode_id = "FM-MC";
    mode.component_id = "COMP-MC";
    mode.component_name = "Monte Carlo Test";
    mode.failure_mode_description = "Uncertainty test";
    mode.severity_category = SeverityCategory::MAJOR;
    mode.severity_rating = SeverityRating::HIGH;
    mode.occurrence_rating = OccurrenceRating::LOW;
    mode.detection_rating = DetectionRating::MODERATE;
    mode.failure_rate = 1e-5;
    mode.failure_rate_lower_bound = 5e-6;
    mode.failure_rate_upper_bound = 2e-5;
    mode.mode_failure_probability = 0.5;
    mode.conditional_probability = 0.8;
    generator_->addFailureMode(mode);

    auto results = generator_->analyzeUncertainty(1000);

    EXPECT_EQ(results.monte_carlo_samples, 1000);
    EXPECT_GT(results.mean_criticality, 0);
    EXPECT_GT(results.std_deviation, 0);
    EXPECT_LT(results.percentile_5, results.median_criticality);
    EXPECT_LT(results.median_criticality, results.percentile_95);
    EXPECT_GT(results.error_factor, 1.0);
}

TEST_F(FMEAAnalysisGeneratorTest, CompleteAnalysis) {
    for (int i = 0; i < 5; ++i) {
        FailureMode mode;
        mode.failure_mode_id = "FM-FULL-" + std::to_string(i);
        mode.component_id = "COMP-FULL";
        mode.component_name = "Full Analysis Component";
        mode.failure_mode_description = "Full analysis mode " + std::to_string(i);
        mode.severity_category = static_cast<SeverityCategory>(1 + i % 5);
        mode.severity_rating = static_cast<SeverityRating>(3 + i);
        mode.occurrence_rating = static_cast<OccurrenceRating>(2 + i);
        mode.detection_rating = static_cast<DetectionRating>(3 + i);
        mode.failure_rate = 1e-5 * (i + 1);
        mode.mode_failure_probability = 0.2 * (i + 1);
        mode.conditional_probability = 0.5;
        mode.is_single_point_failure = (i == 0);
        generator_->addFailureMode(mode);
    }

    FMEAResults results = generator_->analyze();

    EXPECT_EQ(results.total_failure_modes, 5);
    EXPECT_EQ(results.system_name, "Test System");
    EXPECT_FALSE(results.analysis_date.empty());
    EXPECT_GT(results.total_rpn, 0);
    EXPECT_GT(results.max_rpn, 0);
    EXPECT_GT(results.average_rpn, 0);
    EXPECT_EQ(results.single_point_failures, 1);
    EXPECT_GT(results.total_criticality, 0);
    EXPECT_GT(results.computation_time_seconds, 0);
}

TEST_F(FMEAAnalysisGeneratorTest, AnalysisWithMonteCarlo) {
    addBasicTestMode();

    FMEAResults results = generator_->analyzeWithMonteCarlo(500);

    EXPECT_EQ(results.uncertainty.monte_carlo_samples, 500);
    EXPECT_GT(results.uncertainty.mean_criticality, 0);
    EXPECT_TRUE(results.calculation_method.find("Monte Carlo") != std::string::npos);
}

TEST_F(FMEAAnalysisGeneratorTest, RiskMatrixSVGGeneration) {
    addBasicTestMode();

    std::string svg = generator_->generateRiskMatrixSVG(800, 600);

    EXPECT_FALSE(svg.empty());
    EXPECT_TRUE(svg.find("<svg") != std::string::npos);
    EXPECT_TRUE(svg.find("</svg>") != std::string::npos);
    EXPECT_TRUE(svg.find("Risk Matrix") != std::string::npos);
}

TEST_F(FMEAAnalysisGeneratorTest, ParetoChartSVGGeneration) {
    for (int i = 0; i < 5; ++i) {
        FailureMode mode;
        mode.failure_mode_id = "FM-P-" + std::to_string(i);
        mode.component_id = "COMP-P";
        mode.component_name = "Pareto";
        mode.failure_mode_description = "Mode " + std::to_string(i);
        mode.severity_rating = static_cast<SeverityRating>(5 + i);
        mode.occurrence_rating = static_cast<OccurrenceRating>(3 + i);
        mode.detection_rating = static_cast<DetectionRating>(4 + i);
        mode.failure_rate = 1e-5;
        generator_->addFailureMode(mode);
    }

    std::string svg = generator_->generateParetoChartSVG(1000, 500);

    EXPECT_FALSE(svg.empty());
    EXPECT_TRUE(svg.find("<svg") != std::string::npos);
    EXPECT_TRUE(svg.find("Pareto") != std::string::npos);
}

TEST_F(FMEAAnalysisGeneratorTest, ARP4761ReportGeneration) {
    generator_->buildAutopilotFCCFMEA();

    FMEAResults results = generator_->analyze();

    FMEAReportConfig config;
    config.title = "FCC FMEA Report";
    config.document_number = "FMEA-001";
    config.revision = "A";
    config.author = "Test Author";
    config.approver = "Test Approver";
    config.include_risk_matrix = true;
    config.include_pareto_chart = true;
    config.include_criticality_matrix = true;
    config.include_uncertainty = false;
    config.include_traceability = true;
    config.include_recommendations = true;
    config.max_failure_modes_displayed = 50;

    std::string report = generator_->generateARP4761Report(results, config);

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("FAILURE MODES AND EFFECTS ANALYSIS") != std::string::npos);
    EXPECT_TRUE(report.find("ARP4761") != std::string::npos);
    EXPECT_TRUE(report.find("FCC") != std::string::npos);
}

TEST_F(FMEAAnalysisGeneratorTest, HTMLExport) {
    generator_->buildAutopilotFCCFMEA();
    FMEAResults results = generator_->analyze();

    std::string filepath = "/tmp/fmea_test_report.html";
    bool success = generator_->exportToHTML(filepath, results);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(filepath));

    std::ifstream file(filepath);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("<html") != std::string::npos);
    EXPECT_TRUE(content.find("FMEA") != std::string::npos);
    EXPECT_TRUE(content.find("svg") != std::string::npos);

    std::filesystem::remove(filepath);
}

TEST_F(FMEAAnalysisGeneratorTest, JSONExport) {
    addBasicTestMode();

    std::string filepath = "/tmp/fmea_test_export.json";
    bool success = generator_->exportToJSON(filepath);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(filepath));

    std::ifstream file(filepath);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("\"system_name\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"failure_modes\"") != std::string::npos);
    EXPECT_TRUE(content.find("FM-001") != std::string::npos);

    std::filesystem::remove(filepath);
}

TEST_F(FMEAAnalysisGeneratorTest, CSVExport) {
    addBasicTestMode();

    std::string filepath = "/tmp/fmea_test_export.csv";
    bool success = generator_->exportToCSV(filepath);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(filepath));

    std::ifstream file(filepath);
    std::string header;
    std::getline(file, header);
    file.close();

    EXPECT_TRUE(header.find("Mode ID") != std::string::npos);
    EXPECT_TRUE(header.find("RPN") != std::string::npos);
    EXPECT_TRUE(header.find("Criticality") != std::string::npos);

    std::filesystem::remove(filepath);
}

TEST_F(FMEAAnalysisGeneratorTest, Validation) {
    EXPECT_FALSE(generator_->validateAnalysis());

    auto errors = generator_->getValidationErrors();
    EXPECT_FALSE(errors.empty());
    EXPECT_TRUE(errors[0].find("No failure modes") != std::string::npos);

    addBasicTestMode();
    EXPECT_TRUE(generator_->validateAnalysis());
}

TEST_F(FMEAAnalysisGeneratorTest, ValidationWithMissingData) {
    FailureMode incomplete;
    incomplete.failure_mode_id = "FM-INC";
    incomplete.component_id = "";
    incomplete.component_name = "";
    incomplete.failure_mode_description = "";
    incomplete.severity_category = SeverityCategory::MAJOR;
    incomplete.failure_rate = 0;
    generator_->addFailureMode(incomplete);

    EXPECT_FALSE(generator_->validateAnalysis());

    auto errors = generator_->getValidationErrors();
    EXPECT_GT(errors.size(), 0);
}

TEST_F(FMEAAnalysisGeneratorTest, ClearFunction) {
    addBasicTestMode();
    EXPECT_EQ(generator_->getFailureModeCount(), 1);

    generator_->clear();

    EXPECT_EQ(generator_->getFailureModeCount(), 0);
    EXPECT_TRUE(generator_->getFailureModeIds().empty());
}

TEST_F(FMEAAnalysisGeneratorTest, BuiltInFCCFMEA) {
    generator_->buildAutopilotFCCFMEA();

    EXPECT_GT(generator_->getFailureModeCount(), 0);
    EXPECT_EQ(generator_->getSystemName(), "Flight Control Computer (FCC)");

    FMEAResults results = generator_->analyze();
    EXPECT_GT(results.total_failure_modes, 0);
    EXPECT_GT(results.total_rpn, 0);
}

TEST_F(FMEAAnalysisGeneratorTest, BuiltInSensorFMEA) {
    generator_->buildSensorInterfaceFMEA();

    EXPECT_GT(generator_->getFailureModeCount(), 0);
    EXPECT_EQ(generator_->getSystemName(), "Sensor Interface and Data Fusion");

    auto ccfs = generator_->getCommonCauseFailures();
    EXPECT_GT(ccfs.size(), 0);
}

TEST_F(FMEAAnalysisGeneratorTest, BuiltInFEPFMEA) {
    generator_->buildFlightEnvelopeProtectionFMEA();

    EXPECT_GT(generator_->getFailureModeCount(), 0);
    EXPECT_EQ(generator_->getSystemName(), "Flight Envelope Protection (FEP)");
}

TEST_F(FMEAAnalysisGeneratorTest, BuiltInStallProtectionFMEA) {
    generator_->buildStallProtectionFMEA();

    EXPECT_GT(generator_->getFailureModeCount(), 0);
    EXPECT_EQ(generator_->getSystemName(), "Stall Protection System (SPS)");

    auto spfs = generator_->getSinglePointFailures();
    EXPECT_EQ(spfs.size(), 0);
}

TEST_F(FMEAAnalysisGeneratorTest, BuiltInModeManagerFMEA) {
    generator_->buildModeManagerFMEA();

    EXPECT_GT(generator_->getFailureModeCount(), 0);
    EXPECT_EQ(generator_->getSystemName(), "Autopilot Mode Manager (AFDM)");
}

TEST_F(FMEAAnalysisGeneratorTest, RequirementTraceability) {
    FailureMode mode;
    mode.failure_mode_id = "FM-TRACE";
    mode.component_id = "COMP-TRACE";
    mode.component_name = "Traceable Component";
    mode.failure_mode_description = "Traceable mode";
    mode.severity_rating = SeverityRating::HIGH;
    mode.occurrence_rating = OccurrenceRating::LOW;
    mode.detection_rating = DetectionRating::MODERATE;
    mode.failure_rate = 1e-5;
    mode.requirement_ids = {"SR-FCC-01", "PR-FCC-02"};
    mode.hazard_ids = {"HAZ-001"};
    generator_->addFailureMode(mode);

    generator_->linkModeToRequirement("FM-TRACE", "DR-FCC-01");
    generator_->linkModeToHazard("FM-TRACE", "HAZ-002");

    FMEAResults results = generator_->analyze();

    EXPECT_GT(results.traced_requirements.size(), 0);
    EXPECT_GT(results.traced_hazards.size(), 0);
}

TEST_F(FMEAAnalysisGeneratorTest, HighRiskModeIdentification) {
    FailureMode high_mode;
    high_mode.failure_mode_id = "FM-HIGH-RISK";
    high_mode.component_id = "COMP-HR";
    high_mode.component_name = "High Risk";
    high_mode.failure_mode_description = "High risk mode";
    high_mode.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    high_mode.occurrence_rating = OccurrenceRating::HIGH;
    high_mode.detection_rating = DetectionRating::VERY_REMOTE;
    high_mode.failure_rate = 1e-4;
    generator_->addFailureMode(high_mode);

    auto high_risk = generator_->getHighRiskModes();
    auto above_threshold = generator_->getModesAboveRPNThreshold();

    EXPECT_EQ(high_risk.size(), 1);
    EXPECT_EQ(above_threshold.size(), 1);
    EXPECT_EQ(high_risk[0].failure_mode_id, "FM-HIGH-RISK");
}

TEST_F(FMEAAnalysisGeneratorTest, LatentFailureTracking) {
    FailureMode latent;
    latent.failure_mode_id = "FM-LATENT";
    latent.component_id = "COMP-LAT";
    latent.component_name = "Latent Component";
    latent.failure_mode_description = "Latent failure";
    latent.severity_rating = SeverityRating::MODERATE;
    latent.occurrence_rating = OccurrenceRating::LOW;
    latent.detection_rating = DetectionRating::VERY_REMOTE;
    latent.failure_rate = 1e-5;
    latent.is_latent_failure = true;
    generator_->addFailureMode(latent);

    auto latent_modes = generator_->getLatentFailures();

    EXPECT_EQ(latent_modes.size(), 1);
    EXPECT_TRUE(latent_modes[0].is_latent_failure);
}

TEST_F(FMEAAnalysisGeneratorTest, ComplianceStatement) {
    FailureMode safe_mode;
    safe_mode.failure_mode_id = "FM-SAFE";
    safe_mode.component_id = "COMP-SAFE";
    safe_mode.component_name = "Safe Component";
    safe_mode.failure_mode_description = "Safe mode";
    safe_mode.severity_rating = SeverityRating::MINOR;
    safe_mode.occurrence_rating = OccurrenceRating::ALMOST_IMPOSSIBLE;
    safe_mode.detection_rating = DetectionRating::ALMOST_CERTAIN;
    safe_mode.failure_rate = 1e-8;
    safe_mode.is_single_point_failure = false;
    generator_->addFailureMode(safe_mode);

    FMEAResults results = generator_->analyze();

    EXPECT_TRUE(results.meets_safety_objectives);
    EXPECT_TRUE(results.compliance_statement.find("mitigated") != std::string::npos);
}

TEST_F(FMEAAnalysisGeneratorTest, NonComplianceStatement) {
    FailureMode spf;
    spf.failure_mode_id = "FM-UNSAFE";
    spf.component_id = "COMP-UNSAFE";
    spf.component_name = "Unsafe Component";
    spf.failure_mode_description = "Unsafe SPF";
    spf.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    spf.occurrence_rating = OccurrenceRating::HIGH;
    spf.detection_rating = DetectionRating::ALMOST_IMPOSSIBLE;
    spf.failure_rate = 1e-4;
    spf.is_single_point_failure = true;
    generator_->addFailureMode(spf);

    FMEAResults results = generator_->analyze();

    EXPECT_FALSE(results.meets_safety_objectives);
    EXPECT_TRUE(results.compliance_statement.find("WARNING") != std::string::npos);
}

}  // namespace test
}  // namespace fmea
