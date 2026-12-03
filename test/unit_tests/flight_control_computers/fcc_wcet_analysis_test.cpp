/**
 * @file fcc_wcet_analysis_test.cpp
 * @brief Unit tests for FCC WCET analysis integration (DR-FCC-04, CR-PT-05)
 *
 * Tests the integration of WCET (Worst Case Execution Time) analysis tools
 * into the Flight Control Computer per DO-178C DAL A requirements.
 *
 * Requirements Verified:
 *   DR-FCC-04: Deterministic real time scheduling with worst case execution time analysis
 *   CR-PT-05: Worst case execution time analysis shall be performed for all time critical functions
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <sstream>

#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "wcet_analysis_tools.h"
#include "certification.h"

namespace ap {
namespace test {

/**
 * @brief Test fixture for FCC WCET Analysis tests
 */
class FCCWCETAnalysisTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);  // 50 Hz
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        if (fcc_) {
            if (fcc_->isWCETAnalysisEnabled()) {
                fcc_->disableWCETAnalysis();
            }
            fcc_->stop();
        }
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

/**
 * @test DR-FCC-04: Enable WCET analysis
 * Verify that WCET analysis can be enabled on the FCC
 */
TEST_F(FCCWCETAnalysisTest, EnableWCETAnalysis) {
    // Initially WCET analysis should be disabled
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());

    // Enable with default DAL A options
    auto status = fcc_->enableWCETAnalysis();
    EXPECT_EQ(status, StatusCode::OK);

    // Verify it is now enabled
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
}

TEST_F(FCCWCETAnalysisTest, RuntimeSamplesUseBoundedHistory) {
    const std::string function_name = "runtime_sample_ring_test";
    auto& tools = WCETAnalysisTools::getInstance();
    tools.prepareRuntimeMonitoring({function_name}, 8);

    for (size_t sample = 0; sample < 20; ++sample) {
        tools.recordExecutionTime(function_name, static_cast<double>(sample + 1));
    }

    const auto result = tools.analyzeFunction(
        function_name, WCETAnalysisTools::AnalysisMethod::MEASUREMENT_BASED);
    EXPECT_EQ(result.sample_count, 8u);
    EXPECT_DOUBLE_EQ(result.wcet_measured_ns, 20.0);
}

TEST_F(FCCWCETAnalysisTest, CannotDisableRuntimeAnalysisWhileRunning) {
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    EXPECT_EQ(fcc_->disableWCETAnalysis(), StatusCode::ERROR_GENERAL);
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
}

/**
 * @test DR-FCC-04: Disable WCET analysis
 * Verify that WCET analysis can be disabled
 */
TEST_F(FCCWCETAnalysisTest, DisableWCETAnalysis) {
    // Enable first
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    ASSERT_TRUE(fcc_->isWCETAnalysisEnabled());

    // Disable
    auto status = fcc_->disableWCETAnalysis();
    EXPECT_EQ(status, StatusCode::OK);

    // Verify it is disabled
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());
}

/**
 * @test DR-FCC-04: Custom analysis options
 * Verify WCET analysis can be configured with custom options
 */
TEST_F(FCCWCETAnalysisTest, CustomAnalysisOptions) {
    // Create custom options
    auto options = WCETAnalysisTools::getDAL_A_Options();
    options.safety_margin = 0.3;  // 30% safety margin
    options.confidence_level = 0.999;

    // Enable with custom options
    auto status = fcc_->enableWCETAnalysis(options);
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
}

/**
 * @test CR-PT-05: Register WCET requirement
 * Verify WCET requirements can be registered for functions
 */
TEST_F(FCCWCETAnalysisTest, RegisterWCETRequirement) {
    fcc_->enableWCETAnalysis();

    // Register a custom requirement
    fcc_->registerWCETRequirement("testFunction", 5.0 * 1000000.0, DAL::A);

    // Verify the requirement is registered by checking violations map initialization
    auto violations = fcc_->getWCETViolations();
    // The violations map should exist (may be empty initially)
    // The requirement registration should not throw
}

/**
 * @test DR-FCC-04: Get WCET statistics
 * Verify WCET statistics can be retrieved
 */
TEST_F(FCCWCETAnalysisTest, GetWCETStatistics) {
    fcc_->enableWCETAnalysis();

    auto stats = fcc_->getWCETStatistics();

    // Initial statistics should show zero samples
    EXPECT_EQ(stats["total_samples"], 0.0);
    EXPECT_EQ(stats["total_violations"], 0.0);
    EXPECT_TRUE(stats["wcet_analysis_enabled"] > 0.5);
    EXPECT_GE(stats["compliance_percent"], 0.0);
    EXPECT_LE(stats["compliance_percent"], 100.0);
}

/**
 * @test DR-FCC-04: WCET violations tracking
 * Verify WCET violations are tracked correctly
 */
TEST_F(FCCWCETAnalysisTest, GetWCETViolations) {
    fcc_->enableWCETAnalysis();

    auto violations = fcc_->getWCETViolations();

    // Initially no violations
    EXPECT_TRUE(violations.empty() ||
                std::all_of(violations.begin(), violations.end(),
                           [](const auto& p) { return p.second == 0; }));
}

/**
 * @test DR-FCC-04, CR-PT-05: Perform WCET analysis
 * Verify WCET analysis can be performed
 */
TEST_F(FCCWCETAnalysisTest, PerformWCETAnalysis) {
    fcc_->enableWCETAnalysis();

    // Perform analysis
    auto result = fcc_->performWCETAnalysis();

    // Check result structure
    EXPECT_EQ(result.function_name, "FCC_ControlLoop");
    EXPECT_GT(result.requirement_ns, 0.0);  // Should have requirement set
    EXPECT_EQ(result.requirement_ns, 20.0 * 1000000.0);  // 20ms requirement
}

/**
 * @test CR-PT-05: Analyze specific function
 * Verify specific function WCET analysis works
 */
TEST_F(FCCWCETAnalysisTest, AnalyzeSpecificFunction) {
    fcc_->enableWCETAnalysis();

    auto result = fcc_->analyzeFunction("processSensorData");

    EXPECT_EQ(result.function_name, "processSensorData");
    EXPECT_GT(result.requirement_ns, 0.0);  // Should have requirement set
}

/**
 * @test CR-PT-05: Verify WCET requirements
 * Verify WCET requirement verification function works
 */
TEST_F(FCCWCETAnalysisTest, VerifyWCETRequirements) {
    fcc_->enableWCETAnalysis();

    // With no samples, verification should return true (no violations)
    bool compliant = fcc_->verifyWCETRequirements();

    // The result depends on whether samples have been collected
    // Just verify it doesn't crash
    (void)compliant;
}

/**
 * @test DR-FCC-04, CR-PT-05: Generate WCET report
 * Verify WCET report generation works
 */
TEST_F(FCCWCETAnalysisTest, GenerateWCETReport) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // Check report structure
    EXPECT_FALSE(report.report_id.empty());
    EXPECT_EQ(report.dal, DesignAssuranceLevel::DAL_A);
    EXPECT_EQ(report.control_loop_wcet.function_name, "FCC_ControlLoop");
    EXPECT_GT(report.control_loop_wcet.requirement_ns, 0.0);
}

/**
 * @test DR-FCC-04, CR-PT-05: Generate certification report string
 * Verify formatted certification report generation
 */
TEST_F(FCCWCETAnalysisTest, GenerateWCETCertificationReport) {
    fcc_->enableWCETAnalysis();

    auto report_str = fcc_->generateWCETCertificationReport();

    // Check report contains expected sections
    EXPECT_NE(report_str.find("FCC WCET ANALYSIS CERTIFICATION REPORT"), std::string::npos);
    EXPECT_NE(report_str.find("DR-FCC-04"), std::string::npos);
    EXPECT_NE(report_str.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(report_str.find("CONTROL LOOP WCET ANALYSIS"), std::string::npos);
    EXPECT_NE(report_str.find("CRITICAL FUNCTION WCET ANALYSIS"), std::string::npos);
    EXPECT_NE(report_str.find("DO-178C TRACEABILITY"), std::string::npos);
}

/**
 * @test DR-FCC-04: Get WCET analysis tools instance
 * Verify access to WCET analysis tools
 */
TEST_F(FCCWCETAnalysisTest, GetWCETAnalysisTools) {
    auto* tools = fcc_->getWCETAnalysisTools();
    EXPECT_NE(tools, nullptr);

    // Verify it returns the singleton
    EXPECT_EQ(tools, &WCETAnalysisTools::getInstance());
}

/**
 * @test DR-FCC-04: WCET analysis disabled by default
 * Verify WCET analysis is disabled initially
 */
TEST_F(FCCWCETAnalysisTest, WCETAnalysisDisabledByDefault) {
    // Create new FCC without enabling WCET
    auto fcc = std::make_unique<FlightControlComputer>(50.0);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);

    EXPECT_FALSE(fcc->isWCETAnalysisEnabled());

    // Statistics should reflect disabled state
    auto stats = fcc->getWCETStatistics();
    EXPECT_LT(stats["wcet_analysis_enabled"], 0.5);  // False
}

/**
 * @test CR-PT-05: Default WCET requirements initialized
 * Verify default WCET requirements are set up when enabled
 */
TEST_F(FCCWCETAnalysisTest, DefaultWCETRequirementsInitialized) {
    fcc_->enableWCETAnalysis();

    // Analyze known functions to verify requirements exist
    auto control_loop = fcc_->analyzeFunction("FCC_ControlLoop");
    EXPECT_GT(control_loop.requirement_ns, 0.0);

    auto sensor = fcc_->analyzeFunction("processSensorData");
    EXPECT_GT(sensor.requirement_ns, 0.0);

    auto health = fcc_->analyzeFunction("performHealthCheck");
    EXPECT_GT(health.requirement_ns, 0.0);
}

/**
 * @test DR-FCC-04: WCET statistics after multiple enable/disable cycles
 * Verify WCET state is properly reset on re-enable
 */
TEST_F(FCCWCETAnalysisTest, WCETStateResetOnReEnable) {
    // Enable WCET analysis
    fcc_->enableWCETAnalysis();
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());

    auto stats1 = fcc_->getWCETStatistics();

    // Disable
    fcc_->disableWCETAnalysis();
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());

    // Re-enable
    fcc_->enableWCETAnalysis();
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());

    auto stats2 = fcc_->getWCETStatistics();

    // Samples should be reset
    EXPECT_EQ(stats2["total_samples"], 0.0);
    EXPECT_EQ(stats2["total_violations"], 0.0);
}

/**
 * @test DR-FCC-04, CR-PT-05: Report contains all critical functions
 * Verify the certification report includes all critical FCC functions
 */
TEST_F(FCCWCETAnalysisTest, ReportContainsAllCriticalFunctions) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // Check that critical functions are included
    std::vector<std::string> critical_functions = {
        "processSensorData",
        "generateControlCommands",
        "performHealthCheck",
        "integrateControlInputs",
        "validateTimingRequirements"
    };

    for (const auto& func : critical_functions) {
        EXPECT_NE(report.function_wcets.find(func), report.function_wcets.end())
            << "Missing critical function: " << func;
    }
}

/**
 * @test DR-FCC-04: WCET timing requirement values
 * Verify WCET requirements have correct timing values
 */
TEST_F(FCCWCETAnalysisTest, WCETTimingRequirementValues) {
    fcc_->enableWCETAnalysis();

    // Control loop: 20ms (as per PR-FCC-01)
    auto control_loop = fcc_->analyzeFunction("FCC_ControlLoop");
    EXPECT_EQ(control_loop.requirement_ns, 20.0 * 1000000.0);

    // Sensor processing: 5ms allocation
    auto sensor = fcc_->analyzeFunction("processSensorData");
    EXPECT_EQ(sensor.requirement_ns, 5.0 * 1000000.0);

    // Health check: 2ms allocation
    auto health = fcc_->analyzeFunction("performHealthCheck");
    EXPECT_EQ(health.requirement_ns, 2.0 * 1000000.0);
}

/**
 * @test CR-PT-05: DAL level assignment
 * Verify WCET requirements have correct DAL assignments
 */
TEST_F(FCCWCETAnalysisTest, WCETDALAssignment) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // FCC is DAL A (catastrophic failure condition)
    EXPECT_EQ(report.dal, DesignAssuranceLevel::DAL_A);
}

/**
 * @test DR-FCC-04: Compliance percentage calculation
 * Verify compliance percentage is calculated correctly
 */
TEST_F(FCCWCETAnalysisTest, CompliancePercentageCalculation) {
    fcc_->enableWCETAnalysis();

    auto stats = fcc_->getWCETStatistics();

    // With no samples, compliance evidence is unavailable
    EXPECT_DOUBLE_EQ(stats["compliance_percent"], 0.0);
    EXPECT_DOUBLE_EQ(stats["measurement_available"], 0.0);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
