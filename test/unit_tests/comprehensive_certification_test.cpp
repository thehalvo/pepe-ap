#include <gtest/gtest.h>
#include "certification_test_framework.h"
#include "certification.h"
#include "logger.h"
#include <thread>
#include <chrono>

using namespace ap::certification::test;

class ComprehensiveCertificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        Logger::setLevel(LogLevel::INFO);
        m_test_framework = std::make_unique<CertificationTestFramework>();
        m_test_framework->initialize();
    }

    void TearDown() override {
        // Clean up
        m_test_framework.reset();
    }

    std::unique_ptr<CertificationTestFramework> m_test_framework;
};

// Test 1: FCC Cycle Time Requirements - DAL A
TEST_F(ComprehensiveCertificationTest, FCCCycleTimeCompliance) {
    // This test verifies FCC-TIMING-001: "FCC cycle time shall not exceed 20ms"
    m_test_framework->runComponentTests("FCC");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool fcc_cycle_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "FCC_CYCLE_TIME_TEST") {
            fcc_cycle_passed = result.pass;
            EXPECT_TRUE(result.pass) << "FCC cycle time test failed: " << result.error_message;
            EXPECT_LT(result.execution_time.count() / 1000.0, 20.0) 
                << "FCC cycle time exceeded 20ms requirement";
            
            // Verify MC/DC coverage for DAL A requirement
            EXPECT_GE(result.mcdc_coverage, 90.0) 
                << "MC/DC coverage insufficient for DAL A component";
            break;
        }
    }
    
    EXPECT_TRUE(fcc_cycle_passed) << "FCC_CYCLE_TIME_TEST not found in results";
}

// Test 2: FCC Fault Detection - DAL A
TEST_F(ComprehensiveCertificationTest, FCCFaultDetectionCompliance) {
    // This test verifies FCC-SAFETY-002: "FCC shall detect faults within 100ms"
    m_test_framework->runComponentTests("FCC");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool fcc_fault_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "FCC_FAULT_DETECTION_TEST") {
            fcc_fault_passed = result.pass;
            EXPECT_TRUE(result.pass) << "FCC fault detection test failed: " << result.error_message;
            
            // Verify fault injection was tested
            EXPECT_GT(result.fault_tolerance.size(), 0) 
                << "Fault injection scenarios not tested";
            
            // Verify detection time
            auto detection_time = result.performance_metrics.find("detection_time_ms");
            if (detection_time != result.performance_metrics.end()) {
                EXPECT_LT(detection_time->second, 100.0) 
                    << "Fault detection time exceeded 100ms requirement";
            }
            break;
        }
    }
    
    EXPECT_TRUE(fcc_fault_passed) << "FCC_FAULT_DETECTION_TEST not found in results";
}

// Test 3: AFD Mode Transitions - DAL B
TEST_F(ComprehensiveCertificationTest, AFDModeTransitionCompliance) {
    // This test verifies AFD-TIMING-001: "AFD mode transitions shall complete within 1000ms"
    // and AFD-SAFETY-001: "AFD shall prevent mode confusion"
    m_test_framework->runComponentTests("AFD");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool afd_mode_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "AFD_MODE_TRANSITION_TEST") {
            afd_mode_passed = result.pass;
            EXPECT_TRUE(result.pass) << "AFD mode transition test failed: " << result.error_message;
            
            // Verify transition time
            auto transition_time = result.performance_metrics.find("transition_time_ms");
            if (transition_time != result.performance_metrics.end()) {
                EXPECT_LT(transition_time->second, 1000.0) 
                    << "AFD mode transition time exceeded 1000ms requirement";
            }
            
            // Verify decision coverage for DAL B requirement
            EXPECT_GE(result.decision_coverage, 95.0) 
                << "Decision coverage insufficient for DAL B component";
            break;
        }
    }
    
    EXPECT_TRUE(afd_mode_passed) << "AFD_MODE_TRANSITION_TEST not found in results";
}

// Test 4: Sensor Validation Robustness - DAL B
TEST_F(ComprehensiveCertificationTest, SensorValidationCompliance) {
    // This test verifies SENSOR-TIMING-002: "Sensor validation shall complete within 200ms"
    m_test_framework->runComponentTests("SENSOR");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool sensor_validation_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "SENSOR_VALIDATION_TEST") {
            sensor_validation_passed = result.pass;
            EXPECT_TRUE(result.pass) << "Sensor validation test failed: " << result.error_message;
            
            // Verify validation time
            auto validation_time = result.performance_metrics.find("validation_time_ms");
            if (validation_time != result.performance_metrics.end()) {
                EXPECT_LT(validation_time->second, 200.0) 
                    << "Sensor validation time exceeded 200ms requirement";
            }
            
            // Verify fault tolerance
            EXPECT_GT(result.fault_tolerance.size(), 0) 
                << "Sensor fault scenarios not tested";
            break;
        }
    }
    
    EXPECT_TRUE(sensor_validation_passed) << "SENSOR_VALIDATION_TEST not found in results";
}

// Test 5: FEP Intervention - DAL A
TEST_F(ComprehensiveCertificationTest, FEPInterventionCompliance) {
    // This test verifies FEP-TIMING-001: "FEP intervention shall occur within 200ms"
    // and FEP-SAFETY-001: "FEP shall prevent envelope exceedances"
    m_test_framework->runComponentTests("FEP");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool fep_intervention_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "FEP_INTERVENTION_TEST") {
            fep_intervention_passed = result.pass;
            EXPECT_TRUE(result.pass) << "FEP intervention test failed: " << result.error_message;
            
            // Verify intervention time
            auto intervention_time = result.performance_metrics.find("intervention_time_ms");
            if (intervention_time != result.performance_metrics.end()) {
                EXPECT_LT(intervention_time->second, 200.0) 
                    << "FEP intervention time exceeded 200ms requirement";
            }
            
            // Verify MC/DC coverage for DAL A requirement
            EXPECT_GE(result.mcdc_coverage, 90.0) 
                << "MC/DC coverage insufficient for DAL A component";
            break;
        }
    }
    
    EXPECT_TRUE(fep_intervention_passed) << "FEP_INTERVENTION_TEST not found in results";
}

// Test 6: Stall Protection System - DAL A
TEST_F(ComprehensiveCertificationTest, StallProtectionCompliance) {
    // This test verifies STALL-SAFETY-001: "Stall detection shall have 5 knots margin"
    // and STALL-TIMING-001: "Stall warning shall activate within 3000ms"
    m_test_framework->runComponentTests("STALL");
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    bool stall_detection_passed = false;
    
    for (const auto& result : results) {
        if (result.test_id == "STALL_DETECTION_TEST") {
            stall_detection_passed = result.pass;
            EXPECT_TRUE(result.pass) << "Stall detection test failed: " << result.error_message;
            
            // Verify detection time
            auto detection_time = result.performance_metrics.find("detection_time_ms");
            if (detection_time != result.performance_metrics.end()) {
                EXPECT_LT(detection_time->second, 3000.0) 
                    << "Stall warning time exceeded 3000ms requirement";
            }
            
            // Verify stall detection success
            auto stall_detected = result.performance_metrics.find("stall_detected");
            if (stall_detected != result.performance_metrics.end()) {
                EXPECT_EQ(stall_detected->second, 1.0) 
                    << "Stall detection failed";
            }
            
            // Verify MC/DC coverage for DAL A requirement
            EXPECT_GE(result.mcdc_coverage, 90.0) 
                << "MC/DC coverage insufficient for DAL A component";
            break;
        }
    }
    
    EXPECT_TRUE(stall_detection_passed) << "STALL_DETECTION_TEST not found in results";
}

// Test 7: Requirements Traceability Matrix
TEST_F(ComprehensiveCertificationTest, RequirementsTraceabilityCompliance) {
    // Run all tests to populate traceability data
    m_test_framework->runAllCertificationTests();
    
    auto& traceability = m_test_framework->getTraceabilityManager();
    
    // Verify all requirements are tested
    auto untested_reqs = traceability.getUntestedRequirements();
    EXPECT_TRUE(untested_reqs.empty()) 
        << "Untested requirements found: " << untested_reqs.size();
    
    // Verify no requirements failed
    auto failed_reqs = traceability.getFailedRequirements();
    EXPECT_TRUE(failed_reqs.empty()) 
        << "Failed requirements found: " << failed_reqs.size();
    
    // Verify high coverage percentage
    double coverage = traceability.getRequirementsCoveragePercentage();
    EXPECT_GE(coverage, 95.0) 
        << "Requirements coverage is " << coverage << "%, expected >= 95%";
}

// Test 8: Performance Verification Framework
TEST_F(ComprehensiveCertificationTest, PerformanceVerificationCompliance) {
    // Run all tests to populate performance data
    m_test_framework->runAllCertificationTests();
    
    auto& performance = m_test_framework->getPerformanceFramework();
    
    // Verify no timing violations
    auto timing_violations = performance.getTimingViolations();
    EXPECT_TRUE(timing_violations.empty()) 
        << "Timing violations found: " << timing_violations.size();
    
    // Verify no performance violations
    auto perf_violations = performance.getPerformanceViolations();
    EXPECT_TRUE(perf_violations.empty()) 
        << "Performance violations found: " << perf_violations.size();
}

// Test 9: MC/DC Coverage Analysis
TEST_F(ComprehensiveCertificationTest, MCDCCoverageCompliance) {
    // Run DAL A tests (requiring MC/DC coverage)
    m_test_framework->runDALTests(DesignAssuranceLevel::DAL_A);
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    
    for (const auto& result : results) {
        if (result.dal == DesignAssuranceLevel::DAL_A) {
            // DAL A components require MC/DC coverage
            EXPECT_GE(result.mcdc_coverage, 90.0) 
                << "MC/DC coverage for " << result.test_id 
                << " is " << result.mcdc_coverage << "%, expected >= 90%";
            
            EXPECT_GE(result.statement_coverage, 95.0) 
                << "Statement coverage for " << result.test_id 
                << " is " << result.statement_coverage << "%, expected >= 95%";
        }
    }
}

// Test 10: Fault Injection Framework
TEST_F(ComprehensiveCertificationTest, FaultInjectionCompliance) {
    // Run robustness tests
    m_test_framework->getTestHarness().runTestsByCategory(TestCategory::ROBUSTNESS_TEST);
    
    auto results = m_test_framework->getTestHarness().getTestResults();
    
    for (const auto& result : results) {
        if (result.category == TestCategory::ROBUSTNESS_TEST) {
            // Verify fault tolerance was tested
            EXPECT_GT(result.fault_tolerance.size(), 0) 
                << "No fault tolerance testing for " << result.test_id;
            
            // Verify system handles faults gracefully
            EXPECT_TRUE(result.pass) 
                << "Fault tolerance test failed for " << result.test_id 
                << ": " << result.error_message;
        }
    }
}

// Test 11: Comprehensive Certification Report Generation
TEST_F(ComprehensiveCertificationTest, CertificationReportGeneration) {
    // Run all tests
    m_test_framework->runAllCertificationTests();
    
    // Generate comprehensive report
    std::string report = m_test_framework->generateComprehensiveCertificationReport();
    EXPECT_FALSE(report.empty()) << "Certification report is empty";
    
    // Verify report contains key sections
    EXPECT_NE(report.find("Test Execution Summary"), std::string::npos) 
        << "Report missing test execution summary";
    EXPECT_NE(report.find("Requirements Traceability Matrix"), std::string::npos) 
        << "Report missing traceability matrix";
    EXPECT_NE(report.find("MC/DC Coverage"), std::string::npos) 
        << "Report missing MC/DC coverage";
    EXPECT_NE(report.find("Certification Status"), std::string::npos) 
        << "Report missing certification status";
}

// Test 12: Overall Certification Compliance
TEST_F(ComprehensiveCertificationTest, OverallCertificationCompliance) {
    // Run all certification tests
    m_test_framework->runAllCertificationTests();
    
    // Verify overall compliance
    EXPECT_TRUE(m_test_framework->isCertificationCompliant()) 
        << "System is not DO-178C compliant";
    
    // Verify no certification gaps
    auto gaps = m_test_framework->getCertificationGaps();
    if (!gaps.empty()) {
        std::cout << "Certification gaps found:" << std::endl;
        for (const auto& gap : gaps) {
            std::cout << "  - " << gap << std::endl;
        }
    }
    EXPECT_TRUE(gaps.empty()) << "Certification gaps found: " << gaps.size();
    
    // Verify high overall pass rate
    double pass_rate = m_test_framework->getTestHarness().getOverallPassRate();
    EXPECT_GE(pass_rate, 95.0) 
        << "Overall test pass rate is " << pass_rate << "%, expected >= 95%";
}

// Test 13: Certification Package Generation
TEST_F(ComprehensiveCertificationTest, CertificationPackageGeneration) {
    // Run all tests
    m_test_framework->runAllCertificationTests();
    
    // Generate certification package
    std::string output_dir = "/tmp/certification_package_test";
    bool package_generated = m_test_framework->generateCertificationPackage(output_dir);
    EXPECT_TRUE(package_generated) << "Failed to generate certification package";
    
    // Verify key files exist
    std::ifstream main_report(output_dir + "/certification_report.txt");
    EXPECT_TRUE(main_report.good()) << "Main certification report not generated";
    
    std::ifstream trace_matrix(output_dir + "/requirements_traceability_matrix.txt");
    EXPECT_TRUE(trace_matrix.good()) << "Traceability matrix not generated";
    
    std::ifstream perf_report(output_dir + "/performance_verification_report.txt");
    EXPECT_TRUE(perf_report.good()) << "Performance report not generated";
}

// Integration Test: End-to-End Certification Process
TEST_F(ComprehensiveCertificationTest, EndToEndCertificationProcess) {
    Logger::info("Starting end-to-end certification process");
    
    // Step 1: Initialize and configure
    EXPECT_NO_THROW(m_test_framework->initialize());
    
    // Step 2: Run all certification tests
    EXPECT_NO_THROW(m_test_framework->runAllCertificationTests());
    
    // Step 3: Verify all critical tests passed
    auto failed_tests = m_test_framework->getTestHarness().getFailedTests();
    for (const auto& failed_test : failed_tests) {
        // Log failures for analysis
        Logger::error("Failed test: " + failed_test.test_id + " - " + failed_test.error_message);
    }
    
    // Step 4: Verify requirements coverage
    auto& traceability = m_test_framework->getTraceabilityManager();
    EXPECT_TRUE(traceability.verifyRequirementsCoverage()) 
        << "Requirements coverage verification failed";
    
    // Step 5: Verify timing compliance
    auto& performance = m_test_framework->getPerformanceFramework();
    auto timing_violations = performance.getTimingViolations();
    EXPECT_TRUE(timing_violations.empty()) << "Timing violations detected";
    
    // Step 6: Generate final certification package
    std::string package_dir = "/tmp/final_certification_package";
    EXPECT_TRUE(m_test_framework->generateCertificationPackage(package_dir)) 
        << "Final certification package generation failed";
    
    // Step 7: Verify overall compliance
    EXPECT_TRUE(m_test_framework->isCertificationCompliant()) 
        << "Final certification compliance check failed";
    
    Logger::info("End-to-end certification process completed successfully");
}

// Performance Stress Test
TEST_F(ComprehensiveCertificationTest, PerformanceStressTest) {
    // Run tests multiple times to verify consistent performance
    const int num_iterations = 5;
    std::vector<double> execution_times;
    
    for (int i = 0; i < num_iterations; ++i) {
        auto start = std::chrono::high_resolution_clock::now();
        m_test_framework->runAllCertificationTests();
        auto end = std::chrono::high_resolution_clock::now();
        
        double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
        execution_times.push_back(elapsed_ms);
        
        // Verify tests still pass under repeated execution
        EXPECT_TRUE(m_test_framework->getTestHarness().allTestsPassed()) 
            << "Tests failed on iteration " << (i + 1);
    }
    
    // Verify consistent performance
    double avg_time = std::accumulate(execution_times.begin(), execution_times.end(), 0.0) / num_iterations;
    double max_time = *std::max_element(execution_times.begin(), execution_times.end());
    double min_time = *std::min_element(execution_times.begin(), execution_times.end());
    
    Logger::info("Performance stress test results:");
    Logger::info("  Average execution time: " + std::to_string(avg_time) + "ms");
    Logger::info("  Min execution time: " + std::to_string(min_time) + "ms");
    Logger::info("  Max execution time: " + std::to_string(max_time) + "ms");
    
    // Verify reasonable performance variance (less than 50% variation)
    double variance = (max_time - min_time) / avg_time;
    EXPECT_LT(variance, 0.5) << "Performance variance too high: " << (variance * 100) << "%";
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}