#ifndef CERTIFICATION_TEST_FRAMEWORK_H
#define CERTIFICATION_TEST_FRAMEWORK_H

#include "certification.h"
#include "certification_test_utilities.h"
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <memory>
#include <fstream>
#include <sstream>
#include <random>
#include <chrono>

/**
 * @file certification_test_framework.h
 * @brief Comprehensive test coverage infrastructure for DO-178C certification
 *
 * This file provides a complete test coverage framework for ensuring
 * DO-178C compliance across all autopilot components. It implements:
 * - Automated test harness for all safety-critical components
 * - MC/DC coverage analysis and verification
 * - Requirements traceability matrix
 * - Fault injection testing framework
 * - Timing verification and performance measurement
 * - Automated certification report generation
 */

namespace ap {
namespace certification {
namespace test {

/**
 * @brief Fault injection types for robustness testing
 */
enum class FaultType {
    SENSOR_FAILURE,      ///< Sensor data corruption or loss
    ACTUATOR_FAILURE,    ///< Control surface actuator malfunction
    COMMUNICATION_LOSS,  ///< Inter-component communication failure
    TIMING_VIOLATION,    ///< Timing constraint violation
    MEMORY_CORRUPTION,   ///< Memory corruption simulation
    POWER_LOSS,         ///< Power supply interruption
    SOFTWARE_EXCEPTION,  ///< Software runtime exception
    HARDWARE_FAULT      ///< Hardware component failure
};

/**
 * @brief Test categories aligned with DO-178C objectives
 */
enum class TestCategory {
    UNIT_TEST,           ///< Individual component testing
    INTEGRATION_TEST,    ///< Component integration testing
    SYSTEM_TEST,        ///< System-level testing
    SAFETY_TEST,        ///< Safety-critical functionality testing
    PERFORMANCE_TEST,   ///< Performance and timing testing
    ROBUSTNESS_TEST,    ///< Fault tolerance and robustness testing
    REGRESSION_TEST     ///< Regression testing for verification
};

/**
 * @brief Test execution configuration
 */
struct TestConfiguration {
    std::string test_id;
    std::string component;
    TestCategory category;
    DesignAssuranceLevel dal;
    std::vector<std::string> requirement_ids;
    std::map<std::string, std::string> parameters;
    bool requires_fault_injection;
    std::vector<FaultType> fault_types;
    int max_execution_time_ms;
    bool requires_mcdc_analysis;
};

/**
 * @brief Comprehensive test result with certification evidence
 */
struct FrameworkCertificationTestResult {
    std::string test_id;
    std::string component;
    TestCategory category;
    DesignAssuranceLevel dal;
    std::vector<std::string> requirement_ids;
    bool pass;
    std::string evidence;
    std::chrono::microseconds execution_time;
    double statement_coverage;
    double decision_coverage;
    double mcdc_coverage;
    std::map<FaultType, bool> fault_tolerance;
    std::map<std::string, double> performance_metrics;
    std::string error_message;
};

/**
 * @brief Test execution context for state management
 */
class TestExecutionContext {
public:
    TestExecutionContext();
    ~TestExecutionContext();
    
    void setTestConfiguration(const TestConfiguration& config);
    void enableFaultInjection(FaultType fault_type, double probability = 1.0);
    void disableFaultInjection();
    void setPerformanceMonitoring(bool enabled);
    void setCoverageMonitoring(bool enabled);
    
    bool isFaultInjectionEnabled(FaultType fault_type) const;
    double getFaultProbability(FaultType fault_type) const;
    
    void recordCoverageData(const std::string& function, const std::string& branch, bool executed);
    void recordPerformanceMetric(const std::string& metric, double value);
    
    double getStatementCoverage() const;
    double getDecisionCoverage() const;
    double getMCDCCoverage() const;
    
private:
    TestConfiguration m_config;
    std::map<FaultType, double> m_fault_probabilities;
    bool m_performance_monitoring;
    bool m_coverage_monitoring;
    std::map<std::string, std::map<std::string, bool>> m_coverage_data;
    std::map<std::string, double> m_performance_metrics;
    std::mt19937 m_random_generator;
};

/**
 * @brief Fault injector for robustness testing
 */
class FaultInjector {
public:
    FaultInjector();
    ~FaultInjector();
    
    void configureFault(FaultType fault_type, double probability, 
                       const std::map<std::string, std::string>& parameters);
    
    bool shouldInjectFault(FaultType fault_type);
    void injectSensorFault(const std::string& sensor_name, double& value);
    void injectActuatorFault(const std::string& actuator_name, double& command);
    void injectCommunicationFault(bool& communication_available);
    void injectTimingFault(int& delay_ms);
    void injectMemoryFault();
    void injectPowerFault(bool& power_available);
    void injectSoftwareException();
    void injectHardwareFault(const std::string& component_name, bool& available);
    
    void resetFaults();
    std::map<FaultType, int> getFaultStatistics() const;
    
private:
    std::map<FaultType, double> m_fault_probabilities;
    std::map<FaultType, std::map<std::string, std::string>> m_fault_parameters;
    std::map<FaultType, int> m_fault_counts;
    std::mt19937 m_random_generator;
    std::uniform_real_distribution<double> m_distribution;
};

/**
 * @brief MC/DC coverage analyzer with enhanced functionality
 */
class EnhancedMCDCAnalyzer {
public:
    EnhancedMCDCAnalyzer(const std::string& component);
    ~EnhancedMCDCAnalyzer();
    
    void addDecisionPoint(const std::string& decision_id, 
                         const std::vector<std::string>& conditions);
    
    void recordTestCase(const std::string& test_case_id,
                       const std::map<std::string, bool>& condition_values,
                       bool decision_outcome);
    
    bool analyzeMCDCCoverage();
    double getStatementCoverage() const;
    double getDecisionCoverage() const;
    double getMCDCCoverage() const;
    
    std::string generateCoverageReport() const;
    std::vector<std::string> getUncoveredConditions() const;
    std::vector<std::string> getMissingTestCases() const;
    
private:
    std::string m_component;
    std::map<std::string, std::vector<std::string>> m_decision_points;
    std::map<std::string, std::map<std::string, bool>> m_test_cases;
    std::map<std::string, bool> m_decision_outcomes;
    
    bool analyzeConditionIndependence(const std::string& decision_id, 
                                    const std::string& condition) const;
};

/**
 * @brief Requirements traceability matrix manager
 */
class RequirementsTraceabilityManager {
public:
    RequirementsTraceabilityManager();
    ~RequirementsTraceabilityManager();
    
    void addRequirement(const std::string& requirement_id,
                       const std::string& description,
                       DesignAssuranceLevel dal,
                       const std::string& component);
    
    void addTestCase(const std::string& test_id,
                    const std::vector<std::string>& requirement_ids,
                    const std::string& description,
                    TestCategory category);
    
    void recordTestResult(const std::string& test_id, 
                         const FrameworkCertificationTestResult& result);
    
    std::string generateTraceabilityMatrix() const;
    std::string generateCoverageReport() const;
    std::vector<std::string> getUntestedRequirements() const;
    std::vector<std::string> getFailedRequirements() const;
    
    bool verifyRequirementsCoverage() const;
    double getRequirementsCoveragePercentage() const;
    
private:
    struct Requirement {
        std::string id;
        std::string description;
        DesignAssuranceLevel dal;
        std::string component;
    };
    
    struct TestCase {
        std::string id;
        std::vector<std::string> requirement_ids;
        std::string description;
        TestCategory category;
    };
    
    std::map<std::string, Requirement> m_requirements;
    std::map<std::string, TestCase> m_test_cases;
    std::map<std::string, FrameworkCertificationTestResult> m_test_results;
};

/**
 * @brief Automated test harness for safety-critical components
 */
class AutomatedTestHarness {
public:
    AutomatedTestHarness();
    ~AutomatedTestHarness();
    
    void addTestConfiguration(const TestConfiguration& config);
    void setTestExecutor(const std::string& test_id, 
                        std::function<FrameworkCertificationTestResult(const TestConfiguration&, TestExecutionContext&)> executor);
    
    void runAllTests();
    void runTestsByCategory(TestCategory category);
    void runTestsByComponent(const std::string& component);
    void runTestsByDAL(DesignAssuranceLevel dal);
    
    std::vector<FrameworkCertificationTestResult> getTestResults() const;
    std::vector<FrameworkCertificationTestResult> getFailedTests() const;
    std::string generateTestReport() const;
    
    bool allTestsPassed() const;
    double getOverallPassRate() const;
    
private:
    std::map<std::string, TestConfiguration> m_test_configs;
    std::map<std::string, std::function<FrameworkCertificationTestResult(const TestConfiguration&, TestExecutionContext&)>> m_test_executors;
    std::vector<FrameworkCertificationTestResult> m_test_results;
    
    FrameworkCertificationTestResult executeTest(const std::string& test_id);
};

/**
 * @brief Performance and timing verification framework
 */
class PerformanceVerificationFramework {
public:
    PerformanceVerificationFramework();
    ~PerformanceVerificationFramework();
    
    void addTimingRequirement(const std::string& component,
                             const std::string& operation,
                             int max_time_ms,
                             DesignAssuranceLevel dal,
                             const std::string& requirement_id);
    
    void addPerformanceRequirement(const std::string& component,
                                  const std::string& metric,
                                  double min_value,
                                  double max_value,
                                  const std::string& requirement_id);
    
    template<typename Func>
    FrameworkCertificationTestResult measureTiming(const std::string& component,
                                         const std::string& operation,
                                         const std::string& requirement_id,
                                         Func operation_func);
    
    template<typename Func>
    FrameworkCertificationTestResult measurePerformance(const std::string& component,
                                              const std::string& metric,
                                              const std::string& requirement_id,
                                              Func measurement_func);
    
    std::string generatePerformanceReport() const;
    std::vector<std::string> getTimingViolations() const;
    std::vector<std::string> getPerformanceViolations() const;
    
private:
    struct TimingRequirement {
        std::string component;
        std::string operation;
        int max_time_ms;
        DesignAssuranceLevel dal;
        std::string requirement_id;
    };
    
    struct PerformanceRequirement {
        std::string component;
        std::string metric;
        double min_value;
        double max_value;
        std::string requirement_id;
    };
    
    std::vector<TimingRequirement> m_timing_requirements;
    std::vector<PerformanceRequirement> m_performance_requirements;
    std::vector<FrameworkCertificationTestResult> m_timing_results;
    std::vector<FrameworkCertificationTestResult> m_performance_results;
};

/**
 * @brief Comprehensive certification test framework
 */
class CertificationTestFramework {
public:
    CertificationTestFramework();
    ~CertificationTestFramework();
    
    void initialize();
    void loadConfiguration(const std::string& config_file);
    
    // Component-specific test registration
    void registerFCCTests();
    void registerAFDTests();
    void registerSensorTests();
    void registerFEPTests();
    void registerStallProtectionTests();
    
    // Test execution
    void runAllCertificationTests();
    void runComponentTests(const std::string& component);
    void runDALTests(DesignAssuranceLevel dal);
    
    // Results and reporting
    std::string generateComprehensiveCertificationReport() const;
    bool generateCertificationPackage(const std::string& output_directory) const;
    
    bool isCertificationCompliant() const;
    std::vector<std::string> getCertificationGaps() const;
    
    // Access to sub-frameworks
    AutomatedTestHarness& getTestHarness() { return m_test_harness; }
    RequirementsTraceabilityManager& getTraceabilityManager() { return m_traceability_manager; }
    PerformanceVerificationFramework& getPerformanceFramework() { return m_performance_framework; }
    
private:
    AutomatedTestHarness m_test_harness;
    RequirementsTraceabilityManager m_traceability_manager;
    PerformanceVerificationFramework m_performance_framework;
    FaultInjector m_fault_injector;
    
    std::map<std::string, std::unique_ptr<EnhancedMCDCAnalyzer>> m_mcdc_analyzers;
    
    void setupDefaultRequirements();
    void setupDefaultTestConfigurations();
    
    // Component-specific test implementations
    FrameworkCertificationTestResult executeFCCCycleTest(const TestConfiguration& config, TestExecutionContext& context);
    FrameworkCertificationTestResult executeFCCFaultDetectionTest(const TestConfiguration& config, TestExecutionContext& context);
    FrameworkCertificationTestResult executeAFDModeTransitionTest(const TestConfiguration& config, TestExecutionContext& context);
    FrameworkCertificationTestResult executeSensorValidationTest(const TestConfiguration& config, TestExecutionContext& context);
    FrameworkCertificationTestResult executeFEPInterventionTest(const TestConfiguration& config, TestExecutionContext& context);
    FrameworkCertificationTestResult executeStallDetectionTest(const TestConfiguration& config, TestExecutionContext& context);
    
    std::string getCurrentDateTime() const;
};

// Template implementations

template<typename Func>
FrameworkCertificationTestResult PerformanceVerificationFramework::measureTiming(
    const std::string& component,
    const std::string& operation,
    const std::string& requirement_id,
    Func operation_func) {
    
    FrameworkCertificationTestResult result;
    result.test_id = component + "_" + operation + "_timing";
    result.component = component;
    result.category = TestCategory::PERFORMANCE_TEST;
    result.requirement_ids = {requirement_id};
    result.pass = false;
    
    // Find timing requirement
    auto it = std::find_if(m_timing_requirements.begin(), m_timing_requirements.end(),
                          [&](const TimingRequirement& req) {
                              return req.component == component && 
                                     req.operation == operation &&
                                     req.requirement_id == requirement_id;
                          });
    
    if (it == m_timing_requirements.end()) {
        result.error_message = "Timing requirement not found";
        return result;
    }
    
    try {
        auto start = std::chrono::high_resolution_clock::now();
        operation_func();
        auto end = std::chrono::high_resolution_clock::now();
        
        result.execution_time = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        double elapsed_ms = result.execution_time.count() / 1000.0;
        
        result.pass = elapsed_ms <= it->max_time_ms;
        result.performance_metrics["elapsed_time_ms"] = elapsed_ms;
        result.performance_metrics["max_allowed_ms"] = it->max_time_ms;
        
        std::stringstream ss;
        ss << "Execution time: " << std::fixed << std::setprecision(3) << elapsed_ms << " ms, "
           << "Limit: " << it->max_time_ms << " ms";
        result.evidence = ss.str();
        
    } catch (const std::exception& e) {
        result.pass = false;
        result.error_message = "Exception: " + std::string(e.what());
    } catch (...) {
        result.pass = false;
        result.error_message = "Unknown exception";
    }
    
    m_timing_results.push_back(result);
    return result;
}

template<typename Func>
FrameworkCertificationTestResult PerformanceVerificationFramework::measurePerformance(
    const std::string& component,
    const std::string& metric,
    const std::string& requirement_id,
    Func measurement_func) {
    
    FrameworkCertificationTestResult result;
    result.test_id = component + "_" + metric + "_performance";
    result.component = component;
    result.category = TestCategory::PERFORMANCE_TEST;
    result.requirement_ids = {requirement_id};
    result.pass = false;
    
    // Find performance requirement
    auto it = std::find_if(m_performance_requirements.begin(), m_performance_requirements.end(),
                          [&](const PerformanceRequirement& req) {
                              return req.component == component && 
                                     req.metric == metric &&
                                     req.requirement_id == requirement_id;
                          });
    
    if (it == m_performance_requirements.end()) {
        result.error_message = "Performance requirement not found";
        return result;
    }
    
    try {
        auto start = std::chrono::high_resolution_clock::now();
        double measured_value = measurement_func();
        auto end = std::chrono::high_resolution_clock::now();
        
        result.execution_time = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        
        result.pass = (measured_value >= it->min_value) && (measured_value <= it->max_value);
        result.performance_metrics[metric] = measured_value;
        result.performance_metrics["min_allowed"] = it->min_value;
        result.performance_metrics["max_allowed"] = it->max_value;
        
        std::stringstream ss;
        ss << "Measured " << metric << ": " << std::fixed << std::setprecision(3) << measured_value
           << ", Range: [" << it->min_value << ", " << it->max_value << "]";
        result.evidence = ss.str();
        
    } catch (const std::exception& e) {
        result.pass = false;
        result.error_message = "Exception: " + std::string(e.what());
    } catch (...) {
        result.pass = false;
        result.error_message = "Unknown exception";
    }
    
    m_performance_results.push_back(result);
    return result;
}

} // namespace test
} // namespace certification
} // namespace ap

#endif // CERTIFICATION_TEST_FRAMEWORK_H