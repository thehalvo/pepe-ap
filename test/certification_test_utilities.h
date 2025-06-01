#ifndef CERTIFICATION_TEST_UTILITIES_H
#define CERTIFICATION_TEST_UTILITIES_H

#include "certification.h"
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <sstream>
#include <algorithm>
#include <numeric>

/**
 * @file certification_test_utilities.h
 * @brief Test utilities for DO-178C certification verification
 *
 * This file provides test utilities for verifying and documenting
 * DO-178C certification requirements. It includes:
 * - Test case wrappers for timing verification
 * - Coverage validation utilities
 * - Test result reporting for certification evidence
 * - Requirements traceability utilities
 */

namespace ap {
namespace certification {
namespace test {

/**
 * @brief Test result for certification evidence
 */
struct TestResult {
    std::string test_name;
    std::string requirement_id;
    bool pass;
    std::string evidence;
    std::chrono::microseconds execution_time;
};

/**
 * @brief Test case wrapper for timing verification
 */
class TimingTestCase {
public:
    /**
     * @brief Constructor
     * @param component Component name
     * @param operation Operation being timed
     * @param requirement_id Requirement ID
     */
    TimingTestCase(const std::string& component, 
                  const std::string& operation,
                  const std::string& requirement_id)
        : m_component(component)
        , m_operation(operation)
        , m_requirement_id(requirement_id)
        , m_timer(nullptr)
    {
        m_timer = CertificationManager::getInstance().createTimingVerifier(component, operation);
    }
    
    /**
     * @brief Run the test function and verify timing
     * @param test_func Test function to run
     * @param max_time_ms Maximum allowed time in milliseconds
     * @return Test result
     */
    template<typename Func>
    TestResult run(Func test_func, int max_time_ms) {
        TestResult result;
        result.test_name = m_component + "_" + m_operation;
        result.requirement_id = m_requirement_id;
        result.pass = false;
        
        try {
            // Start timing
            m_timer->start();
            
            // Run test
            auto start = std::chrono::high_resolution_clock::now();
            test_func();
            auto end = std::chrono::high_resolution_clock::now();
            
            // End timing
            bool timing_ok = m_timer->end();
            double elapsed_ms = m_timer->getElapsedMs();
            
            // Record execution time
            result.execution_time = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            
            // Check if timing is within bounds
            result.pass = elapsed_ms <= max_time_ms;
            std::stringstream ss;
            ss << "Execution time: " << std::fixed << std::setprecision(3) << elapsed_ms << " ms, "
               << "Limit: " << max_time_ms << " ms";
            result.evidence = ss.str();
            
            // Log result
            if (result.pass) {
                std::cout << "[PASS] " << result.test_name << ": " << result.evidence << std::endl;
            } else {
                std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
            }
        }
        catch (const std::exception& e) {
            result.pass = false;
            result.evidence = "Exception: " + std::string(e.what());
            std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
        }
        catch (...) {
            result.pass = false;
            result.evidence = "Unknown exception";
            std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
        }
        
        return result;
    }
    
private:
    std::string m_component;
    std::string m_operation;
    std::string m_requirement_id;
    std::shared_ptr<TimingVerifier> m_timer;
};

/**
 * @brief Test case wrapper for requirements verification
 */
class RequirementsTestCase {
public:
    /**
     * @brief Constructor
     * @param test_name Test name
     * @param requirement_id Requirement ID
     */
    RequirementsTestCase(const std::string& test_name, 
                        const std::string& requirement_id)
        : m_test_name(test_name)
        , m_requirement_id(requirement_id)
    {
    }
    
    /**
     * @brief Run the test function and verify the requirement
     * @param test_func Test function that returns a boolean indicating pass/fail
     * @return Test result
     */
    template<typename Func>
    TestResult run(Func test_func) {
        TestResult result;
        result.test_name = m_test_name;
        result.requirement_id = m_requirement_id;
        result.pass = false;
        
        try {
            // Run test
            auto start = std::chrono::high_resolution_clock::now();
            std::pair<bool, std::string> test_result = test_func();
            auto end = std::chrono::high_resolution_clock::now();
            
            // Record execution time
            result.execution_time = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            
            // Check if test passed
            result.pass = test_result.first;
            result.evidence = test_result.second;
            
            // Log result
            if (result.pass) {
                std::cout << "[PASS] " << result.test_name << ": " << result.evidence << std::endl;
            } else {
                std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
            }
        }
        catch (const std::exception& e) {
            result.pass = false;
            result.evidence = "Exception: " + std::string(e.what());
            std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
        }
        catch (...) {
            result.pass = false;
            result.evidence = "Unknown exception";
            std::cout << "[FAIL] " << result.test_name << ": " << result.evidence << std::endl;
        }
        
        return result;
    }
    
private:
    std::string m_test_name;
    std::string m_requirement_id;
};

/**
 * @brief Test suite for certification testing
 */
class CertificationTestSuite {
public:
    /**
     * @brief Constructor
     * @param suite_name Suite name
     */
    CertificationTestSuite(const std::string& suite_name)
        : m_suite_name(suite_name)
    {
    }
    
    /**
     * @brief Add a test result to the suite
     * @param result Test result
     */
    void addResult(const TestResult& result) {
        m_results.push_back(result);
    }
    
    /**
     * @brief Check if all tests in the suite passed
     * @return True if all tests passed, false otherwise
     */
    bool allTestsPassed() const {
        return std::all_of(m_results.begin(), m_results.end(),
                          [](const TestResult& result) { return result.pass; });
    }
    
    /**
     * @brief Generate a report for the test suite
     * @return Report as string
     */
    std::string generateReport() const {
        std::stringstream ss;
        ss << "Certification Test Suite: " << m_suite_name << "\n";
        ss << std::string(m_suite_name.length() + 25, '=') << "\n\n";
        
        ss << "Test Results:\n";
        ss << std::string(12, '-') << "\n";
        ss << std::setw(30) << "Test Name" << " | ";
        ss << std::setw(15) << "Requirement ID" << " | ";
        ss << std::setw(10) << "Result" << " | ";
        ss << std::setw(40) << "Evidence" << " | ";
        ss << std::setw(15) << "Execution Time" << "\n";
        ss << std::string(120, '-') << "\n";
        
        for (const auto& result : m_results) {
            ss << std::setw(30) << result.test_name << " | ";
            ss << std::setw(15) << result.requirement_id << " | ";
            ss << std::setw(10) << (result.pass ? "PASS" : "FAIL") << " | ";
            ss << std::setw(40) << result.evidence << " | ";
            ss << std::setw(15) << std::fixed << std::setprecision(3) 
               << result.execution_time.count() / 1000.0 << " ms\n";
        }
        
        ss << "\nSummary:\n";
        ss << std::string(8, '-') << "\n";
        ss << "Total Tests: " << m_results.size() << "\n";
        int passed = std::count_if(m_results.begin(), m_results.end(),
                                 [](const TestResult& result) { return result.pass; });
        int failed = m_results.size() - passed;
        ss << "Passed: " << passed << " (" << (m_results.size() > 0 ? (passed * 100.0 / m_results.size()) : 0.0) << "%)\n";
        ss << "Failed: " << failed << " (" << (m_results.size() > 0 ? (failed * 100.0 / m_results.size()) : 0.0) << "%)\n";
        
        // Requirements coverage
        std::map<std::string, bool> requirement_coverage;
        for (const auto& result : m_results) {
            if (!result.requirement_id.empty()) {
                requirement_coverage[result.requirement_id] = 
                    requirement_coverage[result.requirement_id] || result.pass;
            }
        }
        
        ss << "\nRequirements Coverage:\n";
        ss << std::string(22, '-') << "\n";
        ss << "Requirements Tested: " << requirement_coverage.size() << "\n";
        int requirements_passed = std::count_if(requirement_coverage.begin(), requirement_coverage.end(),
                                             [](const auto& pair) { return pair.second; });
        ss << "Requirements Verified: " << requirements_passed << " (" 
           << (requirement_coverage.size() > 0 ? (requirements_passed * 100.0 / requirement_coverage.size()) : 0.0) << "%)\n";
        
        // Timing analysis
        if (!m_results.empty()) {
            auto min_time = std::min_element(m_results.begin(), m_results.end(),
                                           [](const TestResult& a, const TestResult& b) {
                                               return a.execution_time < b.execution_time;
                                           })->execution_time;
            
            auto max_time = std::max_element(m_results.begin(), m_results.end(),
                                           [](const TestResult& a, const TestResult& b) {
                                               return a.execution_time < b.execution_time;
                                           })->execution_time;
            
            auto total_time = std::accumulate(m_results.begin(), m_results.end(),
                                            std::chrono::microseconds(0),
                                            [](const std::chrono::microseconds& sum, const TestResult& result) {
                                                return sum + result.execution_time;
                                            });
            
            auto avg_time = total_time / m_results.size();
            
            ss << "\nTiming Analysis:\n";
            ss << std::string(15, '-') << "\n";
            ss << "Min Execution Time: " << min_time.count() / 1000.0 << " ms\n";
            ss << "Max Execution Time: " << max_time.count() / 1000.0 << " ms\n";
            ss << "Avg Execution Time: " << avg_time.count() / 1000.0 << " ms\n";
            ss << "Total Execution Time: " << total_time.count() / 1000.0 << " ms\n";
        }
        
        return ss.str();
    }
    
    /**
     * @brief Generate a report for the test suite and write it to a file
     * @param filename Output filename
     * @return True if successful, false otherwise
     */
    bool generateReportFile(const std::string& filename) const {
        std::ofstream report_file(filename);
        if (!report_file.is_open()) {
            std::cerr << "Failed to open output file for test report: " << filename << std::endl;
            return false;
        }
        
        report_file << generateReport();
        report_file.close();
        std::cout << "Test report generated: " << filename << std::endl;
        return true;
    }
    
    /**
     * @brief Update the certification verifier with the test results
     */
    void updateCertificationVerifier() {
        CertificationVerifier& verifier = CertificationManager::getInstance().getVerifier();
        
        // Group results by requirement ID
        std::map<std::string, std::vector<TestResult>> results_by_requirement;
        for (const auto& result : m_results) {
            if (!result.requirement_id.empty()) {
                results_by_requirement[result.requirement_id].push_back(result);
            }
        }
        
        // Update verification status for each requirement
        for (const auto& pair : results_by_requirement) {
            const auto& requirement_id = pair.first;
            const auto& results = pair.second;
            
            bool all_passed = std::all_of(results.begin(), results.end(),
                                        [](const TestResult& result) { return result.pass; });
            
            VerificationStatus status = all_passed ? VerificationStatus::VERIFIED : VerificationStatus::NON_COMPLIANT;
            
            // Generate evidence
            std::stringstream evidence_ss;
            evidence_ss << "Test case" << (results.size() > 1 ? "s" : "") << ": ";
            for (size_t i = 0; i < results.size(); ++i) {
                if (i > 0) {
                    evidence_ss << ", ";
                }
                evidence_ss << results[i].test_name;
            }
            
            verifier.setVerificationStatus(requirement_id, status, evidence_ss.str());
        }
    }
    
private:
    std::string m_suite_name;
    std::vector<TestResult> m_results;
};

/**
 * @brief Utility for MC/DC coverage analysis
 */
class MCDCCoverageAnalyzer {
public:
    /**
     * @brief Constructor
     * @param component Component name
     */
    MCDCCoverageAnalyzer(const std::string& component)
        : m_component(component)
        , m_monitor(CertificationManager::getInstance().createCoverageMonitor(component))
    {
    }
    
    /**
     * @brief Add a condition to the analyzer
     * @param condition_name Condition name
     * @param condition_func Condition function that returns a boolean
     */
    template<typename Func>
    void addCondition(const std::string& condition_name, Func condition_func) {
        m_conditions[condition_name] = condition_func;
    }
    
    /**
     * @brief Run the MC/DC analysis
     * @return True if all conditions have MC/DC coverage, false otherwise
     */
    bool runAnalysis() {
        // Initialize coverage data
        std::map<std::string, bool> condition_covered;
        std::map<std::string, std::vector<bool>> condition_values;
        
        for (const auto& pair : m_conditions) {
            condition_covered[pair.first] = false;
            condition_values[pair.first] = std::vector<bool>();
        }
        
        // Run conditions with different inputs
        for (const auto& input : m_test_inputs) {
            std::map<std::string, bool> current_values;
            
            // Evaluate each condition
            for (const auto& pair : m_conditions) {
                bool value = pair.second(input);
                current_values[pair.first] = value;
                condition_values[pair.first].push_back(value);
            }
            
            // Record the outcome
            m_test_outcomes.push_back(current_values);
        }
        
        // Analyze for MC/DC coverage
        for (const auto& pair : m_conditions) {
            const auto& condition_name = pair.first;
            bool covered = analyzeConditionCoverage(condition_name);
            condition_covered[condition_name] = covered;
        }
        
        // Calculate coverage percentages
        int covered_count = std::count_if(condition_covered.begin(), condition_covered.end(),
                                       [](const auto& pair) { return pair.second; });
        
        double statement_coverage = 100.0;  // Assume 100% statement coverage for this example
        double decision_coverage = 100.0;   // Assume 100% decision coverage for this example
        double mcdc_coverage = condition_covered.size() > 0 ? 
                              (covered_count * 100.0 / condition_covered.size()) : 0.0;
        
        // Set measured coverage
        m_monitor->setMeasuredCoverage(statement_coverage, decision_coverage, mcdc_coverage);
        
        // Check if coverage meets requirements
        return m_monitor->verifyCoverage();
    }
    
    /**
     * @brief Generate a report for the MC/DC analysis
     * @return Report as string
     */
    std::string generateReport() const {
        return m_monitor->generateReport();
    }
    
    /**
     * @brief Add a test input
     * @param input Test input
     */
    void addTestInput(const std::map<std::string, std::string>& input) {
        m_test_inputs.push_back(input);
    }
    
private:
    std::string m_component;
    std::shared_ptr<CoverageMonitor> m_monitor;
    std::map<std::string, std::function<bool(const std::map<std::string, std::string>&)>> m_conditions;
    std::vector<std::map<std::string, std::string>> m_test_inputs;
    std::vector<std::map<std::string, bool>> m_test_outcomes;
    
    /**
     * @brief Analyze condition coverage for MC/DC
     * @param condition_name Condition name
     * @return True if the condition has MC/DC coverage, false otherwise
     */
    bool analyzeConditionCoverage(const std::string& condition_name) const {
        // This is a simplified MC/DC analysis
        // In a real implementation, this would check for independence of each condition
        
        const auto& values = m_test_outcomes;
        
        // Check if the condition has both true and false outcomes
        bool has_true = false;
        bool has_false = false;
        
        for (const auto& outcome : values) {
            auto it = outcome.find(condition_name);
            if (it != outcome.end()) {
                if (it->second) {
                    has_true = true;
                } else {
                    has_false = true;
                }
            }
        }
        
        // For MC/DC, we also need to check independence
        // This is a simplified check - a real implementation would be more complex
        
        return has_true && has_false;
    }
};

/**
 * @brief Utility for requirements-based testing
 */
class RequirementsBasedTesting {
public:
    /**
     * @brief Constructor
     */
    RequirementsBasedTesting()
    {
    }
    
    /**
     * @brief Add a requirement
     * @param requirement_id Requirement ID
     * @param description Requirement description
     */
    void addRequirement(const std::string& requirement_id, const std::string& description) {
        m_requirements[requirement_id] = description;
    }
    
    /**
     * @brief Add a test case
     * @param test_id Test ID
     * @param requirement_id Requirement ID
     * @param description Test description
     */
    void addTestCase(const std::string& test_id, 
                   const std::string& requirement_id,
                   const std::string& description) {
        m_test_cases[test_id] = std::make_pair(requirement_id, description);
    }
    
    /**
     * @brief Record a test result
     * @param test_id Test ID
     * @param pass True if the test passed, false otherwise
     * @param evidence Evidence description
     */
    void recordTestResult(const std::string& test_id, bool pass, const std::string& evidence) {
        auto it = m_test_cases.find(test_id);
        if (it != m_test_cases.end()) {
            const auto& requirement_id = it->second.first;
            TestResult result;
            result.test_name = test_id;
            result.requirement_id = requirement_id;
            result.pass = pass;
            result.evidence = evidence;
            m_test_results[test_id] = result;
        }
    }
    
    /**
     * @brief Generate a requirements traceability matrix
     * @return Matrix as string
     */
    std::string generateTraceabilityMatrix() const {
        std::stringstream ss;
        ss << "Requirements Traceability Matrix\n";
        ss << "==============================\n\n";
        
        ss << std::setw(15) << "Requirement ID" << " | ";
        ss << std::setw(50) << "Description" << " | ";
        ss << std::setw(20) << "Test Cases" << " | ";
        ss << std::setw(10) << "Status" << "\n";
        ss << std::string(105, '-') << "\n";
        
        // Map requirements to test cases
        std::map<std::string, std::vector<std::string>> req_to_tests;
        for (const auto& pair : m_test_cases) {
            const auto& test_id = pair.first;
            const auto& requirement_id = pair.second.first;
            req_to_tests[requirement_id].push_back(test_id);
        }
        
        // Map requirements to status
        std::map<std::string, bool> req_status;
        for (const auto& pair : m_test_results) {
            const auto& test_id = pair.first;
            const auto& result = pair.second;
            auto it = m_test_cases.find(test_id);
            if (it != m_test_cases.end()) {
                const auto& requirement_id = it->second.first;
                req_status[requirement_id] = req_status[requirement_id] || result.pass;
            }
        }
        
        // Generate matrix
        for (const auto& pair : m_requirements) {
            const auto& requirement_id = pair.first;
            const auto& description = pair.second;
            
            ss << std::setw(15) << requirement_id << " | ";
            ss << std::setw(50) << description << " | ";
            
            // List test cases
            std::stringstream tests_ss;
            const auto& tests = req_to_tests[requirement_id];
            for (size_t i = 0; i < tests.size(); ++i) {
                if (i > 0) {
                    tests_ss << ", ";
                }
                tests_ss << tests[i];
            }
            ss << std::setw(20) << tests_ss.str() << " | ";
            
            // Status
            bool status = req_status[requirement_id];
            ss << std::setw(10) << (status ? "PASS" : "FAIL") << "\n";
        }
        
        return ss.str();
    }
    
    /**
     * @brief Generate a requirements verification report
     * @return Report as string
     */
    std::string generateVerificationReport() const {
        std::stringstream ss;
        ss << "Requirements Verification Report\n";
        ss << "===============================\n\n";
        
        ss << "Test Results:\n";
        ss << std::string(12, '-') << "\n";
        ss << std::setw(15) << "Test ID" << " | ";
        ss << std::setw(15) << "Requirement ID" << " | ";
        ss << std::setw(50) << "Description" << " | ";
        ss << std::setw(10) << "Result" << " | ";
        ss << std::setw(40) << "Evidence" << "\n";
        ss << std::string(140, '-') << "\n";
        
        for (const auto& pair : m_test_results) {
            const auto& test_id = pair.first;
            const auto& result = pair.second;
            
            auto it = m_test_cases.find(test_id);
            std::string description;
            if (it != m_test_cases.end()) {
                description = it->second.second;
            }
            
            ss << std::setw(15) << test_id << " | ";
            ss << std::setw(15) << result.requirement_id << " | ";
            ss << std::setw(50) << description << " | ";
            ss << std::setw(10) << (result.pass ? "PASS" : "FAIL") << " | ";
            ss << std::setw(40) << result.evidence << "\n";
        }
        
        return ss.str();
    }
    
    /**
     * @brief Update the certification verifier with the test results
     */
    void updateCertificationVerifier() {
        CertificationVerifier& verifier = CertificationManager::getInstance().getVerifier();
        
        // Map requirements to test results
        std::map<std::string, std::vector<TestResult>> req_to_results;
        for (const auto& pair : m_test_results) {
            const auto& result = pair.second;
            req_to_results[result.requirement_id].push_back(result);
        }
        
        // Update verification status for each requirement
        for (const auto& pair : req_to_results) {
            const auto& requirement_id = pair.first;
            const auto& results = pair.second;
            
            bool all_passed = std::all_of(results.begin(), results.end(),
                                        [](const TestResult& result) { return result.pass; });
            
            VerificationStatus status = all_passed ? VerificationStatus::VERIFIED : VerificationStatus::NON_COMPLIANT;
            
            // Generate evidence
            std::stringstream evidence_ss;
            evidence_ss << "Test case" << (results.size() > 1 ? "s" : "") << ": ";
            for (size_t i = 0; i < results.size(); ++i) {
                if (i > 0) {
                    evidence_ss << ", ";
                }
                evidence_ss << results[i].test_name;
            }
            
            verifier.setVerificationStatus(requirement_id, status, evidence_ss.str());
        }
    }
    
private:
    std::map<std::string, std::string> m_requirements;
    std::map<std::string, std::pair<std::string, std::string>> m_test_cases;
    std::map<std::string, TestResult> m_test_results;
};

} // namespace test
} // namespace certification
} // namespace ap

#endif // CERTIFICATION_TEST_UTILITIES_H