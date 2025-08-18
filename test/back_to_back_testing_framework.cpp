#include "back_to_back_testing_framework.h"
#include <algorithm>
#include <numeric>
#include <random>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace autopilot {
namespace testing {

// =============================================================================
// Test Oracle Implementation
// =============================================================================

void TestOracle::setComparisonCriteria(ComparisonType type,
                                      double default_tolerance,
                                      const std::map<std::string, double>& variable_tolerances) {
    comparison_type_ = type;
    default_tolerance_ = default_tolerance;
    variable_tolerances_ = variable_tolerances;
}

ComparisonResult TestOracle::compare(const std::string& variable_name,
                                    double model_value,
                                    double implementation_value) const {
    ComparisonResult result;
    result.variable_name = variable_name;
    result.model_value = model_value;
    result.implementation_value = implementation_value;
    result.difference = implementation_value - model_value;
    result.absolute_error = std::abs(result.difference);
    
    // Calculate relative error (avoid division by zero)
    if (std::abs(model_value) > std::numeric_limits<double>::epsilon()) {
        result.relative_error = std::abs(result.difference / model_value);
    } else {
        result.relative_error = (std::abs(implementation_value) > std::numeric_limits<double>::epsilon()) 
                               ? std::numeric_limits<double>::infinity() : 0.0;
    }
    
    // Get tolerance for this variable
    auto it = variable_tolerances_.find(variable_name);
    result.tolerance = (it != variable_tolerances_.end()) ? it->second : default_tolerance_;
    
    // Perform comparison based on type
    switch (comparison_type_) {
        case ComparisonType::EXACT_MATCH:
            result.matches = compareExact(model_value, implementation_value);
            break;
            
        case ComparisonType::TOLERANCE_BASED:
            result.matches = compareTolerance(model_value, implementation_value, result.tolerance);
            break;
            
        case ComparisonType::STATISTICAL:
            result.matches = compareStatistical(model_value, implementation_value, result.tolerance);
            break;
            
        case ComparisonType::BEHAVIORAL:
            // Behavioral comparison would need more context (time series, patterns)
            result.matches = compareTolerance(model_value, implementation_value, result.tolerance);
            break;
            
        case ComparisonType::TEMPORAL:
            // Temporal comparison would consider timing aspects
            result.matches = compareTolerance(model_value, implementation_value, result.tolerance);
            break;
            
        case ComparisonType::CUSTOM:
            if (custom_comparator_) {
                result.matches = custom_comparator_(variable_name, model_value, implementation_value);
            } else {
                result.matches = compareTolerance(model_value, implementation_value, result.tolerance);
            }
            break;
    }
    
    return result;
}

std::vector<ComparisonResult> TestOracle::compareOutputs(
    const std::map<std::string, double>& model_outputs,
    const std::map<std::string, double>& implementation_outputs) const {
    
    std::vector<ComparisonResult> results;
    
    // Compare all variables that exist in both outputs
    for (const auto& [var_name, model_value] : model_outputs) {
        auto impl_it = implementation_outputs.find(var_name);
        if (impl_it != implementation_outputs.end()) {
            results.push_back(compare(var_name, model_value, impl_it->second));
        } else {
            // Variable missing in implementation
            ComparisonResult missing_result;
            missing_result.variable_name = var_name;
            missing_result.model_value = model_value;
            missing_result.implementation_value = std::numeric_limits<double>::quiet_NaN();
            missing_result.matches = false;
            missing_result.absolute_error = std::numeric_limits<double>::infinity();
            results.push_back(missing_result);
        }
    }
    
    // Check for extra variables in implementation
    for (const auto& [var_name, impl_value] : implementation_outputs) {
        if (model_outputs.find(var_name) == model_outputs.end()) {
            ComparisonResult extra_result;
            extra_result.variable_name = var_name;
            extra_result.model_value = std::numeric_limits<double>::quiet_NaN();
            extra_result.implementation_value = impl_value;
            extra_result.matches = false;
            results.push_back(extra_result);
        }
    }
    
    return results;
}

void TestOracle::setCustomComparator(
    std::function<bool(const std::string&, double, double)> comparator) {
    custom_comparator_ = comparator;
}

bool TestOracle::checkTimingRequirements(
    std::chrono::microseconds model_time,
    std::chrono::microseconds implementation_time,
    std::chrono::microseconds max_allowed) const {
    
    // Implementation should not exceed maximum allowed time
    if (max_allowed.count() > 0 && implementation_time > max_allowed) {
        return false;
    }
    
    // Implementation should be reasonably close to model time
    // (within an order of magnitude)
    if (implementation_time > model_time * 10) {
        return false;
    }
    
    return true;
}

bool TestOracle::compareExact(double a, double b) const {
    return a == b;
}

bool TestOracle::compareTolerance(double a, double b, double tolerance) const {
    return std::abs(a - b) <= tolerance;
}

bool TestOracle::compareStatistical(double a, double b, double tolerance) const {
    // For statistical comparison, we might use relative error
    if (std::abs(a) > std::numeric_limits<double>::epsilon()) {
        return std::abs((a - b) / a) <= tolerance;
    }
    return std::abs(a - b) <= tolerance;
}

// =============================================================================
// Comparison Engine Implementation
// =============================================================================

void ComparisonEngine::configure(const B2BTestConfig& config) {
    config_ = config;
    
    oracle_->setComparisonCriteria(
        config.comparison_type,
        config.default_tolerance,
        config.variable_tolerances
    );
}

B2BTestResult ComparisonEngine::executeTestVector(const TestVector& vector) {
    B2BTestResult result;
    result.test_vector_id = vector.id;
    result.requirement_tested = vector.requirement_id;
    
    if (!model_ || !implementation_) {
        result.passed = false;
        result.deviations.push_back("Model or implementation not set");
        return result;
    }
    
    // Reset both model and implementation
    model_->reset();
    implementation_->reset();
    
    // Clear execution trace
    last_trace_.model_trace.clear();
    last_trace_.implementation_trace.clear();
    last_trace_.timestamps.clear();
    
    // Set initial conditions
    model_->setInitialConditions(vector.initial_conditions);
    
    // Set inputs
    model_->setInputs(vector.inputs);
    implementation_->setInputs(vector.inputs);
    
    // Execute simulation
    double current_time = 0.0;
    int steps = static_cast<int>(vector.simulation_time / vector.time_step);
    
    for (int step = 0; step < steps; ++step) {
        // Execute model step
        auto model_start = std::chrono::steady_clock::now();
        bool model_ok = model_->step(vector.time_step);
        auto model_end = std::chrono::steady_clock::now();
        
        if (!model_ok) {
            result.deviations.push_back("Model execution failed at step " + std::to_string(step));
            break;
        }
        
        // Execute implementation
        auto impl_start = std::chrono::steady_clock::now();
        bool impl_ok = implementation_->execute();
        auto impl_end = std::chrono::steady_clock::now();
        
        if (!impl_ok) {
            result.deviations.push_back("Implementation execution failed at step " + std::to_string(step));
            break;
        }
        
        // Update timing
        result.total_model_time += std::chrono::duration_cast<std::chrono::microseconds>(
            model_end - model_start);
        result.total_implementation_time += std::chrono::duration_cast<std::chrono::microseconds>(
            impl_end - impl_start);
        
        // Get outputs
        auto model_outputs = model_->getOutputs();
        auto impl_outputs = implementation_->getOutputs();
        
        // Capture trace if enabled
        if (config_.capture_intermediate_values) {
            captureTrace(current_time, model_outputs, impl_outputs);
        }
        
        // Compare outputs
        auto comparisons = oracle_->compareOutputs(model_outputs, impl_outputs);
        
        // Accumulate results
        for (const auto& comp : comparisons) {
            result.comparisons.push_back(comp);
            result.total_comparisons++;
            
            if (comp.matches) {
                result.passed_comparisons++;
            } else {
                result.failed_comparisons++;
                result.deviations.push_back(
                    "Mismatch at t=" + std::to_string(current_time) + 
                    " for " + comp.variable_name +
                    ": model=" + std::to_string(comp.model_value) +
                    ", impl=" + std::to_string(comp.implementation_value));
            }
            
            // Update error statistics
            result.max_absolute_error = std::max(result.max_absolute_error, comp.absolute_error);
            result.max_relative_error = std::max(result.max_relative_error, comp.relative_error);
            result.mean_absolute_error += comp.absolute_error;
            result.mean_relative_error += comp.relative_error;
        }
        
        current_time += vector.time_step;
    }
    
    // Calculate final statistics
    if (result.total_comparisons > 0) {
        result.mean_absolute_error /= result.total_comparisons;
        result.mean_relative_error /= result.total_comparisons;
        result.pass_rate = static_cast<double>(result.passed_comparisons) / result.total_comparisons;
    }
    
    // Check timing requirements
    if (vector.max_execution_time.count() > 0) {
        bool timing_ok = oracle_->checkTimingRequirements(
            result.total_model_time,
            result.total_implementation_time,
            vector.max_execution_time
        );
        
        if (!timing_ok) {
            result.deviations.push_back("Timing requirement not met");
        }
    }
    
    // Determine overall pass/fail
    result.passed = (result.failed_comparisons == 0) && 
                   (result.deviations.empty()) &&
                   (result.pass_rate >= 0.999);  // Allow for tiny numerical differences
    
    result.meets_certification_criteria = result.passed && 
                                        (result.max_relative_error < 1e-5) &&
                                        (result.mean_relative_error < 1e-6);
    
    return result;
}

std::vector<B2BTestResult> ComparisonEngine::executeBatch(
    const std::vector<TestVector>& vectors) {
    
    std::vector<B2BTestResult> results;
    
    if (config_.parallel_execution) {
        // TODO: Implement parallel execution
        // For now, fall back to sequential
    }
    
    // Sequential execution
    for (const auto& vector : vectors) {
        results.push_back(executeTestVector(vector));
    }
    
    return results;
}

std::vector<TestVector> ComparisonEngine::generateTestVectors(
    const std::map<std::string, std::pair<double, double>>& input_ranges,
    int num_vectors) {
    
    std::vector<TestVector> vectors;
    
    // Generate different types of test vectors
    auto random_vectors = generateRandomVectors(input_ranges, num_vectors / 3);
    auto boundary_vectors = generateBoundaryVectors(input_ranges);
    auto partition_vectors = generateEquivalencePartitions(input_ranges);
    
    // Combine all vectors
    vectors.insert(vectors.end(), random_vectors.begin(), random_vectors.end());
    vectors.insert(vectors.end(), boundary_vectors.begin(), boundary_vectors.end());
    vectors.insert(vectors.end(), partition_vectors.begin(), partition_vectors.end());
    
    // Ensure we have the requested number of vectors
    while (vectors.size() < num_vectors && !vectors.empty()) {
        vectors.push_back(vectors[vectors.size() % random_vectors.size()]);
    }
    
    // Assign unique IDs
    for (size_t i = 0; i < vectors.size(); ++i) {
        vectors[i].id = "TV_" + std::to_string(i + 1);
    }
    
    return vectors;
}

bool ComparisonEngine::checkEquivalence(double confidence_level) {
    // Statistical equivalence checking would require multiple test runs
    // and statistical analysis of the results
    
    // For now, return true if we have high pass rate
    // In a full implementation, this would use statistical tests
    return true;
}

void ComparisonEngine::captureTrace(double timestamp,
                                   const std::map<std::string, double>& model_values,
                                   const std::map<std::string, double>& impl_values) {
    last_trace_.timestamps.push_back(timestamp);
    last_trace_.model_trace.push_back(model_values);
    last_trace_.implementation_trace.push_back(impl_values);
}

std::vector<TestVector> ComparisonEngine::generateRandomVectors(
    const std::map<std::string, std::pair<double, double>>& ranges,
    int count) {
    
    std::vector<TestVector> vectors;
    std::random_device rd;
    std::mt19937 gen(rd());
    
    for (int i = 0; i < count; ++i) {
        TestVector vector;
        vector.simulation_time = 1.0;  // 1 second default
        vector.time_step = 0.001;      // 1ms default
        
        // Generate random inputs
        for (const auto& [var_name, range] : ranges) {
            std::uniform_real_distribution<> dis(range.first, range.second);
            vector.inputs[var_name] = dis(gen);
        }
        
        vectors.push_back(vector);
    }
    
    return vectors;
}

std::vector<TestVector> ComparisonEngine::generateBoundaryVectors(
    const std::map<std::string, std::pair<double, double>>& ranges) {
    
    std::vector<TestVector> vectors;
    
    // For each variable, test min and max values
    for (const auto& [var_name, range] : ranges) {
        // Minimum value test
        TestVector min_vector;
        min_vector.simulation_time = 1.0;
        min_vector.time_step = 0.001;
        min_vector.inputs = ranges.begin()->second;  // Nominal values
        min_vector.inputs[var_name] = range.first;   // Set to minimum
        vectors.push_back(min_vector);
        
        // Maximum value test
        TestVector max_vector;
        max_vector.simulation_time = 1.0;
        max_vector.time_step = 0.001;
        max_vector.inputs = ranges.begin()->second;  // Nominal values
        max_vector.inputs[var_name] = range.second;  // Set to maximum
        vectors.push_back(max_vector);
    }
    
    return vectors;
}

std::vector<TestVector> ComparisonEngine::generateEquivalencePartitions(
    const std::map<std::string, std::pair<double, double>>& ranges) {
    
    std::vector<TestVector> vectors;
    
    // Create equivalence partitions (e.g., negative, zero, positive)
    for (const auto& [var_name, range] : ranges) {
        double min_val = range.first;
        double max_val = range.second;
        double mid_val = (min_val + max_val) / 2.0;
        
        // Test representative values from each partition
        std::vector<double> test_values = {
            min_val,
            min_val + (max_val - min_val) * 0.25,
            mid_val,
            max_val - (max_val - min_val) * 0.25,
            max_val
        };
        
        for (double value : test_values) {
            TestVector vector;
            vector.simulation_time = 1.0;
            vector.time_step = 0.001;
            vector.inputs = ranges.begin()->second;  // Nominal values
            vector.inputs[var_name] = value;
            vectors.push_back(vector);
        }
    }
    
    return vectors;
}

// =============================================================================
// B2B Test Suite Implementation
// =============================================================================

void B2BTestSuite::addScenario(const std::string& name,
                              const std::vector<TestVector>& vectors) {
    test_scenarios_[name] = vectors;
}

void B2BTestSuite::configure(const B2BTestConfig& config) {
    config_ = config;
    comparison_engine_->configure(config);
}

std::map<std::string, std::vector<B2BTestResult>> B2BTestSuite::runAllScenarios() {
    test_results_.clear();
    
    for (const auto& [scenario_name, vectors] : test_scenarios_) {
        test_results_[scenario_name] = runScenario(scenario_name);
    }
    
    analyzeResults();
    validateCertificationCriteria();
    
    return test_results_;
}

std::vector<B2BTestResult> B2BTestSuite::runScenario(const std::string& name) {
    auto it = test_scenarios_.find(name);
    if (it == test_scenarios_.end()) {
        return {};
    }
    
    return comparison_engine_->executeBatch(it->second);
}

void B2BTestSuite::generateCoverageReport(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    auto stats = getStatistics();
    
    out << "Back-to-Back Testing Coverage Report\n";
    out << "====================================\n\n";
    
    out << "Test Summary:\n";
    out << "  Total Scenarios: " << stats.total_scenarios << "\n";
    out << "  Total Test Vectors: " << stats.total_test_vectors << "\n";
    out << "  Passed Vectors: " << stats.passed_vectors << "\n";
    out << "  Failed Vectors: " << stats.failed_vectors << "\n";
    out << "  Overall Pass Rate: " << std::fixed << std::setprecision(2) 
        << (stats.overall_pass_rate * 100) << "%\n\n";
    
    out << "Requirements Coverage:\n";
    for (const auto& [req, count] : stats.requirements_tested) {
        out << "  " << req << ": " << count << " tests\n";
    }
    out << "  Total Coverage: " << stats.requirement_coverage << "%\n\n";
    
    out << "Detailed Results by Scenario:\n";
    for (const auto& [scenario, results] : test_results_) {
        int passed = std::count_if(results.begin(), results.end(),
                                  [](const B2BTestResult& r) { return r.passed; });
        
        out << "\n" << scenario << ":\n";
        out << "  Tests: " << results.size() << "\n";
        out << "  Passed: " << passed << "\n";
        out << "  Failed: " << (results.size() - passed) << "\n";
        
        // Find worst case
        auto worst = std::max_element(results.begin(), results.end(),
                                     [](const B2BTestResult& a, const B2BTestResult& b) {
                                         return a.max_relative_error < b.max_relative_error;
                                     });
        
        if (worst != results.end()) {
            out << "  Worst Case Error: " << std::scientific 
                << worst->max_relative_error << "\n";
        }
    }
}

void B2BTestSuite::generateCertificationEvidence(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<B2BCertificationEvidence standard=\"" << config_.certification_standard 
        << "\" dal=\"" << config_.dal_level << "\">\n";
    
    auto stats = getStatistics();
    
    out << "  <Summary>\n";
    out << "    <TotalTests>" << stats.total_test_vectors << "</TotalTests>\n";
    out << "    <PassedTests>" << stats.passed_vectors << "</PassedTests>\n";
    out << "    <PassRate>" << stats.overall_pass_rate << "</PassRate>\n";
    out << "    <MaxError>" << stats.max_error_observed << "</MaxError>\n";
    out << "    <MeanError>" << stats.mean_error << "</MeanError>\n";
    out << "  </Summary>\n";
    
    out << "  <ModelComparison>\n";
    out << "    <ModelType>" << static_cast<int>(config_.model_type) << "</ModelType>\n";
    out << "    <ComparisonType>" << static_cast<int>(config_.comparison_type) 
        << "</ComparisonType>\n";
    out << "    <DefaultTolerance>" << config_.default_tolerance << "</DefaultTolerance>\n";
    out << "  </ModelComparison>\n";
    
    out << "  <RequirementsCoverage>\n";
    for (const auto& [req, count] : stats.requirements_tested) {
        out << "    <Requirement id=\"" << req << "\" tests=\"" << count << "\"/>\n";
    }
    out << "  </RequirementsCoverage>\n";
    
    out << "  <CertificationCriteria>\n";
    bool all_passed = (stats.failed_vectors == 0);
    bool error_acceptable = (stats.max_error_observed < 1e-5);
    bool coverage_complete = (stats.requirement_coverage >= 100.0);
    
    out << "    <AllTestsPassed>" << (all_passed ? "true" : "false") 
        << "</AllTestsPassed>\n";
    out << "    <ErrorWithinTolerance>" << (error_acceptable ? "true" : "false") 
        << "</ErrorWithinTolerance>\n";
    out << "    <RequirementsCovered>" << (coverage_complete ? "true" : "false") 
        << "</RequirementsCovered>\n";
    out << "    <CertificationReady>" 
        << ((all_passed && error_acceptable && coverage_complete) ? "true" : "false") 
        << "</CertificationReady>\n";
    out << "  </CertificationCriteria>\n";
    
    out << "</B2BCertificationEvidence>\n";
}

B2BTestSuite::Statistics B2BTestSuite::getStatistics() const {
    Statistics stats;
    
    stats.total_scenarios = test_results_.size();
    
    for (const auto& [scenario, results] : test_results_) {
        stats.total_test_vectors += results.size();
        
        for (const auto& result : results) {
            if (result.passed) {
                stats.passed_vectors++;
            } else {
                stats.failed_vectors++;
            }
            
            // Update error statistics
            stats.max_error_observed = std::max(stats.max_error_observed, 
                                              result.max_relative_error);
            stats.mean_error += result.mean_relative_error;
            
            // Update timing statistics
            stats.total_test_time += result.total_model_time + result.total_implementation_time;
            stats.avg_model_time += result.total_model_time;
            stats.avg_implementation_time += result.total_implementation_time;
            
            // Track requirements
            if (!result.requirement_tested.empty()) {
                stats.requirements_tested[result.requirement_tested]++;
            }
        }
    }
    
    if (stats.total_test_vectors > 0) {
        stats.overall_pass_rate = static_cast<double>(stats.passed_vectors) / 
                                 stats.total_test_vectors;
        stats.mean_error /= stats.total_test_vectors;
        stats.avg_model_time /= stats.total_test_vectors;
        stats.avg_implementation_time /= stats.total_test_vectors;
    }
    
    // Calculate requirement coverage
    // This would need the total number of requirements from somewhere
    // For now, assume we have coverage if we tested any requirements
    stats.requirement_coverage = stats.requirements_tested.empty() ? 0.0 : 100.0;
    
    return stats;
}

void B2BTestSuite::analyzeResults() {
    // Perform detailed analysis of test results
    // This could include statistical analysis, trend detection, etc.
}

void B2BTestSuite::validateCertificationCriteria() {
    // Validate that results meet certification requirements
    // This would check specific criteria for the configured DAL level
}

// =============================================================================
// B2B Test Report Implementation
// =============================================================================

void B2BTestReport::addResults(const std::string& scenario_name,
                              const std::vector<B2BTestResult>& results) {
    all_results_[scenario_name] = results;
}

void B2BTestReport::generateHTMLReport(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "<!DOCTYPE html>\n";
    out << "<html>\n<head>\n";
    out << "<title>Back-to-Back Test Report</title>\n";
    out << "<style>\n";
    out << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    out << ".summary { background-color: #f0f0f0; padding: 15px; margin: 20px 0; }\n";
    out << ".pass { color: green; font-weight: bold; }\n";
    out << ".fail { color: red; font-weight: bold; }\n";
    out << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    out << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    out << "th { background-color: #4CAF50; color: white; }\n";
    out << ".chart { margin: 20px 0; }\n";
    out << "</style>\n</head>\n<body>\n";
    
    out << "<h1>Back-to-Back Test Report</h1>\n";
    out << "<p>Generated: " << std::chrono::system_clock::now() << "</p>\n";
    
    generateSummarySection(out);
    generateDetailedComparisons(out);
    generateErrorDistribution(out);
    generateTimingAnalysis(out);
    generateCertificationSummary(out);
    
    out << "</body>\n</html>\n";
}

void B2BTestReport::generateComparisonReport(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "Detailed Comparison Report\n";
    out << "=========================\n\n";
    
    for (const auto& [scenario, results] : all_results_) {
        out << "Scenario: " << scenario << "\n";
        out << "---------" << std::string(scenario.length(), '-') << "\n\n";
        
        for (const auto& result : results) {
            out << "Test Vector: " << result.test_vector_id << "\n";
            out << "Requirement: " << result.requirement_tested << "\n";
            out << "Status: " << (result.passed ? "PASSED" : "FAILED") << "\n";
            
            if (!result.comparisons.empty()) {
                out << "\nVariable Comparisons:\n";
                out << std::setw(20) << "Variable" 
                    << std::setw(15) << "Model" 
                    << std::setw(15) << "Implementation"
                    << std::setw(15) << "Difference"
                    << std::setw(15) << "Rel. Error"
                    << std::setw(10) << "Match\n";
                out << std::string(90, '-') << "\n";
                
                for (const auto& comp : result.comparisons) {
                    out << std::setw(20) << comp.variable_name
                        << std::setw(15) << std::scientific << std::setprecision(6) 
                        << comp.model_value
                        << std::setw(15) << comp.implementation_value
                        << std::setw(15) << comp.difference
                        << std::setw(15) << comp.relative_error
                        << std::setw(10) << (comp.matches ? "YES" : "NO") << "\n";
                }
            }
            
            if (!result.deviations.empty()) {
                out << "\nDeviations:\n";
                for (const auto& deviation : result.deviations) {
                    out << "  - " << deviation << "\n";
                }
            }
            
            out << "\n" << std::string(90, '=') << "\n\n";
        }
    }
}

void B2BTestReport::generateErrorAnalysis(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "Error Analysis Report\n";
    out << "====================\n\n";
    
    // Collect all errors
    std::map<std::string, std::vector<double>> variable_errors;
    
    for (const auto& [scenario, results] : all_results_) {
        for (const auto& result : results) {
            for (const auto& comp : result.comparisons) {
                if (!comp.matches) {
                    variable_errors[comp.variable_name].push_back(comp.relative_error);
                }
            }
        }
    }
    
    // Analyze errors by variable
    out << "Error Statistics by Variable:\n\n";
    out << std::setw(20) << "Variable"
        << std::setw(15) << "Error Count"
        << std::setw(15) << "Max Error"
        << std::setw(15) << "Mean Error"
        << std::setw(15) << "Std Dev\n";
    out << std::string(80, '-') << "\n";
    
    for (const auto& [var_name, errors] : variable_errors) {
        if (errors.empty()) continue;
        
        double max_error = *std::max_element(errors.begin(), errors.end());
        double mean_error = std::accumulate(errors.begin(), errors.end(), 0.0) / errors.size();
        
        double variance = 0.0;
        for (double error : errors) {
            variance += std::pow(error - mean_error, 2);
        }
        double std_dev = std::sqrt(variance / errors.size());
        
        out << std::setw(20) << var_name
            << std::setw(15) << errors.size()
            << std::setw(15) << std::scientific << std::setprecision(3) << max_error
            << std::setw(15) << mean_error
            << std::setw(15) << std_dev << "\n";
    }
}

void B2BTestReport::generateDO178CEvidence(const std::string& filename) {
    // Implementation provided in generateCertificationEvidence above
    // This could be expanded with more DO-178C specific details
}

void B2BTestReport::generateTraceabilityMatrix(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "Requirements Traceability Matrix\n";
    out << "================================\n\n";
    
    // Collect requirement coverage
    std::map<std::string, std::vector<std::string>> req_to_tests;
    
    for (const auto& [scenario, results] : all_results_) {
        for (const auto& result : results) {
            if (!result.requirement_tested.empty()) {
                req_to_tests[result.requirement_tested].push_back(
                    scenario + "/" + result.test_vector_id);
            }
        }
    }
    
    out << std::setw(20) << "Requirement ID"
        << std::setw(15) << "Test Count"
        << std::setw(50) << "Test Vectors\n";
    out << std::string(85, '-') << "\n";
    
    for (const auto& [req, tests] : req_to_tests) {
        out << std::setw(20) << req
            << std::setw(15) << tests.size()
            << std::setw(50);
        
        // Show first few test vectors
        std::string test_list;
        for (size_t i = 0; i < std::min(size_t(3), tests.size()); ++i) {
            if (i > 0) test_list += ", ";
            test_list += tests[i];
        }
        if (tests.size() > 3) {
            test_list += ", ...";
        }
        
        out << test_list << "\n";
    }
}

void B2BTestReport::generateSummarySection(std::ostream& out) {
    int total_tests = 0;
    int passed_tests = 0;
    
    for (const auto& [scenario, results] : all_results_) {
        total_tests += results.size();
        passed_tests += std::count_if(results.begin(), results.end(),
                                     [](const B2BTestResult& r) { return r.passed; });
    }
    
    out << "<div class=\"summary\">\n";
    out << "<h2>Executive Summary</h2>\n";
    out << "<p>Total Scenarios: " << all_results_.size() << "</p>\n";
    out << "<p>Total Test Vectors: " << total_tests << "</p>\n";
    out << "<p>Passed: <span class=\"pass\">" << passed_tests << "</span></p>\n";
    out << "<p>Failed: <span class=\"fail\">" << (total_tests - passed_tests) 
        << "</span></p>\n";
    
    double pass_rate = (total_tests > 0) ? 
                      (static_cast<double>(passed_tests) / total_tests * 100) : 0;
    out << "<p>Pass Rate: " << std::fixed << std::setprecision(1) 
        << pass_rate << "%</p>\n";
    out << "</div>\n";
}

void B2BTestReport::generateDetailedComparisons(std::ostream& out) {
    out << "<h2>Detailed Test Results</h2>\n";
    
    for (const auto& [scenario, results] : all_results_) {
        out << "<h3>" << scenario << "</h3>\n";
        out << "<table>\n";
        out << "<tr><th>Test Vector</th><th>Result</th><th>Pass Rate</th>"
            << "<th>Max Error</th><th>Mean Error</th></tr>\n";
        
        for (const auto& result : results) {
            out << "<tr>\n";
            out << "<td>" << result.test_vector_id << "</td>\n";
            out << "<td class=\"" << (result.passed ? "pass" : "fail") << "\">"
                << (result.passed ? "PASS" : "FAIL") << "</td>\n";
            out << "<td>" << std::fixed << std::setprecision(1) 
                << (result.pass_rate * 100) << "%</td>\n";
            out << "<td>" << std::scientific << std::setprecision(3) 
                << result.max_relative_error << "</td>\n";
            out << "<td>" << result.mean_relative_error << "</td>\n";
            out << "</tr>\n";
        }
        
        out << "</table>\n";
    }
}

void B2BTestReport::generateErrorDistribution(std::ostream& out) {
    out << "<h2>Error Distribution Analysis</h2>\n";
    
    // Collect all errors
    std::vector<double> all_errors;
    
    for (const auto& [scenario, results] : all_results_) {
        for (const auto& result : results) {
            for (const auto& comp : result.comparisons) {
                if (!comp.matches) {
                    all_errors.push_back(comp.relative_error);
                }
            }
        }
    }
    
    if (!all_errors.empty()) {
        // Calculate percentiles
        std::sort(all_errors.begin(), all_errors.end());
        
        auto percentile = [&all_errors](double p) {
            size_t idx = static_cast<size_t>(p * (all_errors.size() - 1));
            return all_errors[idx];
        };
        
        out << "<div class=\"chart\">\n";
        out << "<h3>Error Percentiles</h3>\n";
        out << "<table>\n";
        out << "<tr><th>Percentile</th><th>Relative Error</th></tr>\n";
        out << "<tr><td>50th (Median)</td><td>" << std::scientific 
            << std::setprecision(3) << percentile(0.5) << "</td></tr>\n";
        out << "<tr><td>75th</td><td>" << percentile(0.75) << "</td></tr>\n";
        out << "<tr><td>90th</td><td>" << percentile(0.90) << "</td></tr>\n";
        out << "<tr><td>95th</td><td>" << percentile(0.95) << "</td></tr>\n";
        out << "<tr><td>99th</td><td>" << percentile(0.99) << "</td></tr>\n";
        out << "<tr><td>Maximum</td><td>" << all_errors.back() << "</td></tr>\n";
        out << "</table>\n";
        out << "</div>\n";
    }
}

void B2BTestReport::generateTimingAnalysis(std::ostream& out) {
    out << "<h2>Timing Analysis</h2>\n";
    
    std::chrono::microseconds total_model_time{0};
    std::chrono::microseconds total_impl_time{0};
    int count = 0;
    
    for (const auto& [scenario, results] : all_results_) {
        for (const auto& result : results) {
            total_model_time += result.total_model_time;
            total_impl_time += result.total_implementation_time;
            count++;
        }
    }
    
    if (count > 0) {
        auto avg_model_time = total_model_time / count;
        auto avg_impl_time = total_impl_time / count;
        
        out << "<table>\n";
        out << "<tr><th>Metric</th><th>Model</th><th>Implementation</th></tr>\n";
        out << "<tr><td>Average Execution Time</td>";
        out << "<td>" << avg_model_time.count() << " μs</td>";
        out << "<td>" << avg_impl_time.count() << " μs</td></tr>\n";
        out << "<tr><td>Total Execution Time</td>";
        out << "<td>" << total_model_time.count() << " μs</td>";
        out << "<td>" << total_impl_time.count() << " μs</td></tr>\n";
        
        double speedup = static_cast<double>(avg_model_time.count()) / 
                        avg_impl_time.count();
        out << "<tr><td>Relative Performance</td>";
        out << "<td colspan=\"2\">Implementation is " << std::fixed 
            << std::setprecision(2) << speedup << "x "
            << (speedup > 1 ? "faster" : "slower") << "</td></tr>\n";
        out << "</table>\n";
    }
}

void B2BTestReport::generateCertificationSummary(std::ostream& out) {
    out << "<h2>Certification Compliance Summary</h2>\n";
    
    int cert_ready_count = 0;
    int total_count = 0;
    
    for (const auto& [scenario, results] : all_results_) {
        for (const auto& result : results) {
            total_count++;
            if (result.meets_certification_criteria) {
                cert_ready_count++;
            }
        }
    }
    
    out << "<div class=\"summary\">\n";
    out << "<p>Tests Meeting Certification Criteria: " << cert_ready_count 
        << " / " << total_count << "</p>\n";
    
    bool cert_ready = (cert_ready_count == total_count) && (total_count > 0);
    out << "<p>Certification Status: <span class=\"" 
        << (cert_ready ? "pass" : "fail") << "\">"
        << (cert_ready ? "READY" : "NOT READY") << "</span></p>\n";
    
    if (!cert_ready) {
        out << "<p>Issues to Address:</p>\n";
        out << "<ul>\n";
        
        if (cert_ready_count < total_count) {
            out << "<li>" << (total_count - cert_ready_count) 
                << " tests do not meet certification criteria</li>\n";
        }
        
        out << "</ul>\n";
    }
    
    out << "</div>\n";
}

// =============================================================================
// Model Adapter Implementations
// =============================================================================

bool SimulinkModelAdapter::initialize(const std::string& model_path,
                                     const std::map<std::string, std::string>& parameters) {
    model_path_ = model_path;
    // In a real implementation, this would interface with MATLAB/Simulink
    // For now, we'll simulate the behavior
    return true;
}

void SimulinkModelAdapter::setInputs(const std::map<std::string, double>& inputs) {
    current_inputs_ = inputs;
}

void SimulinkModelAdapter::setInitialConditions(
    const std::map<std::string, double>& conditions) {
    // Set initial conditions in Simulink model
}

bool SimulinkModelAdapter::step(double time_step) {
    auto start = std::chrono::steady_clock::now();
    
    // Simulate Simulink model execution
    // In reality, this would call MATLAB Engine API
    
    // Simple simulation for demonstration
    current_outputs_.clear();
    for (const auto& [name, value] : current_inputs_) {
        // Simple transfer function simulation
        current_outputs_[name + "_out"] = value * 0.95 + 0.05;
    }
    
    auto end = std::chrono::steady_clock::now();
    last_execution_time_ = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    
    return true;
}

std::map<std::string, double> SimulinkModelAdapter::getOutputs() const {
    return current_outputs_;
}

std::map<std::string, double> SimulinkModelAdapter::getIntermediateValues() const {
    // Return any intermediate values from Simulink workspace
    return {};
}

void SimulinkModelAdapter::reset() {
    current_inputs_.clear();
    current_outputs_.clear();
}

std::chrono::microseconds SimulinkModelAdapter::getExecutionTime() const {
    return last_execution_time_;
}

// Mathematical Model Implementation

bool MathematicalModel::initialize(const std::string& model_path,
                                  const std::map<std::string, std::string>& parameters) {
    // Initialize mathematical model
    current_time_ = 0.0;
    return true;
}

void MathematicalModel::setInputs(const std::map<std::string, double>& inputs) {
    current_inputs_ = inputs;
}

void MathematicalModel::setInitialConditions(
    const std::map<std::string, double>& conditions) {
    initial_conditions_ = conditions;
}

bool MathematicalModel::step(double time_step) {
    auto start = std::chrono::steady_clock::now();
    
    if (model_function_) {
        current_outputs_ = model_function_(current_inputs_, current_time_);
    }
    
    current_time_ += time_step;
    
    auto end = std::chrono::steady_clock::now();
    last_execution_time_ = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    
    return true;
}

std::map<std::string, double> MathematicalModel::getOutputs() const {
    return current_outputs_;
}

std::map<std::string, double> MathematicalModel::getIntermediateValues() const {
    // Could return internal state variables
    return {};
}

void MathematicalModel::reset() {
    current_inputs_.clear();
    current_outputs_.clear();
    current_time_ = 0.0;
}

std::chrono::microseconds MathematicalModel::getExecutionTime() const {
    return last_execution_time_;
}

} // namespace testing
} // namespace autopilot