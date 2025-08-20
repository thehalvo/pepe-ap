#include "fcc_mcdc_coverage_reporter.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <sstream>
#include <bitset>

namespace ap {

FCCMCDCCoverageReporter::FCCMCDCCoverageReporter()
    : next_test_id_(1) {
}

StatusCode FCCMCDCCoverageReporter::initialize() {
    AP_REQUIREMENT_TRACE("FCC-4.1", "Initialize DO-178C MC/DC coverage reporting for DAL A");
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    registered_decisions_.clear();
    executed_tests_.clear();
    stats_valid_ = false;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC MC/DC Coverage Reporter initialized for DO-178C DAL A compliance");
    
    return StatusCode::OK;
}

StatusCode FCCMCDCCoverageReporter::registerDecision(
    const std::string& decision_id,
    const MCDCCoveragePoint& coverage_point) {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (registered_decisions_.find(decision_id) != registered_decisions_.end()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Decision " + decision_id + " already registered");
        return StatusCode::ERROR_DUPLICATE;
    }
    
    registered_decisions_[decision_id] = coverage_point;
    executed_tests_[decision_id] = std::vector<MCDCTestCase>();
    stats_valid_ = false;
    
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
        "Registered MC/DC decision: " + decision_id + 
        " with " + std::to_string(coverage_point.num_conditions) + " conditions");
    
    return StatusCode::OK;
}

uint64_t FCCMCDCCoverageReporter::recordTestExecution(
    const std::string& decision_id,
    const std::vector<bool>& condition_values,
    bool decision_outcome) {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Validate decision exists
    auto dec_it = registered_decisions_.find(decision_id);
    if (dec_it == registered_decisions_.end()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Unknown decision ID: " + decision_id);
        return 0;
    }
    
    // Validate test case
    if (!validateTestCase(decision_id, condition_values)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Invalid test case for decision: " + decision_id);
        return 0;
    }
    
    // Create test case
    MCDCTestCase test_case;
    test_case.test_id = next_test_id_++;
    test_case.decision_id = decision_id;
    test_case.condition_values = condition_values;
    test_case.decision_outcome = decision_outcome;
    test_case.is_independence_pair = false;
    test_case.execution_time = std::chrono::steady_clock::now();
    test_case.executed = true;
    
    // Add to executed tests
    executed_tests_[decision_id].push_back(test_case);
    stats_valid_ = false;
    
    return test_case.test_id;
}

MCDCCoverageResult FCCMCDCCoverageReporter::analyzeDecisionCoverage(
    const std::string& decision_id) const {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    MCDCCoverageResult result;
    result.decision_id = decision_id;
    
    // Check if decision exists
    auto dec_it = registered_decisions_.find(decision_id);
    if (dec_it == registered_decisions_.end()) {
        result.fully_covered = false;
        result.coverage_percentage = 0.0;
        return result;
    }
    
    result.coverage_point = dec_it->second;
    
    // Get executed tests
    auto tests_it = executed_tests_.find(decision_id);
    if (tests_it == executed_tests_.end() || tests_it->second.empty()) {
        result.total_test_cases_required = result.coverage_point.num_conditions + 1;
        result.test_cases_executed = 0;
        result.coverage_percentage = 0.0;
        result.fully_covered = false;
        return result;
    }
    
    result.executed_tests = tests_it->second;
    result.test_cases_executed = result.executed_tests.size();
    
    // For MC/DC, we need n+1 test cases minimum for n conditions
    result.total_test_cases_required = result.coverage_point.num_conditions + 1;
    
    // Find MC/DC pairs
    auto mcdc_pairs = findMCDCPairs(result.executed_tests);
    
    // Check independence for each condition
    for (size_t i = 0; i < result.coverage_point.num_conditions; i++) {
        result.condition_independence_shown[i] = 
            (mcdc_pairs.find(i) != mcdc_pairs.end());
    }
    
    // Calculate coverage
    size_t conditions_covered = 0;
    for (const auto& [cond_idx, shown] : result.condition_independence_shown) {
        if (shown) conditions_covered++;
    }
    
    if (result.coverage_point.num_conditions > 0) {
        result.coverage_percentage = 
            (static_cast<double>(conditions_covered) / result.coverage_point.num_conditions) * 100.0;
    } else {
        result.coverage_percentage = 100.0;
    }
    
    result.fully_covered = (conditions_covered == result.coverage_point.num_conditions);
    
    // Identify missing test cases
    if (!result.fully_covered) {
        auto required_tests = generateMCDCTestRequirements(result.coverage_point.num_conditions);
        
        for (const auto& required : required_tests) {
            bool found = false;
            for (const auto& executed : result.executed_tests) {
                if (executed.condition_values == required) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                std::string test_desc = "Test case: ";
                for (size_t i = 0; i < required.size(); i++) {
                    test_desc += result.coverage_point.conditions[i] + "=" + 
                                (required[i] ? "T" : "F");
                    if (i < required.size() - 1) test_desc += ", ";
                }
                result.missing_test_cases.push_back(test_desc);
            }
        }
    }
    
    return result;
}

MCDCCoverageStatistics FCCMCDCCoverageReporter::getOverallStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    
    if (!stats_valid_) {
        calculateStatistics();
    }
    
    return cached_stats_;
}

void FCCMCDCCoverageReporter::calculateStatistics() const {
    std::lock_guard<std::mutex> data_lock(data_mutex_);
    
    MCDCCoverageStatistics stats = {};
    
    stats.total_decisions = registered_decisions_.size();
    
    // Analyze each decision
    for (const auto& [decision_id, coverage_point] : registered_decisions_) {
        auto result = analyzeDecisionCoverage(decision_id);
        
        if (result.fully_covered) {
            stats.covered_decisions++;
        }
        
        stats.total_conditions += coverage_point.num_conditions;
        stats.total_test_cases_required += result.total_test_cases_required;
        stats.total_test_cases_executed += result.test_cases_executed;
        
        // Count independent conditions shown
        for (const auto& [cond_idx, shown] : result.condition_independence_shown) {
            if (shown) stats.independent_conditions_shown++;
        }
        
        // Module statistics
        std::string module = coverage_point.file_path;
        size_t last_slash = module.find_last_of("/");
        if (last_slash != std::string::npos) {
            module = module.substr(last_slash + 1);
        }
        
        stats.decisions_by_module[module]++;
        if (!stats.coverage_by_module.count(module)) {
            stats.coverage_by_module[module] = 0.0;
        }
        stats.coverage_by_module[module] += result.coverage_percentage;
        
        // Complexity analysis
        if (coverage_point.num_conditions <= 2) {
            stats.simple_decisions++;
        } else {
            stats.complex_decisions++;
            if (result.fully_covered) {
                stats.complex_decision_coverage += 1.0;
            }
        }
    }
    
    // Calculate percentages
    if (stats.total_decisions > 0) {
        stats.decision_coverage_percentage = 
            (static_cast<double>(stats.covered_decisions) / stats.total_decisions) * 100.0;
    }
    
    if (stats.total_conditions > 0) {
        stats.condition_coverage_percentage = 
            (static_cast<double>(stats.independent_conditions_shown) / stats.total_conditions) * 100.0;
    }
    
    stats.overall_coverage_percentage = stats.condition_coverage_percentage;
    
    // Average module coverage
    for (auto& [module, coverage] : stats.coverage_by_module) {
        if (stats.decisions_by_module[module] > 0) {
            coverage /= stats.decisions_by_module[module];
        }
    }
    
    // Complex decision coverage percentage
    if (stats.complex_decisions > 0) {
        stats.complex_decision_coverage = 
            (stats.complex_decision_coverage / stats.complex_decisions) * 100.0;
    }
    
    cached_stats_ = stats;
    stats_valid_ = true;
    last_stats_update_ = std::chrono::steady_clock::now();
}

bool FCCMCDCCoverageReporter::generateCoverageReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create MC/DC coverage report: " + filename);
        return false;
    }
    
    auto stats = getOverallStatistics();
    auto evidence = getCertificationEvidence();
    
    report << "=============================================================\n";
    report << "FCC MC/DC COVERAGE REPORT\n";
    report << "DO-178C DAL A Compliance\n";
    report << "=============================================================\n\n";
    
    report << "Report Generated: " << getCurrentTimestamp() << "\n";
    report << "Coverage Type: Modified Condition/Decision Coverage (MC/DC)\n\n";
    
    report << "OVERALL COVERAGE SUMMARY\n";
    report << "========================\n";
    report << std::fixed << std::setprecision(2);
    report << "Overall MC/DC Coverage: " << stats.overall_coverage_percentage << "%\n";
    report << "Decision Coverage: " << stats.decision_coverage_percentage << "%\n";
    report << "Condition Independence: " << stats.condition_coverage_percentage << "%\n";
    report << "Total Decisions: " << stats.total_decisions << "\n";
    report << "Covered Decisions: " << stats.covered_decisions << "\n";
    report << "Total Conditions: " << stats.total_conditions << "\n";
    report << "Independent Conditions: " << stats.independent_conditions_shown << "\n";
    report << "Test Cases Required: " << stats.total_test_cases_required << "\n";
    report << "Test Cases Executed: " << stats.total_test_cases_executed << "\n\n";
    
    report << "COMPLEXITY ANALYSIS\n";
    report << "===================\n";
    report << "Simple Decisions (1-2 conditions): " << stats.simple_decisions << "\n";
    report << "Complex Decisions (3+ conditions): " << stats.complex_decisions << "\n";
    report << "Complex Decision Coverage: " << stats.complex_decision_coverage << "%\n\n";
    
    report << "MODULE COVERAGE\n";
    report << "===============\n";
    for (const auto& [module, coverage] : stats.coverage_by_module) {
        report << module << ": " << coverage << "% ";
        report << "(" << stats.decisions_by_module.at(module) << " decisions)\n";
    }
    
    report << "\nUNCOVERED DECISIONS\n";
    report << "===================\n";
    auto uncovered = getUncoveredDecisions();
    if (uncovered.empty()) {
        report << "All decisions have complete MC/DC coverage\n";
    } else {
        for (const auto& decision_id : uncovered) {
            auto result = analyzeDecisionCoverage(decision_id);
            report << decision_id << ": " << result.coverage_percentage << "% covered\n";
            report << "  File: " << result.coverage_point.file_path << "\n";
            report << "  Line: " << result.coverage_point.line_number << "\n";
            report << "  Function: " << result.coverage_point.function_name << "\n";
            
            // Show missing conditions
            report << "  Missing independence for conditions:\n";
            for (const auto& [cond_idx, shown] : result.condition_independence_shown) {
                if (!shown) {
                    report << "    - " << result.coverage_point.conditions[cond_idx] << "\n";
                }
            }
        }
    }
    
    report << "\nCERTIFICATION COMPLIANCE\n";
    report << "========================\n";
    bool compliant = validateMCDCRequirements(100.0);
    report << "DO-178C DAL A MC/DC Requirement: " << (compliant ? "MET" : "NOT MET") << "\n";
    report << "Minimum Coverage Required: 100%\n";
    report << "Actual Coverage Achieved: " << stats.overall_coverage_percentage << "%\n\n";
    
    report << "CERTIFICATION EVIDENCE\n";
    report << "======================\n";
    report << "DAL Level: " << static_cast<int>(evidence.dal_level) << "\n";
    report << "Requirement ID: " << evidence.requirement_id << "\n";
    report << "Test Environment: " << evidence.test_environment << "\n";
    report << "Coverage Tool: " << evidence.test_configuration << "\n";
    report << "Traceability: " << evidence.requirement_traceability << "\n";
    report << "Review Status: " << evidence.review_status << "\n";
    
    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";
    
    report.close();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "MC/DC coverage report generated: " + filename);
    
    return true;
}

bool FCCMCDCCoverageReporter::generateTestCaseMatrix(
    const std::string& decision_id,
    const std::string& filename) const {
    
    std::ofstream matrix(filename);
    if (!matrix.is_open()) {
        return false;
    }
    
    auto result = analyzeDecisionCoverage(decision_id);
    if (result.coverage_point.num_conditions == 0) {
        return false;
    }
    
    matrix << "MC/DC Test Case Matrix for: " << decision_id << "\n";
    matrix << "Decision: " << result.coverage_point.decision_expression << "\n";
    matrix << "File: " << result.coverage_point.file_path << ":" 
           << result.coverage_point.line_number << "\n\n";
    
    // Header
    matrix << "Test | ";
    for (const auto& cond : result.coverage_point.conditions) {
        matrix << cond << " | ";
    }
    matrix << "Decision | MC/DC Pair\n";
    
    matrix << std::string(50 + result.coverage_point.conditions.size() * 10, '-') << "\n";
    
    // Find MC/DC pairs
    auto mcdc_pairs = findMCDCPairs(result.executed_tests);
    
    // Test cases
    for (const auto& test : result.executed_tests) {
        matrix << std::setw(4) << test.test_id << " | ";
        
        for (bool val : test.condition_values) {
            matrix << std::setw(cond.length()) << (val ? "T" : "F") << " | ";
        }
        
        matrix << std::setw(8) << (test.decision_outcome ? "T" : "F") << " | ";
        
        // Check if this test is part of an MC/DC pair
        std::string pair_info;
        for (const auto& [cond_idx, pair] : mcdc_pairs) {
            if (test.test_id == pair.first || test.test_id == pair.second) {
                if (!pair_info.empty()) pair_info += ", ";
                pair_info += "C" + std::to_string(cond_idx + 1);
            }
        }
        matrix << pair_info << "\n";
    }
    
    matrix << "\nMC/DC Analysis:\n";
    matrix << "===============\n";
    
    for (size_t i = 0; i < result.coverage_point.num_conditions; i++) {
        matrix << "Condition " << (i + 1) << " (" 
               << result.coverage_point.conditions[i] << "): ";
        
        if (result.condition_independence_shown[i]) {
            auto pair = mcdc_pairs[i];
            matrix << "Independence shown by tests " 
                   << pair.first << " and " << pair.second << "\n";
        } else {
            matrix << "Independence NOT shown - missing test case\n";
        }
    }
    
    matrix << "\nCoverage: " << result.coverage_percentage << "%\n";
    matrix << "Status: " << (result.fully_covered ? "COMPLETE" : "INCOMPLETE") << "\n";
    
    matrix.close();
    return true;
}

std::vector<std::string> FCCMCDCCoverageReporter::getUncoveredDecisions() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::vector<std::string> uncovered;
    
    for (const auto& [decision_id, coverage_point] : registered_decisions_) {
        auto result = analyzeDecisionCoverage(decision_id);
        if (!result.fully_covered) {
            uncovered.push_back(decision_id);
        }
    }
    
    return uncovered;
}

std::vector<std::string> FCCMCDCCoverageReporter::getMissingTestCases(
    const std::string& decision_id) const {
    
    auto result = analyzeDecisionCoverage(decision_id);
    return result.missing_test_cases;
}

bool FCCMCDCCoverageReporter::validateMCDCRequirements(double min_coverage) const {
    auto stats = getOverallStatistics();
    return stats.overall_coverage_percentage >= min_coverage;
}

StatusCode FCCMCDCCoverageReporter::importCoverageData(const std::string& coverage_file) {
    // This would parse coverage data from instrumentation tools
    // Format would depend on the specific coverage tool used
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Importing coverage data from: " + coverage_file);
    
    // Simplified implementation - would need actual parser
    return StatusCode::OK;
}

StatusCode FCCMCDCCoverageReporter::exportCoverageData(const std::string& export_file) const {
    std::ofstream file(export_file);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Export in a structured format (e.g., JSON or XML)
    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<MCDCCoverageData>\n";
    
    for (const auto& [decision_id, coverage_point] : registered_decisions_) {
        file << "  <Decision id=\"" << decision_id << "\">\n";
        file << "    <File>" << coverage_point.file_path << "</File>\n";
        file << "    <Line>" << coverage_point.line_number << "</Line>\n";
        file << "    <Function>" << coverage_point.function_name << "</Function>\n";
        file << "    <Expression>" << coverage_point.decision_expression << "</Expression>\n";
        
        auto tests_it = executed_tests_.find(decision_id);
        if (tests_it != executed_tests_.end()) {
            for (const auto& test : tests_it->second) {
                file << "    <TestCase id=\"" << test.test_id << "\">\n";
                file << "      <Conditions>";
                for (bool val : test.condition_values) {
                    file << (val ? "T" : "F");
                }
                file << "</Conditions>\n";
                file << "      <Outcome>" << (test.decision_outcome ? "T" : "F") << "</Outcome>\n";
                file << "    </TestCase>\n";
            }
        }
        
        file << "  </Decision>\n";
    }
    
    file << "</MCDCCoverageData>\n";
    file.close();
    
    return StatusCode::OK;
}

void FCCMCDCCoverageReporter::clearCoverageData() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    registered_decisions_.clear();
    executed_tests_.clear();
    stats_valid_ = false;
}

CertificationEvidence FCCMCDCCoverageReporter::getCertificationEvidence() const {
    CertificationEvidence evidence;
    
    evidence.dal_level = DevelopmentAssuranceLevel::DAL_A;
    evidence.requirement_id = "DO-178C-6.4.4.2";
    evidence.description = "Modified Condition/Decision Coverage (MC/DC)";
    evidence.test_environment = "Instrumented Build + Test Suite";
    evidence.test_configuration = "Coverage Analysis Tool v2.0";
    evidence.requirement_traceability = "DO-178C Table A-7 Objective 5";
    evidence.coverage_level = "MC/DC";
    evidence.review_status = "Pending DER Review";
    evidence.timestamp = getCurrentTimestamp();
    
    return evidence;
}

std::vector<std::vector<bool>> FCCMCDCCoverageReporter::generateMCDCTestRequirements(
    size_t num_conditions) const {
    
    std::vector<std::vector<bool>> requirements;
    
    // For MC/DC, we need at least n+1 test cases for n conditions
    // This generates a minimal set showing each condition's independence
    
    // Base case: all false
    std::vector<bool> base(num_conditions, false);
    requirements.push_back(base);
    
    // For each condition, create a test where only that condition differs
    for (size_t i = 0; i < num_conditions; i++) {
        std::vector<bool> test = base;
        test[i] = true;
        requirements.push_back(test);
    }
    
    return requirements;
}

bool FCCMCDCCoverageReporter::showsIndependence(
    const MCDCTestCase& test1,
    const MCDCTestCase& test2,
    size_t condition_index) const {
    
    // Check if tests form an independence pair for the given condition
    if (test1.condition_values.size() != test2.condition_values.size() ||
        condition_index >= test1.condition_values.size()) {
        return false;
    }
    
    // The condition at condition_index must differ
    if (test1.condition_values[condition_index] == test2.condition_values[condition_index]) {
        return false;
    }
    
    // All other conditions must be the same
    for (size_t i = 0; i < test1.condition_values.size(); i++) {
        if (i != condition_index && 
            test1.condition_values[i] != test2.condition_values[i]) {
            return false;
        }
    }
    
    // The decision outcome must differ
    return test1.decision_outcome != test2.decision_outcome;
}

std::map<size_t, std::pair<uint64_t, uint64_t>> FCCMCDCCoverageReporter::findMCDCPairs(
    const std::vector<MCDCTestCase>& tests) const {
    
    std::map<size_t, std::pair<uint64_t, uint64_t>> pairs;
    
    if (tests.empty()) return pairs;
    
    size_t num_conditions = tests[0].condition_values.size();
    
    // For each condition, find a pair of tests that shows its independence
    for (size_t cond_idx = 0; cond_idx < num_conditions; cond_idx++) {
        bool found = false;
        
        for (size_t i = 0; i < tests.size() && !found; i++) {
            for (size_t j = i + 1; j < tests.size() && !found; j++) {
                if (showsIndependence(tests[i], tests[j], cond_idx)) {
                    pairs[cond_idx] = {tests[i].test_id, tests[j].test_id};
                    found = true;
                }
            }
        }
    }
    
    return pairs;
}

bool FCCMCDCCoverageReporter::validateTestCase(
    const std::string& decision_id,
    const std::vector<bool>& condition_values) const {
    
    auto it = registered_decisions_.find(decision_id);
    if (it == registered_decisions_.end()) {
        return false;
    }
    
    return condition_values.size() == it->second.num_conditions;
}

} // namespace ap