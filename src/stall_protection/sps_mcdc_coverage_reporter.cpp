#include "sps_mcdc_coverage_reporter.h"
#include "certification.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

SPSMCDCCoverageReporter::SPSMCDCCoverageReporter()
    : sps_(nullptr)
    , initialized_(false)
    , collection_active_(false)
    , total_decisions_(0)
    , total_conditions_(0)
    , total_test_cases_executed_(0)
    , decisions_fully_covered_(0) {

    tool_adapter_ = std::make_unique<MCDCCoverageToolAdapter>();
}

StatusCode SPSMCDCCoverageReporter::initialize(StallProtectionSystem* sps_instance) {
    if (!sps_instance) {
        return StatusCode::NULL_POINTER;
    }

    sps_ = sps_instance;

    // Register all decision points in the SPS logic
    size_t registered = registerDecisionPoints();
    if (registered == 0) {
        return StatusCode::CONFIGURATION_ERROR;
    }

    // Initialize coverage tool adapter
    CoverageToolConfig config;
    config.tool_type = CoverageToolConfig::ToolType::CUSTOM;
    config.real_time_collection = true;

    StatusCode status = tool_adapter_->initialize(config);
    if (status != StatusCode::OK) {
        return status;
    }

    initialized_ = true;
    return StatusCode::OK;
}

size_t SPSMCDCCoverageReporter::registerDecisionPoints() {
    decision_points_.clear();
    dal_a_critical_decisions_.clear();

    // Register all critical decision points in SPS
    registerStallDetectionDecisions();
    registerStickShakerDecisions();
    registerStickPusherDecisions();
    registerTimingDecisions();
    registerCoordinationDecisions();

    total_decisions_ = decision_points_.size();
    total_conditions_ = 0;

    for (const auto& [id, decision] : decision_points_) {
        total_conditions_ += decision.num_conditions;
    }

    return total_decisions_;
}

void SPSMCDCCoverageReporter::registerStallDetectionDecisions() {
    // Basic stall detection decision
    SPSDecisionPoint basic_stall;
    basic_stall.decision_id = "SPS_STALL_DETECTION_BASIC";
    basic_stall.description = "Basic stall detection based on AoA, airspeed validity, and sensor status";
    basic_stall.source_location = "standard_sps.cpp:updateStallProtection";
    basic_stall.conditions = {
        "aoa >= stall_threshold",
        "airspeed_valid",
        "aoa_valid"
    };
    basic_stall.num_conditions = 3;
    basic_stall.requires_independence = true;

    decision_points_[basic_stall.decision_id] = basic_stall;
    dal_a_critical_decisions_.push_back(basic_stall.decision_id);

    // Stall state determination decision tree
    SPSDecisionPoint state_determination;
    state_determination.decision_id = "SPS_STATE_DETERMINATION";
    state_determination.description = "State transition logic for stall protection states";
    state_determination.source_location = "standard_sps.cpp:determineState";
    state_determination.conditions = {
        "filtered_aoa_margin_ < 0.0",
        "filtered_aoa_margin_ < protection_margin_",
        "filtered_aoa_margin_ < warning_margin_",
        "filtered_aoa_margin_ < warning_margin_ * 1.5"
    };
    state_determination.num_conditions = 4;
    state_determination.requires_independence = true;

    decision_points_[state_determination.decision_id] = state_determination;
    dal_a_critical_decisions_.push_back(state_determination.decision_id);

    // Multi-sensor validation decision
    SPSDecisionPoint sensor_validation;
    sensor_validation.decision_id = "SPS_SENSOR_VALIDATION";
    sensor_validation.description = "Multi-sensor validation and fusion logic";
    sensor_validation.source_location = "standard_sps.cpp:validateSensors";
    sensor_validation.conditions = {
        "primary_aoa_valid",
        "backup_aoa_valid",
        "sensors_agree",
        "single_sensor_mode",
        "primary_valid"
    };
    sensor_validation.num_conditions = 5;
    sensor_validation.requires_independence = true;

    decision_points_[sensor_validation.decision_id] = sensor_validation;
}

void SPSMCDCCoverageReporter::registerStickShakerDecisions() {
    // Stick shaker activation decision
    SPSDecisionPoint shaker_activation;
    shaker_activation.decision_id = "SPS_STICK_SHAKER_ACTIVATION";
    shaker_activation.description = "Stick shaker activation logic";
    shaker_activation.source_location = "standard_sps.cpp:updateStickShaker";
    shaker_activation.conditions = {
        "aoa >= shaker_threshold",
        "protection_enabled",
        "!pilot_override",
        "airspeed < shaker_speed_limit"
    };
    shaker_activation.num_conditions = 4;
    shaker_activation.requires_independence = true;

    decision_points_[shaker_activation.decision_id] = shaker_activation;
    dal_a_critical_decisions_.push_back(shaker_activation.decision_id);

    // Stick shaker margin validation (5-knot requirement)
    SPSDecisionPoint shaker_margin;
    shaker_margin.decision_id = "SPS_SHAKER_MARGIN_VALIDATION";
    shaker_margin.description = "5-knot margin requirement validation";
    shaker_margin.source_location = "standard_sps.cpp:validateStickShakerMargin";
    shaker_margin.conditions = {
        "speed_margin >= 5.0"
    };
    shaker_margin.num_conditions = 1;
    shaker_margin.requires_independence = true;

    decision_points_[shaker_margin.decision_id] = shaker_margin;

    // Predictive stick shaker activation
    SPSDecisionPoint predictive_shaker;
    predictive_shaker.decision_id = "SPS_PREDICTIVE_SHAKER";
    predictive_shaker.description = "Predictive stick shaker activation logic";
    predictive_shaker.source_location = "standard_sps.cpp:updateStickShaker";
    predictive_shaker.conditions = {
        "!traditional_activation",
        "predicted_stall_",
        "prediction_confidence_ > 0.8",
        "predicted_time_to_stall_sec_ < prediction_window_sec_ * 0.5",
        "speed_margin >= 3.0"
    };
    predictive_shaker.num_conditions = 5;
    predictive_shaker.requires_independence = true;

    decision_points_[predictive_shaker.decision_id] = predictive_shaker;
}

void SPSMCDCCoverageReporter::registerStickPusherDecisions() {
    // Stick pusher activation decision
    SPSDecisionPoint pusher_activation;
    pusher_activation.decision_id = "SPS_STICK_PUSHER_ACTIVATION";
    pusher_activation.description = "Stick pusher activation with complex conditions";
    pusher_activation.source_location = "standard_sps.cpp:updateStickPusher";
    pusher_activation.conditions = {
        "aoa >= pusher_threshold",
        "stall_imminent || stall_detected",
        "altitude > min_pusher_alt",
        "!manual_override"
    };
    pusher_activation.num_conditions = 4;
    pusher_activation.requires_independence = true;

    decision_points_[pusher_activation.decision_id] = pusher_activation;
    dal_a_critical_decisions_.push_back(pusher_activation.decision_id);

    // Stick pusher timing validation (1-second requirement)
    SPSDecisionPoint pusher_timing;
    pusher_timing.decision_id = "SPS_PUSHER_TIMING_VALIDATION";
    pusher_timing.description = "1-second pusher activation timing requirement";
    pusher_timing.source_location = "standard_sps.cpp:recordPusherTimingViolation";
    pusher_timing.conditions = {
        "state_ >= STALL_PROTECTION",
        "exceedance_duration_sec >= MAX_PUSHER_ACTIVATION_SEC",
        "!stick_pusher_.active"
    };
    pusher_timing.num_conditions = 3;
    pusher_timing.requires_independence = true;

    decision_points_[pusher_timing.decision_id] = pusher_timing;
}

void SPSMCDCCoverageReporter::registerTimingDecisions() {
    // Warning duration validation (3-second requirement)
    SPSDecisionPoint warning_duration;
    warning_duration.decision_id = "SPS_WARNING_DURATION_VALIDATION";
    warning_duration.description = "3-second warning duration requirement";
    warning_duration.source_location = "standard_sps.cpp:validateWarningDuration";
    warning_duration.conditions = {
        "state_ == STALL_WARNING || state_ == APPROACHING_STALL",
        "remaining_warning_time >= 3.0 || warning_duration_sec >= 3.0"
    };
    warning_duration.num_conditions = 2;
    warning_duration.requires_independence = true;

    decision_points_[warning_duration.decision_id] = warning_duration;
    dal_a_critical_decisions_.push_back(warning_duration.decision_id);
}

void SPSMCDCCoverageReporter::registerCoordinationDecisions() {
    // Protection priority resolution
    SPSDecisionPoint priority_resolution;
    priority_resolution.decision_id = "SPS_PRIORITY_RESOLUTION";
    priority_resolution.description = "Protection system priority resolution logic";
    priority_resolution.source_location = "standard_sps.cpp:hasProtectionPriority";
    priority_resolution.conditions = {
        "other_status.active",
        "protection_status_.active",
        "protection_status_.priority > other_status.priority",
        "protection_status_.priority == other_status.priority",
        "other_status.system == OVERSPEED_PROTECTION",
        "protection_status_.activation_time <= other_status.activation_time"
    };
    priority_resolution.num_conditions = 6;
    priority_resolution.requires_independence = true;

    decision_points_[priority_resolution.decision_id] = priority_resolution;

    // Protection command modification decision tree
    SPSDecisionPoint command_protection;
    command_protection.decision_id = "SPS_COMMAND_PROTECTION";
    command_protection.description = "Control command protection logic";
    command_protection.source_location = "standard_sps.cpp:protectCommands";
    command_protection.conditions = {
        "state_ == NORMAL && predicted_stall_",
        "state_ == STALL_WARNING && elevator < 0.0",
        "state_ == STALL_PROTECTION && stick_pusher_.active",
        "elevator > 0.0"
    };
    command_protection.num_conditions = 4;
    command_protection.requires_independence = true;

    decision_points_[command_protection.decision_id] = command_protection;
    dal_a_critical_decisions_.push_back(command_protection.decision_id);
}

StatusCode SPSMCDCCoverageReporter::startCoverageCollection(const std::string& test_suite_name) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (collection_active_) {
        return StatusCode::ALREADY_ACTIVE;
    }

    current_test_suite_ = test_suite_name;
    collection_start_time_ = std::chrono::steady_clock::now();
    collection_active_ = true;

    // Clear previous test data
    test_cases_by_decision_.clear();
    coverage_by_decision_.clear();
    total_test_cases_executed_ = 0;
    decisions_fully_covered_ = 0;

    // Start tool adapter collection
    return tool_adapter_->startCollection(test_suite_name);
}

StatusCode SPSMCDCCoverageReporter::recordTestCase(const SPSMCDCTestCase& test_case) {
    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    // Validate test case
    if (!validateTestCase(test_case)) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Record the test case
    test_cases_by_decision_[test_case.decision_id].push_back(test_case);
    total_test_cases_executed_++;

    return StatusCode::OK;
}

StatusCode SPSMCDCCoverageReporter::stopCoverageCollection() {
    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    // Stop tool adapter collection
    StatusCode status = tool_adapter_->stopCollection();
    if (status != StatusCode::OK) {
        return status;
    }

    // Calculate coverage for all decisions
    for (const auto& [decision_id, decision] : decision_points_) {
        coverage_by_decision_[decision_id] = calculateCoverage(decision_id);

        if (coverage_by_decision_[decision_id].meets_dal_a_requirement) {
            decisions_fully_covered_++;
        }
    }

    collection_active_ = false;
    return StatusCode::OK;
}

SPSDecisionCoverage SPSMCDCCoverageReporter::getDecisionCoverage(const std::string& decision_id) const {
    auto it = coverage_by_decision_.find(decision_id);
    if (it != coverage_by_decision_.end()) {
        return it->second;
    }

    // Return empty coverage if not found
    return SPSDecisionCoverage();
}

double SPSMCDCCoverageReporter::getOverallCoverage() const {
    if (total_decisions_ == 0) {
        return 0.0;
    }

    double total_coverage = 0.0;
    for (const auto& [id, coverage] : coverage_by_decision_) {
        total_coverage += coverage.coverage_percentage;
    }

    return total_coverage / total_decisions_;
}

bool SPSMCDCCoverageReporter::meetsDALARequirement() const {
    // For DAL A, all critical decisions must have 100% MC/DC coverage
    for (const auto& decision_id : dal_a_critical_decisions_) {
        auto it = coverage_by_decision_.find(decision_id);
        if (it == coverage_by_decision_.end() || !it->second.meets_dal_a_requirement) {
            return false;
        }
    }

    return true;
}

StatusCode SPSMCDCCoverageReporter::generateDO178CReport(const std::string& output_path) {
    std::ofstream report(output_path);
    if (!report.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    report << "DO-178C MC/DC Coverage Report - Stall Protection System\n";
    report << "========================================================\n\n";

    report << "Test Suite: " << current_test_suite_ << "\n";
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    report << "Date: " << std::ctime(&now_time);
    report << "DAL: A (Catastrophic Failure Condition)\n\n";

    report << "Overall Statistics:\n";
    report << "------------------\n";
    report << "Total Decisions: " << total_decisions_ << "\n";
    report << "Total Conditions: " << total_conditions_ << "\n";
    report << "Total Test Cases Executed: " << total_test_cases_executed_ << "\n";
    report << "Decisions Fully Covered: " << decisions_fully_covered_ << "\n";
    report << "Overall MC/DC Coverage: " << std::fixed << std::setprecision(2)
           << getOverallCoverage() << "%\n";
    report << "Meets DAL A Requirement: " << (meetsDALARequirement() ? "YES" : "NO") << "\n\n";

    // Report for each decision
    report << "Decision Coverage Details:\n";
    report << "-------------------------\n\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        report << "Decision: " << decision_id << "\n";
        report << "Description: " << coverage.decision.description << "\n";
        report << "Location: " << coverage.decision.source_location << "\n";
        report << "Conditions (" << coverage.decision.num_conditions << "):\n";

        for (size_t i = 0; i < coverage.decision.conditions.size(); ++i) {
            report << "  C" << (i + 1) << ": " << coverage.decision.conditions[i] << "\n";
        }

        report << "\nCoverage Statistics:\n";
        report << "  Total Combinations: " << coverage.total_combinations << "\n";
        report << "  Covered Combinations: " << coverage.covered_combinations << "\n";
        report << "  MC/DC Pairs Required: " << coverage.mcdc_pairs_required << "\n";
        report << "  MC/DC Pairs Covered: " << coverage.mcdc_pairs_covered << "\n";
        report << "  Coverage Percentage: " << std::fixed << std::setprecision(2)
               << coverage.coverage_percentage << "%\n";
        report << "  Meets DAL A (100%): " << (coverage.meets_dal_a_requirement ? "YES" : "NO") << "\n";

        // Generate truth table
        report << "\nTruth Table:\n";
        report << generateTruthTable(coverage.decision);

        report << "\n" << std::string(60, '-') << "\n\n";
    }

    // Missing test cases
    auto missing_cases = identifyMissingTestCases();
    if (!missing_cases.empty()) {
        report << "\nMissing Test Cases for Full Coverage:\n";
        report << "-------------------------------------\n";
        for (const auto& missing : missing_cases) {
            report << "- " << missing << "\n";
        }
    }

    report.close();
    return StatusCode::OK;
}

StatusCode SPSMCDCCoverageReporter::exportCertificationEvidence(const std::string& export_dir) {
    // Export MC/DC coverage data in certification-ready format
    std::string coverage_file = export_dir + "/sps_mcdc_coverage.xml";
    std::string analysis_file = export_dir + "/sps_mcdc_analysis.txt";
    std::string evidence_file = export_dir + "/sps_mcdc_evidence.json";

    // Generate XML format for certification tools
    std::ofstream xml_out(coverage_file);
    if (!xml_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    xml_out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml_out << "<MCDCCoverageReport>\n";
    xml_out << "  <System>StallProtectionSystem</System>\n";
    xml_out << "  <DAL>A</DAL>\n";
    xml_out << "  <TestSuite>" << current_test_suite_ << "</TestSuite>\n";
    xml_out << "  <OverallCoverage>" << getOverallCoverage() << "</OverallCoverage>\n";
    xml_out << "  <MeetsRequirement>" << (meetsDALARequirement() ? "true" : "false")
            << "</MeetsRequirement>\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        xml_out << "  <Decision id=\"" << decision_id << "\">\n";
        xml_out << "    <Coverage>" << coverage.coverage_percentage << "</Coverage>\n";
        xml_out << "    <TestCases>" << coverage.test_cases.size() << "</TestCases>\n";
        xml_out << "    <Complete>" << (coverage.meets_dal_a_requirement ? "true" : "false")
                << "</Complete>\n";
        xml_out << "  </Decision>\n";
    }

    xml_out << "</MCDCCoverageReport>\n";
    xml_out.close();

    // Export detailed analysis
    std::ofstream analysis_out(analysis_file);
    if (!analysis_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    analysis_out << getDetailedMCDCAnalysis();
    analysis_out.close();

    return StatusCode::OK;
}

std::vector<std::string> SPSMCDCCoverageReporter::identifyMissingTestCases() const {
    std::vector<std::string> missing_cases;

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        if (!coverage.meets_dal_a_requirement) {
            // Analyze which condition combinations are missing
            size_t total_combinations = 1 << coverage.decision.num_conditions;
            std::vector<bool> tested_combinations(total_combinations, false);

            // Mark tested combinations
            for (const auto& test_case : coverage.test_cases) {
                size_t index = 0;
                for (size_t i = 0; i < test_case.condition_values.size(); ++i) {
                    if (test_case.condition_values[i]) {
                        index |= (1 << i);
                    }
                }
                tested_combinations[index] = true;
            }

            // Identify missing combinations that would improve MC/DC coverage
            for (size_t i = 0; i < total_combinations; ++i) {
                if (!tested_combinations[i]) {
                    std::stringstream ss;
                    ss << decision_id << ": Test case with conditions [";

                    for (size_t j = 0; j < coverage.decision.num_conditions; ++j) {
                        ss << (((i >> j) & 1) ? "T" : "F");
                        if (j < coverage.decision.num_conditions - 1) ss << ",";
                    }

                    ss << "]";
                    missing_cases.push_back(ss.str());
                }
            }
        }
    }

    return missing_cases;
}

bool SPSMCDCCoverageReporter::verifyConditionIndependence(const std::string& decision_id) const {
    auto it = coverage_by_decision_.find(decision_id);
    if (it == coverage_by_decision_.end()) {
        return false;
    }

    const auto& coverage = it->second;
    const auto& test_cases = coverage.test_cases;

    // For each condition, verify it independently affects the outcome
    for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
        if (!checkConditionIndependence(test_cases, i)) {
            return false;
        }
    }

    return true;
}

std::string SPSMCDCCoverageReporter::getDetailedMCDCAnalysis() const {
    std::stringstream analysis;

    analysis << "Detailed MC/DC Analysis for Stall Protection System\n";
    analysis << "==================================================\n\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        analysis << "Decision: " << decision_id << "\n";
        analysis << "MC/DC Coverage: " << coverage.coverage_percentage << "%\n";

        // Analyze condition independence
        bool all_independent = verifyConditionIndependence(decision_id);
        analysis << "Condition Independence Verified: " << (all_independent ? "YES" : "NO") << "\n";

        if (!all_independent) {
            analysis << "WARNING: Not all conditions show independence. ";
            analysis << "Additional test cases required.\n";
        }

        // Analyze test efficiency
        size_t min_tests = coverage.decision.num_conditions + 1;
        size_t actual_tests = coverage.test_cases.size();
        double efficiency = (min_tests > 0) ? (double(min_tests) / actual_tests * 100.0) : 0.0;

        analysis << "Test Efficiency: " << std::fixed << std::setprecision(1)
                 << efficiency << "% (";
        analysis << actual_tests << " tests executed, " << min_tests << " minimum required)\n";

        analysis << "\n";
    }

    // Critical decisions analysis
    analysis << "\nCritical Decisions (DAL A Requirements):\n";
    analysis << "----------------------------------------\n";

    for (const auto& critical_id : dal_a_critical_decisions_) {
        auto it = coverage_by_decision_.find(critical_id);
        if (it != coverage_by_decision_.end()) {
            analysis << critical_id << ": "
                     << (it->second.meets_dal_a_requirement ? "PASS" : "FAIL") << "\n";
        }
    }

    return analysis.str();
}

SPSDecisionCoverage SPSMCDCCoverageReporter::calculateCoverage(const std::string& decision_id) const {
    SPSDecisionCoverage coverage;

    auto decision_it = decision_points_.find(decision_id);
    if (decision_it == decision_points_.end()) {
        return coverage;
    }

    coverage.decision = decision_it->second;
    coverage.total_combinations = 1 << coverage.decision.num_conditions;
    coverage.mcdc_pairs_required = coverage.decision.num_conditions + 1;

    auto test_cases_it = test_cases_by_decision_.find(decision_id);
    if (test_cases_it != test_cases_by_decision_.end()) {
        coverage.test_cases = test_cases_it->second;

        // Count unique combinations tested
        std::set<std::vector<bool>> unique_combinations;
        for (const auto& test_case : coverage.test_cases) {
            unique_combinations.insert(test_case.condition_values);
        }
        coverage.covered_combinations = unique_combinations.size();

        // Count MC/DC pairs covered
        coverage.mcdc_pairs_covered = 0;
        for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
            if (checkConditionIndependence(coverage.test_cases, i)) {
                coverage.mcdc_pairs_covered++;
            }
        }

        // Calculate coverage percentage
        if (coverage.decision.num_conditions > 0) {
            coverage.coverage_percentage =
                (double(coverage.mcdc_pairs_covered) / coverage.decision.num_conditions) * 100.0;
        } else {
            coverage.coverage_percentage = 0.0;
        }

        coverage.meets_dal_a_requirement = (coverage.coverage_percentage >= 100.0);
    } else {
        coverage.covered_combinations = 0;
        coverage.mcdc_pairs_covered = 0;
        coverage.coverage_percentage = 0.0;
        coverage.meets_dal_a_requirement = false;
    }

    return coverage;
}

bool SPSMCDCCoverageReporter::checkConditionIndependence(
    const std::vector<SPSMCDCTestCase>& test_cases,
    size_t condition_index) const {

    // Find test case pairs where only the specified condition changes
    for (size_t i = 0; i < test_cases.size(); ++i) {
        for (size_t j = i + 1; j < test_cases.size(); ++j) {
            const auto& case1 = test_cases[i];
            const auto& case2 = test_cases[j];

            // Check if only the target condition differs
            bool only_target_differs = true;
            bool target_differs = false;

            for (size_t k = 0; k < case1.condition_values.size(); ++k) {
                if (k == condition_index) {
                    if (case1.condition_values[k] != case2.condition_values[k]) {
                        target_differs = true;
                    }
                } else {
                    if (case1.condition_values[k] != case2.condition_values[k]) {
                        only_target_differs = false;
                        break;
                    }
                }
            }

            // If only target condition differs and outcome changes, independence is shown
            if (only_target_differs && target_differs &&
                case1.decision_outcome != case2.decision_outcome) {
                return true;
            }
        }
    }

    return false;
}

std::string SPSMCDCCoverageReporter::generateTruthTable(const SPSDecisionPoint& decision) const {
    std::stringstream table;

    // Header
    table << "  ";
    for (size_t i = 0; i < decision.num_conditions; ++i) {
        table << "C" << (i + 1) << " ";
    }
    table << "| D\n";
    table << "  " << std::string(decision.num_conditions * 3 + 3, '-') << "\n";

    auto test_cases_it = test_cases_by_decision_.find(decision.decision_id);
    if (test_cases_it != test_cases_by_decision_.end()) {
        // Sort test cases for consistent output
        std::vector<SPSMCDCTestCase> sorted_cases = test_cases_it->second;
        std::sort(sorted_cases.begin(), sorted_cases.end(),
            [](const SPSMCDCTestCase& a, const SPSMCDCTestCase& b) {
                return a.test_id < b.test_id;
            });

        for (const auto& test_case : sorted_cases) {
            table << "  ";
            for (bool condition : test_case.condition_values) {
                table << (condition ? "T" : "F") << "  ";
            }
            table << "| " << (test_case.decision_outcome ? "T" : "F") << "\n";
        }
    }

    return table.str();
}

bool SPSMCDCCoverageReporter::validateTestCase(const SPSMCDCTestCase& test_case) const {
    // Check if decision ID exists
    auto it = decision_points_.find(test_case.decision_id);
    if (it == decision_points_.end()) {
        return false;
    }

    // Check if condition values match expected count
    if (test_case.condition_values.size() != it->second.num_conditions) {
        return false;
    }

    return true;
}

std::unique_ptr<SPSMCDCCoverageReporter> createSPSMCDCReporter() {
    return std::make_unique<SPSMCDCCoverageReporter>();
}

} // namespace ap
