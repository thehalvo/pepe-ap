#include "hardware_verification_test_executor.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <filesystem>
#include <random>
#include <openssl/sha.h>

namespace ap {
namespace hardware {
namespace verification {

namespace fs = std::filesystem;

HardwareVerificationTestExecutor::HardwareVerificationTestExecutor()
    : initialized_(false) {
}

HardwareVerificationTestExecutor::~HardwareVerificationTestExecutor() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode HardwareVerificationTestExecutor::initialize(
    const HardwareTestExecutorConfig& config,
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Initialize hardware verification test executor");

    config_ = config;
    compliance_tracker_ = compliance_tracker;

    if (!config_.output_directory.empty()) {
        createDirectory(config_.output_directory);
        createDirectory(config_.output_directory + "/" + config_.results_subdirectory);
        createDirectory(config_.output_directory + "/" + config_.evidence_subdirectory);
        createDirectory(config_.output_directory + "/" + config_.reports_subdirectory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Hardware verification test executor initialized");

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::shutdown() {
    std::lock_guard<std::mutex> lock(executions_mutex_);

    for (auto& [test_id, result] : active_tests_) {
        if (result.overall_status == HardwareTestStatus::IN_PROGRESS) {
            result.overall_status = HardwareTestStatus::BLOCKED;
            result.execution_end = std::chrono::system_clock::now();
        }
    }

    initialized_ = false;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Hardware verification test executor shutdown");

    return StatusCode::OK;
}

std::optional<HardwareTestProcedure> HardwareVerificationTestExecutor::loadTestProcedure(
    const std::string& procedure_file) {

    std::ifstream file(procedure_file);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to open procedure file: " + procedure_file);
        return std::nullopt;
    }

    HardwareTestProcedure procedure;
    procedure.procedure_id = generateUniqueId("PROC");

    std::string line;
    while (std::getline(file, line)) {
        if (line.find("procedure_name:") != std::string::npos) {
            procedure.procedure_name = line.substr(line.find(":") + 1);
            while (!procedure.procedure_name.empty() && procedure.procedure_name[0] == ' ') {
                procedure.procedure_name = procedure.procedure_name.substr(1);
            }
        }
    }

    procedure.effective_date = std::chrono::system_clock::now();
    procedure.approved = true;

    return procedure;
}

StatusCode HardwareVerificationTestExecutor::registerTestProcedure(
    const HardwareTestProcedure& procedure) {

    std::lock_guard<std::mutex> lock(procedures_mutex_);

    if (procedures_.find(procedure.procedure_id) != procedures_.end()) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                      "Procedure already registered: " + procedure.procedure_id);
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    procedures_[procedure.procedure_id] = procedure;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Registered test procedure: " + procedure.procedure_id);

    return StatusCode::OK;
}

std::optional<HardwareTestProcedure> HardwareVerificationTestExecutor::getTestProcedure(
    const std::string& procedure_id) const {

    std::lock_guard<std::mutex> lock(procedures_mutex_);

    auto it = procedures_.find(procedure_id);
    if (it != procedures_.end()) {
        return it->second;
    }
    return std::nullopt;
}

HardwareTestCaseResult HardwareVerificationTestExecutor::executeTest(
    const std::string& procedure_id,
    const std::string& test_id,
    TestEnvironment environment,
    const std::string& executed_by) {

    AP_REQUIREMENT_TRACE("VR-FCC-01", "Execute hardware verification test");

    HardwareTestCaseResult result;
    result.test_id = test_id;
    result.overall_status = HardwareTestStatus::IN_PROGRESS;
    result.execution_start = std::chrono::system_clock::now();
    result.executed_by = executed_by;
    result.environment = environment;

    {
        std::lock_guard<std::mutex> lock(procedures_mutex_);
        auto proc_it = procedures_.find(procedure_id);
        if (proc_it != procedures_.end()) {
            result.procedure_id = procedure_id;
            result.test_name = proc_it->second.procedure_name;
            result.procedure_revision = proc_it->second.revision;
            result.category = proc_it->second.category;
            result.dal_level = proc_it->second.minimum_dal;
            result.verified_requirements = proc_it->second.verified_requirements;
        }
    }

    {
        std::lock_guard<std::mutex> lock(executions_mutex_);
        active_tests_[test_id] = result;
        test_steps_[test_id] = std::vector<HardwareTestStepResult>();
    }

    if (test_start_callback_) {
        test_start_callback_(test_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Started test execution: " + test_id);

    return result;
}

HardwareTestSuiteResult HardwareVerificationTestExecutor::executeTestSuite(
    const std::vector<std::string>& procedure_ids,
    const std::string& suite_id,
    const std::string& component_id,
    TestEnvironment environment,
    const std::string& executed_by) {

    AP_REQUIREMENT_TRACE("VR-FCC-01", "Execute hardware verification test suite");

    HardwareTestSuiteResult suite_result;
    suite_result.suite_id = suite_id;
    suite_result.component_id = component_id;
    suite_result.execution_date = std::chrono::system_clock::now();

    auto suite_start = std::chrono::system_clock::now();

    for (const auto& proc_id : procedure_ids) {
        std::string test_id = generateUniqueId("TEST");
        auto test_result = executeTest(proc_id, test_id, environment, executed_by);
        suite_result.test_results.push_back(test_result);
    }

    auto suite_end = std::chrono::system_clock::now();
    suite_result.total_execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        suite_end - suite_start);

    calculateSuiteStatistics(suite_result);

    {
        std::lock_guard<std::mutex> lock(results_mutex_);
        completed_suites_[suite_id] = suite_result;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Completed test suite: " + suite_id);

    return suite_result;
}

StatusCode HardwareVerificationTestExecutor::recordStepResult(
    const std::string& test_id,
    const HardwareTestStepResult& step_result) {

    std::lock_guard<std::mutex> lock(executions_mutex_);

    auto it = test_steps_.find(test_id);
    if (it == test_steps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.push_back(step_result);

    if (step_complete_callback_) {
        step_complete_callback_(test_id, step_result);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded step result for test " + test_id + ": " + step_result.step_id);

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::recordMeasurement(
    const std::string& test_id,
    const std::string& step_id,
    const HardwareTestResultDetail& measurement) {

    std::lock_guard<std::mutex> lock(executions_mutex_);

    auto steps_it = test_steps_.find(test_id);
    if (steps_it == test_steps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (auto& step : steps_it->second) {
        if (step.step_id == step_id) {
            step.measurements.push_back(measurement);

            if (measurement_callback_) {
                measurement_callback_(measurement);
            }

            return StatusCode::OK;
        }
    }

    return StatusCode::ERROR_NOT_FOUND;
}

StatusCode HardwareVerificationTestExecutor::markStepPassed(
    const std::string& test_id,
    const std::string& step_id,
    const std::string& notes) {

    std::lock_guard<std::mutex> lock(executions_mutex_);

    auto steps_it = test_steps_.find(test_id);
    if (steps_it == test_steps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (auto& step : steps_it->second) {
        if (step.step_id == step_id) {
            step.status = HardwareTestStatus::PASSED;
            step.end_time = std::chrono::system_clock::now();
            step.duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                step.end_time - step.start_time);
            if (!notes.empty()) {
                step.observations.push_back(notes);
            }

            if (step_complete_callback_) {
                step_complete_callback_(test_id, step);
            }

            return StatusCode::OK;
        }
    }

    return StatusCode::ERROR_NOT_FOUND;
}

StatusCode HardwareVerificationTestExecutor::markStepFailed(
    const std::string& test_id,
    const std::string& step_id,
    const std::string& failure_reason) {

    std::lock_guard<std::mutex> lock(executions_mutex_);

    auto steps_it = test_steps_.find(test_id);
    if (steps_it == test_steps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (auto& step : steps_it->second) {
        if (step.step_id == step_id) {
            step.status = HardwareTestStatus::FAILED;
            step.end_time = std::chrono::system_clock::now();
            step.duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                step.end_time - step.start_time);
            step.failure_reason = failure_reason;
            step.requires_review = true;

            if (step_complete_callback_) {
                step_complete_callback_(test_id, step);
            }

            return StatusCode::OK;
        }
    }

    return StatusCode::ERROR_NOT_FOUND;
}

HardwareTestCaseResult HardwareVerificationTestExecutor::finalizeTest(
    const std::string& test_id,
    const std::string& witnessed_by) {

    HardwareTestCaseResult result;

    {
        std::lock_guard<std::mutex> lock(executions_mutex_);

        auto test_it = active_tests_.find(test_id);
        if (test_it == active_tests_.end()) {
            result.overall_status = HardwareTestStatus::BLOCKED;
            return result;
        }

        result = test_it->second;
        result.execution_end = std::chrono::system_clock::now();
        result.total_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            result.execution_end - result.execution_start);
        result.witnessed_by = witnessed_by;

        auto steps_it = test_steps_.find(test_id);
        if (steps_it != test_steps_.end()) {
            result.step_results = steps_it->second;
        }

        calculateTestStatistics(result);

        active_tests_.erase(test_it);
        test_steps_.erase(test_id);
    }

    {
        std::lock_guard<std::mutex> lock(results_mutex_);
        completed_tests_[test_id] = result;
    }

    for (const auto& req_id : result.verified_requirements) {
        std::lock_guard<std::mutex> lock(requirements_mutex_);
        requirement_to_tests_[req_id].push_back(test_id);
        test_to_requirements_[test_id].push_back(req_id);
    }

    if (config_.auto_generate_evidence) {
        std::string result_path = config_.output_directory + "/" +
                                  config_.results_subdirectory + "/" +
                                  test_id + "_result.json";
        generateTestResultFile(result, result_path);

        if (config_.generate_html_reports) {
            std::string report_path = config_.output_directory + "/" +
                                      config_.reports_subdirectory + "/" +
                                      test_id + "_report.html";
            generateHTMLReport(result, report_path);
        }
    }

    if (test_complete_callback_) {
        test_complete_callback_(result);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Finalized test: " + test_id + " with status " +
                testStatusToString(result.overall_status));

    return result;
}

StatusCode HardwareVerificationTestExecutor::generateTestResultFile(
    const HardwareTestCaseResult& result,
    const std::string& output_path) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Generate test result file for certification evidence");

    std::string json_content = generateJSONResult(result);
    return writeToFile(json_content, output_path);
}

StatusCode HardwareVerificationTestExecutor::generateSuiteResultFile(
    const HardwareTestSuiteResult& result,
    const std::string& output_path) {

    std::string json_content = generateJSONSuiteResult(result);
    return writeToFile(json_content, output_path);
}

StatusCode HardwareVerificationTestExecutor::generateHTMLReport(
    const HardwareTestCaseResult& result,
    const std::string& output_path) {

    std::string html_content = generateHTMLTestReport(result);
    return writeToFile(html_content, output_path);
}

StatusCode HardwareVerificationTestExecutor::generateSuiteHTMLReport(
    const HardwareTestSuiteResult& result,
    const std::string& output_path) {

    std::string html_content = generateHTMLSuiteReport(result);
    return writeToFile(html_content, output_path);
}

StatusCode HardwareVerificationTestExecutor::attachEvidence(
    const std::string& test_id,
    const std::string& evidence_file,
    const std::string& evidence_type) {

    std::lock_guard<std::mutex> lock(executions_mutex_);

    auto it = active_tests_.find(test_id);
    if (it != active_tests_.end()) {
        it->second.attached_evidence_files.push_back(evidence_file);
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock2(results_mutex_);
    auto completed_it = completed_tests_.find(test_id);
    if (completed_it != completed_tests_.end()) {
        completed_it->second.attached_evidence_files.push_back(evidence_file);
        return StatusCode::OK;
    }

    return StatusCode::ERROR_NOT_FOUND;
}

StatusCode HardwareVerificationTestExecutor::generateEvidencePackage(
    const std::string& test_id,
    const std::string& output_directory) {

    std::lock_guard<std::mutex> lock(results_mutex_);

    auto it = completed_tests_.find(test_id);
    if (it == completed_tests_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    const auto& result = it->second;
    std::string package_dir = output_directory + "/" + test_id + "_evidence";
    createDirectory(package_dir);

    std::string result_path = package_dir + "/" + test_id + "_result.json";
    generateTestResultFile(result, result_path);

    std::string report_path = package_dir + "/" + test_id + "_report.html";
    generateHTMLReport(result, report_path);

    for (const auto& evidence_file : result.attached_evidence_files) {
        if (fs::exists(evidence_file)) {
            std::string dest = package_dir + "/" + fs::path(evidence_file).filename().string();
            copyFile(evidence_file, dest);
        }
    }

    std::ofstream manifest(package_dir + "/manifest.txt");
    manifest << "Test Evidence Package: " << test_id << "\n";
    manifest << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n";
    manifest << "Test Status: " << testStatusToString(result.overall_status) << "\n";
    manifest << "Pass Rate: " << result.pass_rate << "%\n";
    manifest << "\nFiles included:\n";
    manifest << "  " << test_id << "_result.json\n";
    manifest << "  " << test_id << "_report.html\n";
    for (const auto& file : result.attached_evidence_files) {
        manifest << "  " << fs::path(file).filename().string() << "\n";
    }
    manifest.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Generated evidence package for test: " + test_id);

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::generateSuiteEvidencePackage(
    const HardwareTestSuiteResult& result,
    const std::string& output_directory) {

    std::string package_dir = output_directory + "/" + result.suite_id + "_evidence";
    createDirectory(package_dir);

    std::string suite_result_path = package_dir + "/" + result.suite_id + "_result.json";
    generateSuiteResultFile(result, suite_result_path);

    std::string suite_report_path = package_dir + "/" + result.suite_id + "_report.html";
    generateSuiteHTMLReport(result, suite_report_path);

    std::string tests_dir = package_dir + "/test_results";
    createDirectory(tests_dir);

    for (const auto& test_result : result.test_results) {
        std::string test_path = tests_dir + "/" + test_result.test_id + "_result.json";
        generateTestResultFile(test_result, test_path);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Generated evidence package for suite: " + result.suite_id);

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::linkToRequirement(
    const std::string& test_id,
    const std::string& requirement_id) {

    std::lock_guard<std::mutex> lock(requirements_mutex_);
    requirement_to_tests_[requirement_id].push_back(test_id);
    test_to_requirements_[test_id].push_back(requirement_id);

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::generateRequirementsCoverageReport(
    const std::string& suite_id,
    const std::string& output_path) {

    std::lock_guard<std::mutex> lock(results_mutex_);

    auto it = completed_suites_.find(suite_id);
    if (it == completed_suites_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Requirements Coverage Report: " << suite_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>Requirements Coverage Report</h1>\n";
    html << "<h2>Suite: " << suite_id << "</h2>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</div>\n";

    html << "<h2>Coverage Summary</h2>\n";
    html << "<p>Requirements Coverage: " << std::fixed << std::setprecision(1)
         << it->second.requirements_coverage_percent << "%</p>\n";

    html << "<h2>Requirements Status</h2>\n";
    html << "<table>\n<thead><tr><th>Requirement ID</th><th>Status</th></tr></thead>\n<tbody>\n";

    for (const auto& [req_id, verified] : it->second.requirement_status) {
        html << "<tr><td>" << req_id << "</td><td class=\""
             << (verified ? "pass" : "fail") << "\">"
             << (verified ? "VERIFIED" : "NOT VERIFIED") << "</td></tr>\n";
    }

    html << "</tbody></table>\n";
    html << "</body>\n</html>\n";

    return writeToFile(html.str(), output_path);
}

std::optional<HardwareTestCaseResult> HardwareVerificationTestExecutor::getTestResult(
    const std::string& test_id) const {

    std::lock_guard<std::mutex> lock(results_mutex_);

    auto it = completed_tests_.find(test_id);
    if (it != completed_tests_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<HardwareTestSuiteResult> HardwareVerificationTestExecutor::getSuiteResult(
    const std::string& suite_id) const {

    std::lock_guard<std::mutex> lock(results_mutex_);

    auto it = completed_suites_.find(suite_id);
    if (it != completed_suites_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<HardwareTestCaseResult> HardwareVerificationTestExecutor::getTestResultsForComponent(
    const std::string& component_id) const {

    std::vector<HardwareTestCaseResult> results;

    std::lock_guard<std::mutex> lock(results_mutex_);

    for (const auto& [suite_id, suite] : completed_suites_) {
        if (suite.component_id == component_id) {
            for (const auto& test : suite.test_results) {
                results.push_back(test);
            }
        }
    }

    return results;
}

std::vector<std::string> HardwareVerificationTestExecutor::getTestsForRequirement(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(requirements_mutex_);

    auto it = requirement_to_tests_.find(requirement_id);
    if (it != requirement_to_tests_.end()) {
        return it->second;
    }
    return {};
}

void HardwareVerificationTestExecutor::setTestStartCallback(TestStartCallback callback) {
    test_start_callback_ = callback;
}

void HardwareVerificationTestExecutor::setTestCompleteCallback(TestCompleteCallback callback) {
    test_complete_callback_ = callback;
}

void HardwareVerificationTestExecutor::setStepCompleteCallback(StepCompleteCallback callback) {
    step_complete_callback_ = callback;
}

void HardwareVerificationTestExecutor::setMeasurementCallback(MeasurementCallback callback) {
    measurement_callback_ = callback;
}

std::map<std::string, double> HardwareVerificationTestExecutor::getExecutionStatistics() const {
    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(results_mutex_);

    stats["total_tests"] = static_cast<double>(completed_tests_.size());
    stats["total_suites"] = static_cast<double>(completed_suites_.size());

    int passed = 0, failed = 0;
    for (const auto& [id, result] : completed_tests_) {
        if (result.overall_status == HardwareTestStatus::PASSED) {
            passed++;
        } else if (result.overall_status == HardwareTestStatus::FAILED) {
            failed++;
        }
    }

    stats["passed_tests"] = static_cast<double>(passed);
    stats["failed_tests"] = static_cast<double>(failed);

    if (!completed_tests_.empty()) {
        stats["overall_pass_rate"] = (static_cast<double>(passed) / completed_tests_.size()) * 100.0;
    } else {
        stats["overall_pass_rate"] = 0.0;
    }

    return stats;
}

double HardwareVerificationTestExecutor::getComponentPassRate(
    const std::string& component_id) const {

    auto results = getTestResultsForComponent(component_id);
    if (results.empty()) {
        return 0.0;
    }

    int passed = 0;
    for (const auto& result : results) {
        if (result.overall_status == HardwareTestStatus::PASSED) {
            passed++;
        }
    }

    return (static_cast<double>(passed) / results.size()) * 100.0;
}

bool HardwareVerificationTestExecutor::meetsDALRequirements(
    const std::string& component_id,
    HardwareDAL dal) const {

    auto results = getTestResultsForComponent(component_id);
    if (results.empty()) {
        return false;
    }

    for (const auto& result : results) {
        if (!checkDALCompliance(result, dal)) {
            return false;
        }
    }

    return true;
}

std::string HardwareVerificationTestExecutor::generateUniqueId(const std::string& prefix) const {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(10000, 99999);

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << prefix << "_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S")
       << "_" << dis(gen);
    return ss.str();
}

std::string HardwareVerificationTestExecutor::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

std::string HardwareVerificationTestExecutor::formatDuration(
    std::chrono::milliseconds duration) const {

    auto hours = std::chrono::duration_cast<std::chrono::hours>(duration);
    auto minutes = std::chrono::duration_cast<std::chrono::minutes>(duration - hours);
    auto seconds = std::chrono::duration_cast<std::chrono::seconds>(duration - hours - minutes);
    auto ms = duration - hours - minutes - seconds;

    std::stringstream ss;
    if (hours.count() > 0) {
        ss << hours.count() << "h ";
    }
    if (minutes.count() > 0) {
        ss << minutes.count() << "m ";
    }
    ss << seconds.count() << "." << std::setfill('0') << std::setw(3) << ms.count() << "s";
    return ss.str();
}

std::string HardwareVerificationTestExecutor::testStatusToString(HardwareTestStatus status) const {
    switch (status) {
        case HardwareTestStatus::NOT_STARTED: return "NOT_STARTED";
        case HardwareTestStatus::IN_PROGRESS: return "IN_PROGRESS";
        case HardwareTestStatus::PASSED: return "PASSED";
        case HardwareTestStatus::FAILED: return "FAILED";
        case HardwareTestStatus::BLOCKED: return "BLOCKED";
        case HardwareTestStatus::SKIPPED: return "SKIPPED";
        case HardwareTestStatus::INCONCLUSIVE: return "INCONCLUSIVE";
        default: return "UNKNOWN";
    }
}

std::string HardwareVerificationTestExecutor::testCategoryToString(HardwareTestCategory category) const {
    switch (category) {
        case HardwareTestCategory::UNIT_TEST: return "UNIT_TEST";
        case HardwareTestCategory::INTEGRATION_TEST: return "INTEGRATION_TEST";
        case HardwareTestCategory::ENVIRONMENTAL_TEST: return "ENVIRONMENTAL_TEST";
        case HardwareTestCategory::EMI_EMC_TEST: return "EMI_EMC_TEST";
        case HardwareTestCategory::FAULT_INJECTION_TEST: return "FAULT_INJECTION_TEST";
        case HardwareTestCategory::TIMING_ANALYSIS_TEST: return "TIMING_ANALYSIS_TEST";
        case HardwareTestCategory::SIGNAL_INTEGRITY_TEST: return "SIGNAL_INTEGRITY_TEST";
        case HardwareTestCategory::POWER_QUALITY_TEST: return "POWER_QUALITY_TEST";
        case HardwareTestCategory::BIT_TEST: return "BIT_TEST";
        case HardwareTestCategory::REGRESSION_TEST: return "REGRESSION_TEST";
        default: return "UNKNOWN";
    }
}

std::string HardwareVerificationTestExecutor::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "A";
        case HardwareDAL::LEVEL_B: return "B";
        case HardwareDAL::LEVEL_C: return "C";
        case HardwareDAL::LEVEL_D: return "D";
        case HardwareDAL::LEVEL_E: return "E";
        default: return "?";
    }
}

std::string HardwareVerificationTestExecutor::environmentToString(TestEnvironment env) const {
    switch (env) {
        case TestEnvironment::SIMULATION: return "SIMULATION";
        case TestEnvironment::HIL: return "HIL";
        case TestEnvironment::BENCH_TEST: return "BENCH_TEST";
        case TestEnvironment::AIRCRAFT_GROUND: return "AIRCRAFT_GROUND";
        case TestEnvironment::AIRCRAFT_FLIGHT: return "AIRCRAFT_FLIGHT";
        default: return "UNKNOWN";
    }
}

std::string HardwareVerificationTestExecutor::generateJSONResult(
    const HardwareTestCaseResult& result) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"test_id\": \"" << result.test_id << "\",\n";
    json << "  \"test_name\": \"" << result.test_name << "\",\n";
    json << "  \"procedure_id\": \"" << result.procedure_id << "\",\n";
    json << "  \"procedure_revision\": \"" << result.procedure_revision << "\",\n";
    json << "  \"category\": \"" << testCategoryToString(result.category) << "\",\n";
    json << "  \"environment\": \"" << environmentToString(result.environment) << "\",\n";
    json << "  \"dal_level\": \"" << dalToString(result.dal_level) << "\",\n";
    json << "  \"overall_status\": \"" << testStatusToString(result.overall_status) << "\",\n";
    json << "  \"execution_start\": \"" << formatTimestamp(result.execution_start) << "\",\n";
    json << "  \"execution_end\": \"" << formatTimestamp(result.execution_end) << "\",\n";
    json << "  \"total_duration_ms\": " << result.total_duration_ms.count() << ",\n";
    json << "  \"executed_by\": \"" << result.executed_by << "\",\n";
    json << "  \"witnessed_by\": \"" << result.witnessed_by << "\",\n";
    json << "  \"test_station_id\": \"" << result.test_station_id << "\",\n";
    json << "  \"total_steps\": " << result.total_steps << ",\n";
    json << "  \"passed_steps\": " << result.passed_steps << ",\n";
    json << "  \"failed_steps\": " << result.failed_steps << ",\n";
    json << "  \"skipped_steps\": " << result.skipped_steps << ",\n";
    json << "  \"pass_rate\": " << std::fixed << std::setprecision(2) << result.pass_rate << ",\n";

    json << "  \"verified_requirements\": [";
    for (size_t i = 0; i < result.verified_requirements.size(); ++i) {
        json << "\"" << result.verified_requirements[i] << "\"";
        if (i < result.verified_requirements.size() - 1) json << ", ";
    }
    json << "],\n";

    json << "  \"step_results\": [\n";
    for (size_t i = 0; i < result.step_results.size(); ++i) {
        const auto& step = result.step_results[i];
        json << "    {\n";
        json << "      \"step_id\": \"" << step.step_id << "\",\n";
        json << "      \"step_number\": " << step.step_number << ",\n";
        json << "      \"status\": \"" << testStatusToString(step.status) << "\",\n";
        json << "      \"duration_ms\": " << step.duration_ms.count() << ",\n";
        json << "      \"failure_reason\": \"" << step.failure_reason << "\",\n";
        json << "      \"measurements\": [\n";
        for (size_t j = 0; j < step.measurements.size(); ++j) {
            const auto& m = step.measurements[j];
            json << "        {\n";
            json << "          \"name\": \"" << m.measurement_name << "\",\n";
            json << "          \"value\": " << m.measured_value << ",\n";
            json << "          \"unit\": \"" << m.measurement_unit << "\",\n";
            json << "          \"min\": " << m.expected_min << ",\n";
            json << "          \"max\": " << m.expected_max << ",\n";
            json << "          \"within_limits\": " << (m.within_limits ? "true" : "false") << "\n";
            json << "        }";
            if (j < step.measurements.size() - 1) json << ",";
            json << "\n";
        }
        json << "      ]\n";
        json << "    }";
        if (i < result.step_results.size() - 1) json << ",";
        json << "\n";
    }
    json << "  ],\n";

    json << "  \"approved\": " << (result.approved ? "true" : "false") << ",\n";
    json << "  \"approver\": \"" << result.approver << "\",\n";
    json << "  \"approval_date\": \"" << formatTimestamp(result.approval_date) << "\"\n";
    json << "}\n";

    return json.str();
}

std::string HardwareVerificationTestExecutor::generateJSONSuiteResult(
    const HardwareTestSuiteResult& result) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"suite_id\": \"" << result.suite_id << "\",\n";
    json << "  \"suite_name\": \"" << result.suite_name << "\",\n";
    json << "  \"component_id\": \"" << result.component_id << "\",\n";
    json << "  \"component_name\": \"" << result.component_name << "\",\n";
    json << "  \"dal_level\": \"" << dalToString(result.dal_level) << "\",\n";
    json << "  \"execution_date\": \"" << formatTimestamp(result.execution_date) << "\",\n";
    json << "  \"total_execution_time_ms\": " << result.total_execution_time.count() << ",\n";
    json << "  \"total_tests\": " << result.total_tests << ",\n";
    json << "  \"passed_tests\": " << result.passed_tests << ",\n";
    json << "  \"failed_tests\": " << result.failed_tests << ",\n";
    json << "  \"overall_pass_rate\": " << std::fixed << std::setprecision(2)
         << result.overall_pass_rate << ",\n";
    json << "  \"requirements_coverage_percent\": " << result.requirements_coverage_percent << ",\n";
    json << "  \"meets_dal_requirements\": " << (result.meets_dal_requirements ? "true" : "false") << ",\n";

    json << "  \"test_results\": [\n";
    for (size_t i = 0; i < result.test_results.size(); ++i) {
        const auto& test = result.test_results[i];
        json << "    {\n";
        json << "      \"test_id\": \"" << test.test_id << "\",\n";
        json << "      \"test_name\": \"" << test.test_name << "\",\n";
        json << "      \"status\": \"" << testStatusToString(test.overall_status) << "\",\n";
        json << "      \"pass_rate\": " << test.pass_rate << "\n";
        json << "    }";
        if (i < result.test_results.size() - 1) json << ",";
        json << "\n";
    }
    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string HardwareVerificationTestExecutor::generateHTMLTestReport(
    const HardwareTestCaseResult& result) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Hardware Test Report: " << result.test_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".summary { background-color: #ecf0f1; padding: 15px; margin: 20px 0; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 10px; background-color: #f8f9fa; border-radius: 3px; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".step-pass { background-color: #d4edda; }\n";
    html << ".step-fail { background-color: #f8d7da; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>DO-254 Hardware Verification Test Report</h1>\n";
    html << "<h2>" << result.test_name << "</h2>\n";
    html << "<p>Test ID: " << result.test_id << "</p>\n";
    html << "</div>\n";

    html << "<div class=\"summary\">\n";
    html << "<h2>Test Summary</h2>\n";
    html << "<div class=\"metric\"><strong>Status:</strong> <span class=\""
         << (result.overall_status == HardwareTestStatus::PASSED ? "pass" : "fail") << "\">"
         << testStatusToString(result.overall_status) << "</span></div>\n";
    html << "<div class=\"metric\"><strong>Pass Rate:</strong> "
         << std::fixed << std::setprecision(1) << result.pass_rate << "%</div>\n";
    html << "<div class=\"metric\"><strong>Duration:</strong> "
         << formatDuration(result.total_duration_ms) << "</div>\n";
    html << "<div class=\"metric\"><strong>DAL Level:</strong> "
         << dalToString(result.dal_level) << "</div>\n";
    html << "<div class=\"metric\"><strong>Environment:</strong> "
         << environmentToString(result.environment) << "</div>\n";
    html << "</div>\n";

    html << "<h2>Test Execution Details</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Field</th><th>Value</th></tr>\n";
    html << "<tr><td>Procedure ID</td><td>" << result.procedure_id << "</td></tr>\n";
    html << "<tr><td>Procedure Revision</td><td>" << result.procedure_revision << "</td></tr>\n";
    html << "<tr><td>Start Time</td><td>" << formatTimestamp(result.execution_start) << "</td></tr>\n";
    html << "<tr><td>End Time</td><td>" << formatTimestamp(result.execution_end) << "</td></tr>\n";
    html << "<tr><td>Executed By</td><td>" << result.executed_by << "</td></tr>\n";
    html << "<tr><td>Witnessed By</td><td>" << result.witnessed_by << "</td></tr>\n";
    html << "<tr><td>Test Station</td><td>" << result.test_station_id << "</td></tr>\n";
    html << "</table>\n";

    html << "<h2>Step Results</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Step</th><th>Description</th><th>Status</th><th>Duration</th><th>Notes</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& step : result.step_results) {
        std::string row_class = (step.status == HardwareTestStatus::PASSED) ? "step-pass" : "step-fail";
        html << "<tr class=\"" << row_class << "\">\n";
        html << "<td>" << step.step_number << "</td>\n";
        html << "<td>" << step.step_description << "</td>\n";
        html << "<td class=\"" << (step.status == HardwareTestStatus::PASSED ? "pass" : "fail") << "\">"
             << testStatusToString(step.status) << "</td>\n";
        html << "<td>" << step.duration_ms.count() << " ms</td>\n";
        html << "<td>" << (step.failure_reason.empty() ? "" : step.failure_reason) << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";

    html << "<h2>Verified Requirements</h2>\n";
    html << "<ul>\n";
    for (const auto& req : result.verified_requirements) {
        html << "<li>" << req << "</li>\n";
    }
    html << "</ul>\n";

    html << "<div class=\"summary\">\n";
    html << "<h2>Approval</h2>\n";
    if (result.approved) {
        html << "<p><strong>Approved By:</strong> " << result.approver << "</p>\n";
        html << "<p><strong>Approval Date:</strong> " << formatTimestamp(result.approval_date) << "</p>\n";
    } else {
        html << "<p><em>Pending approval</em></p>\n";
    }
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "<p>DO-254 Hardware Verification Evidence</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string HardwareVerificationTestExecutor::generateHTMLSuiteReport(
    const HardwareTestSuiteResult& result) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Hardware Test Suite Report: " << result.suite_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".summary { background-color: #ecf0f1; padding: 15px; margin: 20px 0; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; text-align: center; }\n";
    html << ".metric-value { font-size: 24px; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>DO-254 Hardware Test Suite Report</h1>\n";
    html << "<h2>" << result.suite_name << "</h2>\n";
    html << "<p>Component: " << result.component_name << " (" << result.component_id << ")</p>\n";
    html << "</div>\n";

    html << "<div class=\"summary\">\n";
    html << "<h2>Suite Summary</h2>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">" << result.total_tests
         << "</div>Total Tests</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value pass\">" << result.passed_tests
         << "</div>Passed</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value fail\">" << result.failed_tests
         << "</div>Failed</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">"
         << std::fixed << std::setprecision(1) << result.overall_pass_rate
         << "%</div>Pass Rate</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">"
         << result.requirements_coverage_percent << "%</div>Requirements Coverage</div>\n";
    html << "</div>\n";

    html << "<h2>Test Results</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Test ID</th><th>Test Name</th><th>Status</th><th>Pass Rate</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& test : result.test_results) {
        html << "<tr>\n";
        html << "<td>" << test.test_id << "</td>\n";
        html << "<td>" << test.test_name << "</td>\n";
        html << "<td class=\"" << (test.overall_status == HardwareTestStatus::PASSED ? "pass" : "fail") << "\">"
             << testStatusToString(test.overall_status) << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << test.pass_rate << "%</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";

    html << "<h2>DAL Compliance Status</h2>\n";
    html << "<p><strong>Required DAL Level:</strong> " << dalToString(result.dal_level) << "</p>\n";
    html << "<p><strong>Meets DAL Requirements:</strong> <span class=\""
         << (result.meets_dal_requirements ? "pass" : "fail") << "\">"
         << (result.meets_dal_requirements ? "YES" : "NO") << "</span></p>\n";

    if (!result.certification_findings.empty()) {
        html << "<h3>Certification Findings</h3>\n<ul>\n";
        for (const auto& finding : result.certification_findings) {
            html << "<li>" << finding << "</li>\n";
        }
        html << "</ul>\n";
    }

    html << "<footer>\n";
    html << "<p>Execution Date: " << formatTimestamp(result.execution_date) << "</p>\n";
    html << "<p>Total Execution Time: " << formatDuration(result.total_execution_time) << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

void HardwareVerificationTestExecutor::calculateTestStatistics(HardwareTestCaseResult& result) {
    result.total_steps = static_cast<int>(result.step_results.size());
    result.passed_steps = 0;
    result.failed_steps = 0;
    result.skipped_steps = 0;

    for (const auto& step : result.step_results) {
        switch (step.status) {
            case HardwareTestStatus::PASSED:
                result.passed_steps++;
                break;
            case HardwareTestStatus::FAILED:
                result.failed_steps++;
                break;
            case HardwareTestStatus::SKIPPED:
                result.skipped_steps++;
                break;
            default:
                break;
        }
    }

    if (result.total_steps > 0) {
        result.pass_rate = (static_cast<double>(result.passed_steps) / result.total_steps) * 100.0;
    } else {
        result.pass_rate = 0.0;
    }

    if (result.failed_steps > 0) {
        result.overall_status = HardwareTestStatus::FAILED;
    } else if (result.passed_steps == result.total_steps && result.total_steps > 0) {
        result.overall_status = HardwareTestStatus::PASSED;
    } else if (result.total_steps == 0) {
        result.overall_status = HardwareTestStatus::SKIPPED;
    } else {
        result.overall_status = HardwareTestStatus::INCONCLUSIVE;
    }
}

void HardwareVerificationTestExecutor::calculateSuiteStatistics(HardwareTestSuiteResult& result) {
    result.total_tests = static_cast<int>(result.test_results.size());
    result.passed_tests = 0;
    result.failed_tests = 0;
    result.blocked_tests = 0;
    result.skipped_tests = 0;

    for (const auto& test : result.test_results) {
        switch (test.overall_status) {
            case HardwareTestStatus::PASSED:
                result.passed_tests++;
                break;
            case HardwareTestStatus::FAILED:
                result.failed_tests++;
                break;
            case HardwareTestStatus::BLOCKED:
                result.blocked_tests++;
                break;
            case HardwareTestStatus::SKIPPED:
                result.skipped_tests++;
                break;
            default:
                break;
        }

        for (const auto& req : test.verified_requirements) {
            if (test.overall_status == HardwareTestStatus::PASSED) {
                result.requirement_status[req] = true;
            } else if (result.requirement_status.find(req) == result.requirement_status.end()) {
                result.requirement_status[req] = false;
            }
        }
    }

    if (result.total_tests > 0) {
        result.overall_pass_rate = (static_cast<double>(result.passed_tests) / result.total_tests) * 100.0;
    } else {
        result.overall_pass_rate = 0.0;
    }

    int verified_requirements = 0;
    for (const auto& [req, verified] : result.requirement_status) {
        if (verified) {
            verified_requirements++;
        } else {
            result.untested_requirements.push_back(req);
        }
    }

    if (!result.requirement_status.empty()) {
        result.requirements_coverage_percent =
            (static_cast<double>(verified_requirements) / result.requirement_status.size()) * 100.0;
    }

    result.meets_dal_requirements = (result.failed_tests == 0) &&
                                    (result.requirements_coverage_percent >= 100.0);
}

bool HardwareVerificationTestExecutor::checkDALCompliance(
    const HardwareTestCaseResult& result,
    HardwareDAL dal) const {

    if (result.overall_status != HardwareTestStatus::PASSED) {
        return false;
    }

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (result.pass_rate < 100.0) {
            return false;
        }
        if (result.verified_requirements.empty()) {
            return false;
        }
    }

    return true;
}

StatusCode HardwareVerificationTestExecutor::writeToFile(
    const std::string& content,
    const std::string& path) const {

    std::ofstream file(path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to open file for writing: " + path);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    file << content;
    file.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Written file: " + path);

    return StatusCode::OK;
}

StatusCode HardwareVerificationTestExecutor::createDirectory(const std::string& path) const {
    try {
        fs::create_directories(path);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to create directory: " + path + " - " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode HardwareVerificationTestExecutor::copyFile(
    const std::string& source,
    const std::string& dest) const {

    try {
        fs::copy_file(source, dest, fs::copy_options::overwrite_existing);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to copy file: " + source + " - " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

std::unique_ptr<HardwareVerificationTestExecutor>
HardwareVerificationTestExecutorFactory::createDALAExecutor(const std::string& output_directory) {

    auto executor = std::make_unique<HardwareVerificationTestExecutor>();

    HardwareTestExecutorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_compliance = true;
    config.require_witness_signature = true;
    config.auto_generate_evidence = true;
    config.generate_html_reports = true;
    config.generate_json_results = true;

    executor->initialize(config);
    return executor;
}

std::unique_ptr<HardwareVerificationTestExecutor>
HardwareVerificationTestExecutorFactory::createDALBExecutor(const std::string& output_directory) {

    auto executor = std::make_unique<HardwareVerificationTestExecutor>();

    HardwareTestExecutorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_compliance = true;
    config.require_witness_signature = false;
    config.auto_generate_evidence = true;
    config.generate_html_reports = true;
    config.generate_json_results = true;

    executor->initialize(config);
    return executor;
}

HardwareTestProcedure HardwareVerificationTestExecutorFactory::createARINC429TestProcedure(
    const std::string& board_id,
    int channel_count) {

    HardwareTestProcedure procedure;
    procedure.procedure_id = "PROC-ARINC429-" + board_id;
    procedure.procedure_name = "ARINC 429 Interface Verification";
    procedure.revision = "1.0";
    procedure.category = HardwareTestCategory::INTEGRATION_TEST;
    procedure.minimum_dal = HardwareDAL::LEVEL_A;
    procedure.required_environment = TestEnvironment::HIL;
    procedure.effective_date = std::chrono::system_clock::now();
    procedure.approved = true;

    procedure.verified_requirements = {
        "IR-FCC-01", "IR-SIF-01", "IR-SIF-02"
    };

    procedure.required_equipment = {
        "ARINC 429 Bus Analyzer",
        "Signal Generator",
        "Oscilloscope"
    };

    procedure.safety_precautions = {
        "Ensure all test equipment is properly grounded",
        "Do not exceed maximum bus voltage levels"
    };

    HardwareTestProcedure::ProcedureStep step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.action = "Initialize ARINC 429 interface and verify power on self test";
    step1.expected_result = "POST completes successfully with no errors";
    step1.acceptance_criteria = {"POST status register shows 0x00", "No error flags set"};
    step1.is_mandatory = true;
    step1.estimated_duration = std::chrono::seconds(30);
    procedure.steps.push_back(step1);

    HardwareTestProcedure::ProcedureStep step2;
    step2.step_id = "STEP-002";
    step2.step_number = 2;
    step2.action = "Transmit test pattern on all channels";
    step2.expected_result = "Test patterns transmitted correctly on all " +
                           std::to_string(channel_count) + " channels";
    step2.acceptance_criteria = {"No parity errors", "Correct timing", "Valid word format"};
    step2.is_mandatory = true;
    step2.estimated_duration = std::chrono::seconds(60);
    procedure.steps.push_back(step2);

    HardwareTestProcedure::ProcedureStep step3;
    step3.step_id = "STEP-003";
    step3.step_number = 3;
    step3.action = "Receive test pattern on all channels";
    step3.expected_result = "Test patterns received correctly on all channels";
    step3.acceptance_criteria = {"Data matches transmitted pattern", "No receive errors"};
    step3.is_mandatory = true;
    step3.estimated_duration = std::chrono::seconds(60);
    procedure.steps.push_back(step3);

    return procedure;
}

HardwareTestProcedure HardwareVerificationTestExecutorFactory::createSensorInterfaceTestProcedure(
    const std::string& board_id,
    const std::string& sensor_type) {

    HardwareTestProcedure procedure;
    procedure.procedure_id = "PROC-SENSOR-" + board_id + "-" + sensor_type;
    procedure.procedure_name = sensor_type + " Sensor Interface Verification";
    procedure.revision = "1.0";
    procedure.category = HardwareTestCategory::INTEGRATION_TEST;
    procedure.minimum_dal = HardwareDAL::LEVEL_A;
    procedure.required_environment = TestEnvironment::HIL;
    procedure.effective_date = std::chrono::system_clock::now();
    procedure.approved = true;

    procedure.verified_requirements = {
        "FR-SIF-01", "FR-SIF-02", "FR-SIF-03", "PR-SIF-01", "SR-SIF-03"
    };

    HardwareTestProcedure::ProcedureStep step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.action = "Verify sensor interface initialization";
    step1.expected_result = "Sensor interface initializes within specified time";
    step1.acceptance_criteria = {"Initialization time < 5 seconds", "No error conditions"};
    step1.is_mandatory = true;
    procedure.steps.push_back(step1);

    HardwareTestProcedure::ProcedureStep step2;
    step2.step_id = "STEP-002";
    step2.step_number = 2;
    step2.action = "Verify sensor data acquisition rate";
    step2.expected_result = "Data acquisition rate meets PR-SIF-01 requirement";
    step2.acceptance_criteria = {"Update rate >= 40 Hz", "Consistent timing"};
    step2.is_mandatory = true;
    procedure.steps.push_back(step2);

    HardwareTestProcedure::ProcedureStep step3;
    step3.step_id = "STEP-003";
    step3.step_number = 3;
    step3.action = "Verify sensor data accuracy";
    step3.expected_result = "Sensor data within specified accuracy";
    step3.acceptance_criteria = {"Error within tolerance", "No systematic bias"};
    step3.is_mandatory = true;
    procedure.steps.push_back(step3);

    return procedure;
}

HardwareTestProcedure HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
    const std::string& board_id) {

    HardwareTestProcedure procedure;
    procedure.procedure_id = "PROC-POST-" + board_id;
    procedure.procedure_name = "Power On Self Test Verification";
    procedure.revision = "1.0";
    procedure.category = HardwareTestCategory::BIT_TEST;
    procedure.minimum_dal = HardwareDAL::LEVEL_A;
    procedure.required_environment = TestEnvironment::BENCH_TEST;
    procedure.effective_date = std::chrono::system_clock::now();
    procedure.approved = true;

    procedure.verified_requirements = {
        "SR-SIF-04", "DR-FCC-06"
    };

    HardwareTestProcedure::ProcedureStep step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.action = "Power on hardware and initiate POST";
    step1.expected_result = "POST executes automatically on power on";
    step1.acceptance_criteria = {"POST starts within 100ms of power on"};
    step1.is_mandatory = true;
    procedure.steps.push_back(step1);

    HardwareTestProcedure::ProcedureStep step2;
    step2.step_id = "STEP-002";
    step2.step_number = 2;
    step2.action = "Verify memory test execution";
    step2.expected_result = "Memory test passes with no errors";
    step2.acceptance_criteria = {"No ECC errors", "All memory regions tested"};
    step2.is_mandatory = true;
    procedure.steps.push_back(step2);

    HardwareTestProcedure::ProcedureStep step3;
    step3.step_id = "STEP-003";
    step3.step_number = 3;
    step3.action = "Verify interface test execution";
    step3.expected_result = "All interface tests pass";
    step3.acceptance_criteria = {"ARINC 429 loopback passes", "CAN loopback passes"};
    step3.is_mandatory = true;
    procedure.steps.push_back(step3);

    HardwareTestProcedure::ProcedureStep step4;
    step4.step_id = "STEP-004";
    step4.step_number = 4;
    step4.action = "Verify POST completion time";
    step4.expected_result = "POST completes within 30 seconds";
    step4.acceptance_criteria = {"Total POST time <= 30 seconds"};
    step4.is_mandatory = true;
    procedure.steps.push_back(step4);

    return procedure;
}

HardwareTestProcedure HardwareVerificationTestExecutorFactory::createSignalIntegrityProcedure(
    const std::string& board_id) {

    HardwareTestProcedure procedure;
    procedure.procedure_id = "PROC-SI-" + board_id;
    procedure.procedure_name = "Signal Integrity Verification";
    procedure.revision = "1.0";
    procedure.category = HardwareTestCategory::SIGNAL_INTEGRITY_TEST;
    procedure.minimum_dal = HardwareDAL::LEVEL_A;
    procedure.required_environment = TestEnvironment::BENCH_TEST;
    procedure.effective_date = std::chrono::system_clock::now();
    procedure.approved = true;

    procedure.verified_requirements = {
        "CR-HW-03"
    };

    procedure.required_equipment = {
        "High bandwidth oscilloscope (>1 GHz)",
        "TDR analyzer",
        "Signal generator"
    };

    HardwareTestProcedure::ProcedureStep step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.action = "Measure signal rise/fall times";
    step1.expected_result = "Rise/fall times within specification";
    step1.acceptance_criteria = {"Rise time < 10ns", "Fall time < 10ns"};
    step1.is_mandatory = true;
    procedure.steps.push_back(step1);

    HardwareTestProcedure::ProcedureStep step2;
    step2.step_id = "STEP-002";
    step2.step_number = 2;
    step2.action = "Verify signal integrity at receiver";
    step2.expected_result = "Signal meets eye diagram requirements";
    step2.acceptance_criteria = {"Eye opening > 70%", "Jitter < 10% UI"};
    step2.is_mandatory = true;
    procedure.steps.push_back(step2);

    HardwareTestProcedure::ProcedureStep step3;
    step3.step_id = "STEP-003";
    step3.step_number = 3;
    step3.action = "Measure impedance";
    step3.expected_result = "Impedance within specification";
    step3.acceptance_criteria = {"Single ended: 50 ohm +/- 10%", "Differential: 100 ohm +/- 10%"};
    step3.is_mandatory = true;
    procedure.steps.push_back(step3);

    return procedure;
}

} // namespace verification
} // namespace hardware
} // namespace ap
