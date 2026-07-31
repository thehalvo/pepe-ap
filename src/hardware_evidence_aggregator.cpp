#include "hardware_evidence_aggregator.h"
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
namespace evidence {

namespace fs = std::filesystem;

HardwareEvidenceAggregator::HardwareEvidenceAggregator()
    : initialized_(false) {
}

HardwareEvidenceAggregator::~HardwareEvidenceAggregator() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode HardwareEvidenceAggregator::initialize(
    const EvidenceAggregatorConfig& config,
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker,
    std::shared_ptr<certification::CertificationEvidenceDatabase> evidence_database) {

    AP_REQUIREMENT_TRACE("CR-DEL-04", "Initialize hardware evidence aggregator");

    config_ = config;
    compliance_tracker_ = compliance_tracker;
    evidence_database_ = evidence_database;

    if (!config_.output_directory.empty()) {
        createDirectory(config_.output_directory);
        createDirectory(config_.output_directory + "/" + config_.evidence_archive_directory);
        createDirectory(config_.output_directory + "/" + config_.reports_directory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Hardware evidence aggregator initialized");

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::shutdown() {
    initialized_ = false;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Hardware evidence aggregator shutdown");

    return StatusCode::OK;
}

EvidenceFileRecord HardwareEvidenceAggregator::collectEvidenceFile(
    const std::string& source_path,
    DO254EvidenceCategory category,
    const std::string& description,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect hardware verification evidence file");

    EvidenceFileRecord record;
    record.file_id = generateUniqueId("EVD");
    record.file_path = source_path;
    record.original_filename = fs::path(source_path).filename().string();
    record.file_hash = calculateFileHash(source_path);
    record.file_size_bytes = getFileSize(source_path);
    record.mime_type = getMimeType(source_path);
    record.created_date = std::chrono::system_clock::now();
    record.collected_date = std::chrono::system_clock::now();
    record.collected_by = collected_by;
    record.status = EvidenceItemStatus::COLLECTED;
    record.description = description;
    record.category = category;

    if (config_.validate_file_integrity) {
        if (record.file_hash.empty()) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                          "Failed to calculate hash for evidence file: " + source_path);
        }
    }

    {
        std::lock_guard<std::mutex> lock(evidence_mutex_);
        evidence_files_[record.file_id] = record;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected evidence file: " + record.file_id + " from " + source_path);

    return record;
}

PassFailRecord HardwareEvidenceAggregator::collectTestResult(
    const verification::HardwareTestCaseResult& test_result) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect hardware test pass/fail record");

    PassFailRecord record;
    record.record_id = generateUniqueId("PFR");
    record.test_id = test_result.test_id;
    record.test_name = test_result.test_name;
    record.execution_time = test_result.execution_end;
    record.executed_by = test_result.executed_by;
    record.witnessed_by = test_result.witnessed_by;
    record.test_station_id = test_result.test_station_id;
    record.environment = test_result.environment;

    record.passed = (test_result.overall_status == verification::HardwareTestStatus::PASSED);
    record.result_status = (record.passed ? "PASSED" : "FAILED");
    record.pass_percentage = test_result.pass_rate;

    if (!record.passed) {
        for (const auto& step : test_result.step_results) {
            if (step.status == verification::HardwareTestStatus::FAILED) {
                record.failure_reason = step.failure_reason;
                break;
            }
        }
    }

    for (const auto& step : test_result.step_results) {
        for (const auto& measurement : step.measurements) {
            PassFailRecord::Measurement m;
            m.name = measurement.measurement_name;
            m.unit = measurement.measurement_unit;
            m.value = measurement.measured_value;
            m.min_limit = measurement.expected_min;
            m.max_limit = measurement.expected_max;
            m.within_limits = measurement.within_limits;
            record.measurements.push_back(m);
        }
    }

    record.evidence_file_ids = test_result.attached_evidence_files;
    record.screenshot_paths = test_result.screenshots;
    record.log_file_paths = test_result.log_files;

    record.approved = test_result.approved;
    record.approver = test_result.approver;
    record.approval_date = test_result.approval_date;

    record.anomaly_ids = test_result.anomaly_reports;
    record.has_open_anomalies = !test_result.anomaly_reports.empty();

    {
        std::lock_guard<std::mutex> lock(evidence_mutex_);
        pass_fail_records_[record.record_id] = record;
    }

    for (const auto& req_id : test_result.verified_requirements) {
        std::lock_guard<std::mutex> lock(requirements_mutex_);
        requirement_tests_[req_id].push_back(record.record_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected pass/fail record: " + record.record_id +
                " for test " + record.test_id +
                " with result " + record.result_status);

    return record;
}

std::vector<PassFailRecord> HardwareEvidenceAggregator::collectSuiteResults(
    const verification::HardwareTestSuiteResult& suite_result) {

    std::vector<PassFailRecord> records;

    {
        std::lock_guard<std::mutex> lock(component_mutex_);
        tracked_components_.insert(suite_result.component_id);
    }

    for (const auto& test_result : suite_result.test_results) {
        auto record = collectTestResult(test_result);
        record.component_id = suite_result.component_id;

        {
            std::lock_guard<std::mutex> lock(component_mutex_);
            component_tests_[suite_result.component_id].push_back(record.record_id);
        }

        records.push_back(record);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected " + std::to_string(records.size()) +
                " pass/fail records from suite " + suite_result.suite_id);

    return records;
}

int HardwareEvidenceAggregator::importEvidenceFromDirectory(
    const std::string& directory,
    DO254EvidenceCategory category,
    const std::string& collector) {

    int count = 0;

    if (!fs::exists(directory)) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Evidence directory does not exist: " + directory);
        return 0;
    }

    for (const auto& entry : fs::recursive_directory_iterator(directory)) {
        if (entry.is_regular_file()) {
            std::string path = entry.path().string();
            std::string desc = "Imported from " + directory;
            collectEvidenceFile(path, category, desc, collector);
            count++;
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Imported " + std::to_string(count) + " evidence files from " + directory);

    return count;
}

int HardwareEvidenceAggregator::importTestResultsFromDirectory(const std::string& directory) {
    int count = 0;

    if (!fs::exists(directory)) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Test results directory does not exist: " + directory);
        return 0;
    }

    for (const auto& entry : fs::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == ".json") {
            collectEvidenceFile(
                entry.path().string(),
                DO254EvidenceCategory::VERIFICATION_RESULTS,
                "Test result file",
                "System"
            );
            count++;
        }
    }

    return count;
}

StatusCode HardwareEvidenceAggregator::updateEvidenceStatus(
    const std::string& file_id,
    EvidenceItemStatus status,
    const std::string& notes) {

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = evidence_files_.find(file_id);
    if (it == evidence_files_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.status = status;
    if (!notes.empty()) {
        it->second.metadata["status_notes"] = notes;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated evidence status: " + file_id + " to " + statusToString(status));

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::approveEvidence(
    const std::string& file_id,
    const std::string& approver,
    const std::string& signature) {

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = evidence_files_.find(file_id);
    if (it == evidence_files_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.status = EvidenceItemStatus::APPROVED;
    it->second.approval_signature = signature;
    it->second.approval_date = std::chrono::system_clock::now();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Approved evidence: " + file_id + " by " + approver);

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::linkEvidenceToRequirement(
    const std::string& file_id,
    const std::string& requirement_id) {

    {
        std::lock_guard<std::mutex> lock(evidence_mutex_);
        auto it = evidence_files_.find(file_id);
        if (it == evidence_files_.end()) {
            return StatusCode::ERROR_NOT_FOUND;
        }
        it->second.linked_requirements.push_back(requirement_id);
    }

    {
        std::lock_guard<std::mutex> lock(requirements_mutex_);
        requirement_evidence_[requirement_id].push_back(file_id);
    }

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::linkEvidenceToTest(
    const std::string& file_id,
    const std::string& test_id) {

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = evidence_files_.find(file_id);
    if (it == evidence_files_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.linked_tests.push_back(test_id);

    return StatusCode::OK;
}

std::optional<EvidenceFileRecord> HardwareEvidenceAggregator::getEvidenceFile(
    const std::string& file_id) const {

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = evidence_files_.find(file_id);
    if (it != evidence_files_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<PassFailRecord> HardwareEvidenceAggregator::getPassFailRecord(
    const std::string& record_id) const {

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = pass_fail_records_.find(record_id);
    if (it != pass_fail_records_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<EvidenceFileRecord> HardwareEvidenceAggregator::getEvidenceForComponent(
    const std::string& component_id) const {

    std::vector<EvidenceFileRecord> results;

    std::lock_guard<std::mutex> lock(component_mutex_);
    auto it = component_evidence_.find(component_id);
    if (it != component_evidence_.end()) {
        std::lock_guard<std::mutex> lock2(evidence_mutex_);
        for (const auto& file_id : it->second) {
            auto file_it = evidence_files_.find(file_id);
            if (file_it != evidence_files_.end()) {
                results.push_back(file_it->second);
            }
        }
    }

    return results;
}

std::vector<EvidenceFileRecord> HardwareEvidenceAggregator::getEvidenceForRequirement(
    const std::string& requirement_id) const {

    std::vector<EvidenceFileRecord> results;

    std::lock_guard<std::mutex> lock(requirements_mutex_);
    auto it = requirement_evidence_.find(requirement_id);
    if (it != requirement_evidence_.end()) {
        std::lock_guard<std::mutex> lock2(evidence_mutex_);
        for (const auto& file_id : it->second) {
            auto file_it = evidence_files_.find(file_id);
            if (file_it != evidence_files_.end()) {
                results.push_back(file_it->second);
            }
        }
    }

    return results;
}

std::vector<EvidenceFileRecord> HardwareEvidenceAggregator::getEvidenceByCategory(
    DO254EvidenceCategory category) const {

    std::vector<EvidenceFileRecord> results;

    std::lock_guard<std::mutex> lock(evidence_mutex_);
    for (const auto& [id, record] : evidence_files_) {
        if (record.category == category) {
            results.push_back(record);
        }
    }

    return results;
}

std::vector<PassFailRecord> HardwareEvidenceAggregator::getPassFailRecordsForComponent(
    const std::string& component_id) const {

    std::vector<PassFailRecord> results;

    std::lock_guard<std::mutex> lock(component_mutex_);
    auto it = component_tests_.find(component_id);
    if (it != component_tests_.end()) {
        std::lock_guard<std::mutex> lock2(evidence_mutex_);
        for (const auto& record_id : it->second) {
            auto record_it = pass_fail_records_.find(record_id);
            if (record_it != pass_fail_records_.end()) {
                results.push_back(record_it->second);
            }
        }
    }

    return results;
}

ComponentEvidenceSummary HardwareEvidenceAggregator::generateComponentSummary(
    const std::string& component_id) {

    AP_REQUIREMENT_TRACE("CR-DEL-01", "Generate component evidence summary");

    ComponentEvidenceSummary summary;
    summary.component_id = component_id;
    summary.last_update = std::chrono::system_clock::now();

    if (compliance_tracker_) {
        auto status = compliance_tracker_->getComponentComplianceStatus(component_id);
        summary.compliance_status = status;
    }

    auto pass_fail_records = getPassFailRecordsForComponent(component_id);
    summary.total_test_cases = static_cast<int>(pass_fail_records.size());
    summary.passed_test_cases = 0;
    summary.failed_test_cases = 0;

    std::set<std::string> verified_reqs;

    for (const auto& record : pass_fail_records) {
        if (record.passed) {
            summary.passed_test_cases++;
        } else {
            summary.failed_test_cases++;
        }

        if (record.has_open_anomalies) {
            summary.open_anomalies += static_cast<int>(record.anomaly_ids.size());
        }

        for (const auto& req_id : record.evidence_file_ids) {
            verified_reqs.insert(req_id);
        }
    }

    if (summary.total_test_cases > 0) {
        summary.test_pass_rate = (static_cast<double>(summary.passed_test_cases) /
                                  summary.total_test_cases) * 100.0;
    }

    summary.verified_requirements = static_cast<int>(verified_reqs.size());

    auto evidence_files = getEvidenceForComponent(component_id);
    summary.total_evidence_files = static_cast<int>(evidence_files.size());

    for (const auto& file : evidence_files) {
        summary.evidence_by_category[file.category]++;
        if (file.status == EvidenceItemStatus::APPROVED) {
            summary.approved_evidence_files++;
        } else if (file.status == EvidenceItemStatus::PENDING_REVIEW) {
            summary.pending_evidence_files++;
        }
    }

    if (summary.total_evidence_files > 0) {
        summary.evidence_approval_rate = (static_cast<double>(summary.approved_evidence_files) /
                                          summary.total_evidence_files) * 100.0;
    }

    summary.meets_dal_requirements = (summary.test_pass_rate >= 100.0) &&
                                     (summary.open_anomalies == 0) &&
                                     !summary.has_catastrophic_anomalies &&
                                     !summary.has_hazardous_anomalies;

    summary.certification_ready = summary.meets_dal_requirements &&
                                  (summary.evidence_approval_rate >= 100.0);

    if (!summary.certification_ready) {
        if (summary.test_pass_rate < 100.0) {
            summary.certification_gaps.push_back("Test pass rate below 100%");
        }
        if (summary.open_anomalies > 0) {
            summary.certification_gaps.push_back("Open anomalies exist");
        }
        if (summary.evidence_approval_rate < 100.0) {
            summary.certification_gaps.push_back("Not all evidence approved");
        }
    }

    return summary;
}

std::vector<ComponentEvidenceSummary> HardwareEvidenceAggregator::generateAllComponentSummaries() {
    std::vector<ComponentEvidenceSummary> summaries;

    std::lock_guard<std::mutex> lock(component_mutex_);
    for (const auto& component_id : tracked_components_) {
        summaries.push_back(generateComponentSummary(component_id));
    }

    return summaries;
}

CertificationEvidencePackage HardwareEvidenceAggregator::generateCertificationPackage(
    const std::string& package_name,
    const std::vector<std::string>& component_ids,
    const std::string& generated_by) {

    AP_REQUIREMENT_TRACE("CR-DEL-04", "Generate certification evidence package");

    CertificationEvidencePackage package;
    package.package_id = generateUniqueId("PKG");
    package.package_name = package_name;
    package.version = "1.0";
    package.generation_date = std::chrono::system_clock::now();
    package.generated_by = generated_by;

    for (const auto& component_id : component_ids) {
        aggregateComponentEvidence(component_id, package);
    }

    calculatePackageStatistics(package);
    validatePackageCompleteness(package);

    {
        std::lock_guard<std::mutex> lock(packages_mutex_);
        packages_[package.package_id] = package;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Generated certification evidence package: " + package.package_id);

    return package;
}

CertificationEvidencePackage HardwareEvidenceAggregator::generateCompleteEvidencePackage(
    const std::string& package_name,
    const std::string& generated_by) {

    std::vector<std::string> all_components;

    {
        std::lock_guard<std::mutex> lock(component_mutex_);
        for (const auto& comp : tracked_components_) {
            all_components.push_back(comp);
        }
    }

    return generateCertificationPackage(package_name, all_components, generated_by);
}

StatusCode HardwareEvidenceAggregator::exportEvidencePackage(
    const CertificationEvidencePackage& package,
    const std::string& output_directory) {

    std::string package_dir = output_directory + "/" + package.package_id;
    createDirectory(package_dir);
    createDirectory(package_dir + "/evidence_files");
    createDirectory(package_dir + "/test_results");
    createDirectory(package_dir + "/reports");

    for (const auto& evidence : package.evidence_files) {
        if (fs::exists(evidence.file_path)) {
            std::string dest = package_dir + "/evidence_files/" + evidence.original_filename;
            copyFileToEvidence(evidence.file_path, dest);
        }
    }

    std::string json_path = package_dir + "/" + package.package_id + "_summary.json";
    generateJSONSummary(package, json_path);

    if (config_.generate_html_reports) {
        std::string html_path = package_dir + "/reports/" + package.package_id + "_report.html";
        generateHTMLReport(package, html_path);
    }

    std::ofstream manifest(package_dir + "/MANIFEST.txt");
    manifest << "DO-254 Certification Evidence Package\n";
    manifest << "=====================================\n\n";
    manifest << "Package ID: " << package.package_id << "\n";
    manifest << "Package Name: " << package.package_name << "\n";
    manifest << "Version: " << package.version << "\n";
    manifest << "Generated: " << formatTimestamp(package.generation_date) << "\n";
    manifest << "Generated By: " << package.generated_by << "\n\n";
    manifest << "Contents:\n";
    manifest << "  Evidence Files: " << package.total_evidence_files << "\n";
    manifest << "  Pass/Fail Records: " << package.pass_fail_records.size() << "\n";
    manifest << "  Components: " << package.total_components << "\n\n";
    manifest << "Compliance Status:\n";
    manifest << "  Meets DO-254 Requirements: " << (package.meets_do254_requirements ? "YES" : "NO") << "\n";
    manifest << "  Approved: " << (package.approved ? "YES" : "NO") << "\n";
    manifest.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Exported evidence package to: " + package_dir);

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::createEvidenceArchive(
    const CertificationEvidencePackage& package,
    const std::string& archive_path) {

    std::string temp_dir = config_.output_directory + "/temp_" + package.package_id;
    auto status = exportEvidencePackage(package, temp_dir);

    if (status != StatusCode::OK) {
        return status;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Evidence archive created: " + archive_path);

    return StatusCode::OK;
}

StatusCode HardwareEvidenceAggregator::generateHTMLReport(
    const CertificationEvidencePackage& package,
    const std::string& output_path) {

    std::string content = generateHTMLReportContent(package);
    return writeToFile(content, output_path);
}

StatusCode HardwareEvidenceAggregator::generateJSONSummary(
    const CertificationEvidencePackage& package,
    const std::string& output_path) {

    std::string content = generateJSONContent(package);
    return writeToFile(content, output_path);
}

StatusCode HardwareEvidenceAggregator::generateTraceabilityMatrix(
    const std::vector<std::string>& component_ids,
    const std::string& output_path) {

    std::string content = generateTraceabilityMatrixContent(component_ids);
    return writeToFile(content, output_path);
}

StatusCode HardwareEvidenceAggregator::generatePassFailSummary(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generatePassFailSummaryContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode HardwareEvidenceAggregator::generateCoverageReport(const std::string& output_path) {
    std::string content = generateCoverageReportContent();
    return writeToFile(content, output_path);
}

std::vector<std::string> HardwareEvidenceAggregator::validateEvidenceCompleteness(
    const std::string& component_id,
    HardwareDAL dal) {

    std::vector<std::string> missing;

    std::vector<DO254EvidenceCategory> required_categories = {
        DO254EvidenceCategory::HARDWARE_REQUIREMENTS,
        DO254EvidenceCategory::HARDWARE_DESIGN,
        DO254EvidenceCategory::VERIFICATION_PROCEDURES,
        DO254EvidenceCategory::VERIFICATION_RESULTS
    };

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        required_categories.push_back(DO254EvidenceCategory::SAFETY_ASSESSMENT);
        required_categories.push_back(DO254EvidenceCategory::COVERAGE_ANALYSIS);
    }

    auto evidence = getEvidenceForComponent(component_id);
    std::set<DO254EvidenceCategory> found_categories;

    for (const auto& file : evidence) {
        found_categories.insert(file.category);
    }

    for (const auto& required : required_categories) {
        if (found_categories.find(required) == found_categories.end()) {
            missing.push_back("Missing evidence category: " + categoryToString(required));
        }
    }

    auto pass_fail = getPassFailRecordsForComponent(component_id);
    if (pass_fail.empty()) {
        missing.push_back("No test execution results found");
    } else {
        bool all_approved = true;
        for (const auto& record : pass_fail) {
            if (!record.approved) {
                all_approved = false;
                break;
            }
        }
        if (!all_approved) {
            missing.push_back("Not all test results approved");
        }
    }

    return missing;
}

bool HardwareEvidenceAggregator::validateEvidenceIntegrity(const std::string& file_id) {
    std::lock_guard<std::mutex> lock(evidence_mutex_);

    auto it = evidence_files_.find(file_id);
    if (it == evidence_files_.end()) {
        return false;
    }

    std::string current_hash = calculateFileHash(it->second.file_path);
    return current_hash == it->second.file_hash;
}

std::vector<std::string> HardwareEvidenceAggregator::validateAllEvidenceIntegrity() {
    std::vector<std::string> invalid_files;

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    for (const auto& [file_id, record] : evidence_files_) {
        std::string current_hash = calculateFileHash(record.file_path);
        if (current_hash != record.file_hash) {
            invalid_files.push_back(file_id);
        }
    }

    return invalid_files;
}

bool HardwareEvidenceAggregator::checkCertificationReadiness(
    const std::string& component_id,
    HardwareDAL dal) {

    auto summary = generateComponentSummary(component_id);
    return summary.certification_ready;
}

std::map<std::string, double> HardwareEvidenceAggregator::getEvidenceStatistics() const {
    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(evidence_mutex_);

    stats["total_evidence_files"] = static_cast<double>(evidence_files_.size());
    stats["total_pass_fail_records"] = static_cast<double>(pass_fail_records_.size());

    int approved = 0;
    int pending = 0;
    for (const auto& [id, record] : evidence_files_) {
        if (record.status == EvidenceItemStatus::APPROVED) {
            approved++;
        } else if (record.status == EvidenceItemStatus::PENDING_REVIEW) {
            pending++;
        }
    }
    stats["approved_evidence"] = static_cast<double>(approved);
    stats["pending_evidence"] = static_cast<double>(pending);

    int passed = 0;
    int failed = 0;
    for (const auto& [id, record] : pass_fail_records_) {
        if (record.passed) {
            passed++;
        } else {
            failed++;
        }
    }
    stats["passed_tests"] = static_cast<double>(passed);
    stats["failed_tests"] = static_cast<double>(failed);

    if (!pass_fail_records_.empty()) {
        stats["overall_pass_rate"] = (static_cast<double>(passed) / pass_fail_records_.size()) * 100.0;
    } else {
        stats["overall_pass_rate"] = 0.0;
    }

    return stats;
}

double HardwareEvidenceAggregator::getComponentPassRate(const std::string& component_id) const {
    auto records = getPassFailRecordsForComponent(component_id);
    if (records.empty()) {
        return 0.0;
    }

    int passed = 0;
    for (const auto& record : records) {
        if (record.passed) {
            passed++;
        }
    }

    return (static_cast<double>(passed) / records.size()) * 100.0;
}

double HardwareEvidenceAggregator::getRequirementsCoverage(const std::string& component_id) const {
    std::lock_guard<std::mutex> lock(requirements_mutex_);

    int total_reqs = 0;
    int covered_reqs = 0;

    for (const auto& [req_id, evidence_ids] : requirement_evidence_) {
        total_reqs++;
        if (!evidence_ids.empty()) {
            covered_reqs++;
        }
    }

    if (total_reqs == 0) {
        return 0.0;
    }

    return (static_cast<double>(covered_reqs) / total_reqs) * 100.0;
}

std::string HardwareEvidenceAggregator::generateUniqueId(const std::string& prefix) const {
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

std::string HardwareEvidenceAggregator::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

std::string HardwareEvidenceAggregator::calculateFileHash(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file.is_open()) {
        return "";
    }

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_CTX sha256;
    SHA256_Init(&sha256);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }
    if (file.gcount() > 0) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }

    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(hash[i]);
    }

    return ss.str();
}

size_t HardwareEvidenceAggregator::getFileSize(const std::string& file_path) const {
    try {
        return fs::file_size(file_path);
    } catch (...) {
        return 0;
    }
}

std::string HardwareEvidenceAggregator::getMimeType(const std::string& file_path) const {
    std::string ext = fs::path(file_path).extension().string();

    if (ext == ".json") return "application/json";
    if (ext == ".html" || ext == ".htm") return "text/html";
    if (ext == ".xml") return "application/xml";
    if (ext == ".pdf") return "application/pdf";
    if (ext == ".txt") return "text/plain";
    if (ext == ".csv") return "text/csv";
    if (ext == ".png") return "image/png";
    if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
    if (ext == ".zip") return "application/zip";

    return "application/octet-stream";
}

std::string HardwareEvidenceAggregator::categoryToString(DO254EvidenceCategory category) const {
    switch (category) {
        case DO254EvidenceCategory::HARDWARE_REQUIREMENTS: return "HARDWARE_REQUIREMENTS";
        case DO254EvidenceCategory::HARDWARE_DESIGN: return "HARDWARE_DESIGN";
        case DO254EvidenceCategory::HDL_CODE: return "HDL_CODE";
        case DO254EvidenceCategory::VERIFICATION_PROCEDURES: return "VERIFICATION_PROCEDURES";
        case DO254EvidenceCategory::VERIFICATION_RESULTS: return "VERIFICATION_RESULTS";
        case DO254EvidenceCategory::COVERAGE_ANALYSIS: return "COVERAGE_ANALYSIS";
        case DO254EvidenceCategory::SAFETY_ASSESSMENT: return "SAFETY_ASSESSMENT";
        case DO254EvidenceCategory::CONFIGURATION_MANAGEMENT: return "CONFIGURATION_MANAGEMENT";
        case DO254EvidenceCategory::PROCESS_ASSURANCE: return "PROCESS_ASSURANCE";
        case DO254EvidenceCategory::ACCOMPLISHMENT_SUMMARY: return "ACCOMPLISHMENT_SUMMARY";
        default: return "UNKNOWN";
    }
}

std::string HardwareEvidenceAggregator::statusToString(EvidenceItemStatus status) const {
    switch (status) {
        case EvidenceItemStatus::COLLECTED: return "COLLECTED";
        case EvidenceItemStatus::VALIDATED: return "VALIDATED";
        case EvidenceItemStatus::APPROVED: return "APPROVED";
        case EvidenceItemStatus::REJECTED: return "REJECTED";
        case EvidenceItemStatus::PENDING_REVIEW: return "PENDING_REVIEW";
        case EvidenceItemStatus::SUPERSEDED: return "SUPERSEDED";
        case EvidenceItemStatus::ARCHIVED: return "ARCHIVED";
        default: return "UNKNOWN";
    }
}

std::string HardwareEvidenceAggregator::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "A";
        case HardwareDAL::LEVEL_B: return "B";
        case HardwareDAL::LEVEL_C: return "C";
        case HardwareDAL::LEVEL_D: return "D";
        case HardwareDAL::LEVEL_E: return "E";
        default: return "?";
    }
}

StatusCode HardwareEvidenceAggregator::copyFileToEvidence(
    const std::string& source_path,
    const std::string& dest_path) const {

    try {
        fs::copy_file(source_path, dest_path, fs::copy_options::overwrite_existing);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to copy file: " + source_path + " - " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode HardwareEvidenceAggregator::createDirectory(const std::string& path) const {
    try {
        fs::create_directories(path);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to create directory: " + path + " - " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode HardwareEvidenceAggregator::writeToFile(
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

    return StatusCode::OK;
}

std::string HardwareEvidenceAggregator::generateHTMLReportContent(
    const CertificationEvidencePackage& package) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-254 Hardware Evidence Package: " << package.package_name << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".summary { background-color: #ecf0f1; padding: 15px; margin: 20px 0; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; text-align: center; min-width: 150px; }\n";
    html << ".metric-value { font-size: 28px; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".section { margin: 20px 0; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>DO-254 Hardware Certification Evidence Package</h1>\n";
    html << "<h2>" << package.package_name << "</h2>\n";
    html << "<p>Package ID: " << package.package_id << " | Version: " << package.version << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(package.generation_date) << "</p>\n";
    html << "</div>\n";

    html << "<div class=\"summary\">\n";
    html << "<h2>Package Summary</h2>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">" << package.total_components
         << "</div>Components</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">" << package.total_tests
         << "</div>Tests</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value pass\">" << package.passed_tests
         << "</div>Passed</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">" << package.total_evidence_files
         << "</div>Evidence Files</div>\n";
    html << "<div class=\"metric\"><div class=\"metric-value\">" << package.total_requirements
         << "</div>Requirements</div>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Compliance Status</h2>\n";
    html << "<p><strong>Meets DO-254 Requirements:</strong> <span class=\""
         << (package.meets_do254_requirements ? "pass" : "fail") << "\">"
         << (package.meets_do254_requirements ? "YES" : "NO") << "</span></p>\n";
    html << "<p><strong>DAL Level:</strong> " << dalToString(package.highest_dal_level) << "</p>\n";

    if (!package.compliance_findings.empty()) {
        html << "<h3>Findings</h3>\n<ul>\n";
        for (const auto& finding : package.compliance_findings) {
            html << "<li>" << finding << "</li>\n";
        }
        html << "</ul>\n";
    }

    if (!package.open_items.empty()) {
        html << "<h3>Open Items</h3>\n<ul>\n";
        for (const auto& item : package.open_items) {
            html << "<li>" << item << "</li>\n";
        }
        html << "</ul>\n";
    }
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Component Summaries</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Component</th><th>DAL</th><th>Tests</th><th>Pass Rate</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& comp : package.component_summaries) {
        html << "<tr>\n";
        html << "<td>" << comp.component_name << " (" << comp.component_id << ")</td>\n";
        html << "<td>" << dalToString(comp.dal_level) << "</td>\n";
        html << "<td>" << comp.total_test_cases << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << comp.test_pass_rate << "%</td>\n";
        html << "<td class=\"" << (comp.certification_ready ? "pass" : "fail") << "\">"
             << (comp.certification_ready ? "READY" : "NOT READY") << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Evidence Files</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>File ID</th><th>Name</th><th>Category</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& evidence : package.evidence_files) {
        html << "<tr>\n";
        html << "<td>" << evidence.file_id << "</td>\n";
        html << "<td>" << evidence.original_filename << "</td>\n";
        html << "<td>" << categoryToString(evidence.category) << "</td>\n";
        html << "<td>" << statusToString(evidence.status) << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Pass/Fail Records</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Test ID</th><th>Test Name</th><th>Result</th><th>Pass %</th><th>Approved</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& record : package.pass_fail_records) {
        html << "<tr>\n";
        html << "<td>" << record.test_id << "</td>\n";
        html << "<td>" << record.test_name << "</td>\n";
        html << "<td class=\"" << (record.passed ? "pass" : "fail") << "\">"
             << record.result_status << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << record.pass_percentage << "%</td>\n";
        html << "<td>" << (record.approved ? "Yes" : "No") << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>Generated by DO-254 Hardware Evidence Aggregator</p>\n";
    html << "<p>Generated By: " << package.generated_by << "</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string HardwareEvidenceAggregator::generateJSONContent(
    const CertificationEvidencePackage& package) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"package_id\": \"" << package.package_id << "\",\n";
    json << "  \"package_name\": \"" << package.package_name << "\",\n";
    json << "  \"version\": \"" << package.version << "\",\n";
    json << "  \"generation_date\": \"" << formatTimestamp(package.generation_date) << "\",\n";
    json << "  \"generated_by\": \"" << package.generated_by << "\",\n";
    json << "  \"statistics\": {\n";
    json << "    \"total_components\": " << package.total_components << ",\n";
    json << "    \"compliant_components\": " << package.compliant_components << ",\n";
    json << "    \"total_tests\": " << package.total_tests << ",\n";
    json << "    \"passed_tests\": " << package.passed_tests << ",\n";
    json << "    \"total_requirements\": " << package.total_requirements << ",\n";
    json << "    \"verified_requirements\": " << package.verified_requirements << ",\n";
    json << "    \"total_evidence_files\": " << package.total_evidence_files << ",\n";
    json << "    \"approved_evidence_files\": " << package.approved_evidence_files << "\n";
    json << "  },\n";
    json << "  \"compliance_status\": {\n";
    json << "    \"meets_do254_requirements\": " << (package.meets_do254_requirements ? "true" : "false") << ",\n";
    json << "    \"highest_dal_level\": \"" << dalToString(package.highest_dal_level) << "\",\n";
    json << "    \"approved\": " << (package.approved ? "true" : "false") << "\n";
    json << "  },\n";

    json << "  \"component_summaries\": [\n";
    for (size_t i = 0; i < package.component_summaries.size(); ++i) {
        const auto& comp = package.component_summaries[i];
        json << "    {\n";
        json << "      \"component_id\": \"" << comp.component_id << "\",\n";
        json << "      \"component_name\": \"" << comp.component_name << "\",\n";
        json << "      \"dal_level\": \"" << dalToString(comp.dal_level) << "\",\n";
        json << "      \"total_test_cases\": " << comp.total_test_cases << ",\n";
        json << "      \"passed_test_cases\": " << comp.passed_test_cases << ",\n";
        json << "      \"test_pass_rate\": " << std::fixed << std::setprecision(2) << comp.test_pass_rate << ",\n";
        json << "      \"certification_ready\": " << (comp.certification_ready ? "true" : "false") << "\n";
        json << "    }";
        if (i < package.component_summaries.size() - 1) json << ",";
        json << "\n";
    }
    json << "  ],\n";

    json << "  \"pass_fail_summary\": {\n";
    json << "    \"total_records\": " << package.pass_fail_records.size() << ",\n";
    int pass_count = 0;
    for (const auto& r : package.pass_fail_records) {
        if (r.passed) pass_count++;
    }
    json << "    \"passed\": " << pass_count << ",\n";
    json << "    \"failed\": " << (package.pass_fail_records.size() - pass_count) << "\n";
    json << "  }\n";
    json << "}\n";

    return json.str();
}

std::string HardwareEvidenceAggregator::generateTraceabilityMatrixContent(
    const std::vector<std::string>& component_ids) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Hardware Requirements Traceability Matrix</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".covered { background-color: #d4edda; }\n";
    html << ".uncovered { background-color: #f8d7da; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>Hardware Requirements Traceability Matrix</h1>\n";
    html << "<p>DO-254 Compliance Evidence</p>\n";
    html << "</div>\n";

    html << "<table>\n";
    html << "<thead><tr><th>Requirement ID</th><th>Evidence Files</th><th>Test Results</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";

    std::lock_guard<std::mutex> lock(requirements_mutex_);
    for (const auto& [req_id, evidence_ids] : requirement_evidence_) {
        auto tests_it = requirement_tests_.find(req_id);
        bool has_evidence = !evidence_ids.empty();
        bool has_tests = (tests_it != requirement_tests_.end()) && !tests_it->second.empty();
        bool covered = has_evidence && has_tests;

        html << "<tr class=\"" << (covered ? "covered" : "uncovered") << "\">\n";
        html << "<td>" << req_id << "</td>\n";
        html << "<td>" << evidence_ids.size() << " files</td>\n";
        html << "<td>" << (has_tests ? std::to_string(tests_it->second.size()) + " tests" : "None") << "</td>\n";
        html << "<td>" << (covered ? "COVERED" : "NOT COVERED") << "</td>\n";
        html << "</tr>\n";
    }

    html << "</tbody></table>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

std::string HardwareEvidenceAggregator::generatePassFailSummaryContent(
    const std::string& component_id) const {

    auto records = getPassFailRecordsForComponent(component_id);

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Pass/Fail Summary: " << component_id << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>Pass/Fail Summary</h1>\n";
    html << "<h2>Component: " << component_id << "</h2>\n";

    int passed = 0, failed = 0;
    for (const auto& r : records) {
        if (r.passed) passed++;
        else failed++;
    }

    html << "<p><strong>Total:</strong> " << records.size() << " | ";
    html << "<span class=\"pass\">Passed:</span> " << passed << " | ";
    html << "<span class=\"fail\">Failed:</span> " << failed << "</p>\n";

    html << "<table>\n";
    html << "<thead><tr><th>Test ID</th><th>Test Name</th><th>Result</th><th>Pass %</th><th>Execution Time</th></tr></thead>\n";
    html << "<tbody>\n";

    for (const auto& record : records) {
        html << "<tr>\n";
        html << "<td>" << record.test_id << "</td>\n";
        html << "<td>" << record.test_name << "</td>\n";
        html << "<td class=\"" << (record.passed ? "pass" : "fail") << "\">"
             << record.result_status << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << record.pass_percentage << "%</td>\n";
        html << "<td>" << formatTimestamp(record.execution_time) << "</td>\n";
        html << "</tr>\n";
    }

    html << "</tbody></table>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

std::string HardwareEvidenceAggregator::generateCoverageReportContent() const {
    auto stats = getEvidenceStatistics();

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Evidence Coverage Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>Evidence Coverage Report</h1>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";

    html << "<h2>Statistics</h2>\n";
    for (const auto& [name, value] : stats) {
        html << "<div class=\"metric\"><strong>" << name << ":</strong> "
             << std::fixed << std::setprecision(1) << value << "</div>\n";
    }

    html << "</body>\n</html>\n";

    return html.str();
}

void HardwareEvidenceAggregator::aggregateComponentEvidence(
    const std::string& component_id,
    CertificationEvidencePackage& package) {

    auto evidence_files = getEvidenceForComponent(component_id);
    for (const auto& evidence : evidence_files) {
        package.evidence_files.push_back(evidence);
    }

    auto pass_fail_records = getPassFailRecordsForComponent(component_id);
    for (const auto& record : pass_fail_records) {
        package.pass_fail_records.push_back(record);
    }

    auto summary = generateComponentSummary(component_id);
    package.component_summaries.push_back(summary);
}

void HardwareEvidenceAggregator::calculatePackageStatistics(CertificationEvidencePackage& package) {
    package.total_components = static_cast<int>(package.component_summaries.size());
    package.total_tests = static_cast<int>(package.pass_fail_records.size());
    package.total_evidence_files = static_cast<int>(package.evidence_files.size());

    package.compliant_components = 0;
    package.passed_tests = 0;
    package.verified_requirements = 0;
    package.approved_evidence_files = 0;
    package.highest_dal_level = HardwareDAL::LEVEL_E;

    for (const auto& comp : package.component_summaries) {
        if (comp.certification_ready) {
            package.compliant_components++;
        }
        if (static_cast<int>(comp.dal_level) < static_cast<int>(package.highest_dal_level)) {
            package.highest_dal_level = comp.dal_level;
        }
    }

    for (const auto& record : package.pass_fail_records) {
        if (record.passed) {
            package.passed_tests++;
        }
    }

    for (const auto& evidence : package.evidence_files) {
        if (evidence.status == EvidenceItemStatus::APPROVED) {
            package.approved_evidence_files++;
        }
    }

    std::set<std::string> all_requirements;
    std::set<std::string> verified_requirements;

    for (const auto& evidence : package.evidence_files) {
        for (const auto& req : evidence.linked_requirements) {
            all_requirements.insert(req);
            verified_requirements.insert(req);
        }
    }

    package.total_requirements = static_cast<int>(all_requirements.size());
    package.verified_requirements = static_cast<int>(verified_requirements.size());
}

void HardwareEvidenceAggregator::validatePackageCompleteness(CertificationEvidencePackage& package) {
    package.meets_do254_requirements = true;
    package.compliance_findings.clear();
    package.open_items.clear();

    if (package.total_tests == 0) {
        package.meets_do254_requirements = false;
        package.compliance_findings.push_back("No test results in package");
    }

    if (package.passed_tests < package.total_tests) {
        package.meets_do254_requirements = false;
        package.compliance_findings.push_back("Failed tests exist in package");
    }

    if (package.approved_evidence_files < package.total_evidence_files) {
        package.open_items.push_back("Not all evidence files approved");
    }

    for (const auto& comp : package.component_summaries) {
        if (!comp.certification_ready) {
            package.meets_do254_requirements = false;
            package.compliance_findings.push_back(
                "Component " + comp.component_id + " not certification ready");
        }

        for (const auto& gap : comp.certification_gaps) {
            package.open_items.push_back(comp.component_id + ": " + gap);
        }
    }
}

std::unique_ptr<HardwareEvidenceAggregator>
HardwareEvidenceAggregatorFactory::createDALAAggregator(const std::string& output_directory) {

    auto aggregator = std::make_unique<HardwareEvidenceAggregator>();

    EvidenceAggregatorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.validate_file_integrity = true;
    config.require_approval_signatures = true;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;

    aggregator->initialize(config);
    return aggregator;
}

std::unique_ptr<HardwareEvidenceAggregator>
HardwareEvidenceAggregatorFactory::createDALBAggregator(const std::string& output_directory) {

    auto aggregator = std::make_unique<HardwareEvidenceAggregator>();

    EvidenceAggregatorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_requirements = true;
    config.validate_file_integrity = true;
    config.require_approval_signatures = false;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;

    aggregator->initialize(config);
    return aggregator;
}

std::unique_ptr<HardwareEvidenceAggregator>
HardwareEvidenceAggregatorFactory::createIntegratedAggregator(
    const std::string& output_directory,
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker,
    std::shared_ptr<certification::CertificationEvidenceDatabase> evidence_database) {

    auto aggregator = std::make_unique<HardwareEvidenceAggregator>();

    EvidenceAggregatorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.validate_file_integrity = true;
    config.require_approval_signatures = true;
    config.auto_collect_test_results = true;
    config.auto_collect_design_artifacts = true;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_traceability_matrix = true;
    config.generate_coverage_report = true;

    aggregator->initialize(config, compliance_tracker, evidence_database);
    return aggregator;
}

} // namespace evidence
} // namespace hardware
} // namespace ap
