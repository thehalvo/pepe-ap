#include "hil_test_result_reporting.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {
namespace test {

namespace {

namespace fs = std::filesystem;

std::mutex& reportingMutex() {
    static std::mutex mutex;
    return mutex;
}

std::atomic<unsigned long long>& recordSequence() {
    static std::atomic<unsigned long long> sequence{0};
    return sequence;
}

std::string formatTimestamp(std::chrono::system_clock::time_point point) {
    const auto time = std::chrono::system_clock::to_time_t(point);
    std::tm utc_time{};
#if defined(_WIN32)
    gmtime_s(&utc_time, &time);
#else
    gmtime_r(&time, &utc_time);
#endif

    std::ostringstream output;
    output << std::put_time(&utc_time, "%Y-%m-%dT%H:%M:%SZ");
    return output.str();
}

std::string sanitizeFileName(const std::string& value) {
    std::string sanitized;
    sanitized.reserve(value.size());
    for (const char character : value) {
        const bool allowed = (character >= 'a' && character <= 'z') ||
                             (character >= 'A' && character <= 'Z') ||
                             (character >= '0' && character <= '9') ||
                             character == '_' || character == '.';
        sanitized.push_back(allowed ? character : '_');
    }
    return sanitized.empty() ? "hil_test" : sanitized;
}

std::string jsonEscape(const std::string& value) {
    std::ostringstream output;
    for (const unsigned char character : value) {
        switch (character) {
            case '"': output << "\\\""; break;
            case '\\': output << "\\\\"; break;
            case '\b': output << "\\b"; break;
            case '\f': output << "\\f"; break;
            case '\n': output << "\\n"; break;
            case '\r': output << "\\r"; break;
            case '\t': output << "\\t"; break;
            default:
                if (character < 0x20) {
                    output << "\\u" << std::hex << std::setw(4)
                           << std::setfill('0') << static_cast<int>(character)
                           << std::dec << std::setfill(' ');
                } else {
                    output << static_cast<char>(character);
                }
                break;
        }
    }
    return output.str();
}

std::string jsonNumber(double value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    std::ostringstream output;
    output << std::setprecision(17) << value;
    return output.str();
}

std::string jsonStringArray(const std::vector<std::string>& values) {
    std::ostringstream output;
    output << "[";
    for (size_t index = 0; index < values.size(); ++index) {
        if (index != 0) {
            output << ",";
        }
        output << "\"" << jsonEscape(values[index]) << "\"";
    }
    output << "]";
    return output.str();
}

std::string csvEscape(const std::string& value) {
    bool requires_quotes = false;
    for (const char character : value) {
        if (character == ',' || character == '"' || character == '\n' || character == '\r') {
            requires_quotes = true;
            break;
        }
    }

    if (!requires_quotes) {
        return value;
    }

    std::string escaped = "\"";
    for (const char character : value) {
        if (character == '"') {
            escaped += "\"\"";
        } else {
            escaped.push_back(character);
        }
    }
    escaped += "\"";
    return escaped;
}

std::string xmlEscape(const std::string& value) {
    std::string escaped;
    escaped.reserve(value.size());
    for (const char character : value) {
        switch (character) {
            case '&': escaped += "&amp;"; break;
            case '<': escaped += "&lt;"; break;
            case '>': escaped += "&gt;"; break;
            case '"': escaped += "&quot;"; break;
            case '\'': escaped += "&apos;"; break;
            default: escaped.push_back(character); break;
        }
    }
    return escaped;
}

std::string joinValues(const std::vector<std::string>& values, const std::string& separator) {
    std::ostringstream output;
    for (size_t index = 0; index < values.size(); ++index) {
        if (index != 0) {
            output << separator;
        }
        output << values[index];
    }
    return output.str();
}

struct RequirementEvaluation {
    std::string status;
    double measured_value = 0.0;
    double limit_value = 0.0;
    std::string units;
    std::string basis;
};

RequirementEvaluation evaluateRequirement(
    const std::string& requirement_id,
    const HILTestResultRecord& record) {

    const auto& results = record.results;
    RequirementEvaluation evaluation;

    if (requirement_id == "VR-FCC-01") {
        evaluation.measured_value = static_cast<double>(results.functional_modes_passed);
        evaluation.limit_value = static_cast<double>(results.functional_modes_tested);
        evaluation.units = "modes";
        evaluation.basis = "functional modes exercised under normal and fault conditions";
        if (results.functional_modes_tested == 0) {
            evaluation.status = "NOT_EXERCISED";
        } else {
            evaluation.status = results.functional_modes_passed == results.functional_modes_tested &&
                                        results.normal_operation_validated &&
                                        results.fault_operation_validated &&
                                        results.test_passed
                                    ? "PASS"
                                    : "FAIL";
        }
    } else if (requirement_id == "VR-FCC-03") {
        evaluation.measured_value = std::max(
            results.max_loop_latency_ms, results.max_fcc_execution_time_ms);
        evaluation.limit_value = record.max_fcc_execution_time_ms;
        evaluation.units = "ms";
        evaluation.basis = "maximum FCC cycle latency and execution time";
        if (results.total_cycles == 0 || results.fcc_samples == 0) {
            evaluation.status = "NOT_EXERCISED";
        } else {
            evaluation.status = evaluation.measured_value <= record.max_fcc_execution_time_ms &&
                                        results.max_loop_latency_ms > 0.0 &&
                                        results.max_fcc_execution_time_ms > 0.0 &&
                                        results.loop_timing_violations == 0 &&
                                        results.fcc_timing_violations == 0
                                    ? "PASS"
                                    : "FAIL";
        }
    } else if (requirement_id == "VR-FCC-04") {
        evaluation.measured_value = results.max_failover_transient_deg;
        evaluation.limit_value = 2.0;
        evaluation.units = "deg";
        evaluation.basis = "channel failover transient";
        if (results.channel_failovers_injected == 0) {
            evaluation.status = "NOT_EXERCISED";
        } else {
            evaluation.status = results.channel_failovers_successful == results.channel_failovers_injected &&
                                        results.max_failover_transient_deg <= 2.0 &&
                                        results.test_passed
                                    ? "PASS"
                                    : "FAIL";
        }
    } else if (requirement_id == "VR-FEP-01" || requirement_id == "VR-FEP-04") {
        evaluation.measured_value = results.max_fep_response_time_ms;
        evaluation.limit_value = record.max_fep_response_time_ms;
        evaluation.units = "ms";
        evaluation.basis = "flight envelope edge intervention";
        if (results.fep_timing_violations > 0) {
            evaluation.status = "FAIL";
        } else if (!results.envelope_protection_triggered) {
            evaluation.status = "NOT_EXERCISED";
        } else {
            evaluation.status = results.max_fep_response_time_ms <= record.max_fep_response_time_ms &&
                                        results.max_fep_response_time_ms > 0.0 &&
                                        results.test_passed
                                    ? "PASS"
                                    : "FAIL";
        }
    } else if (requirement_id == "VR-SIF-01") {
        evaluation.measured_value = static_cast<double>(results.sensor_faults_detected);
        evaluation.limit_value = static_cast<double>(results.sensor_faults_injected);
        evaluation.units = "faults";
        evaluation.basis = "sensor drift, spike, and dropout injection";
        if (results.sensor_faults_injected == 0) {
            evaluation.status = "NOT_EXERCISED";
        } else {
            evaluation.status = results.sensor_faults_detected == results.sensor_faults_injected &&
                                        results.fault_detection_time_ms > 0.0 &&
                                        results.fault_detection_time_ms <= record.max_fault_detection_time_ms &&
                                        results.test_passed
                                    ? "PASS"
                                    : "FAIL";
        }
    } else {
        evaluation.measured_value = results.test_passed ? 1.0 : 0.0;
        evaluation.limit_value = 1.0;
        evaluation.units = "boolean";
        evaluation.basis = "scenario validation result";
        evaluation.status = results.test_passed ? "PASS" : "FAIL";
    }

    return evaluation;
}

std::string temporaryPath(const fs::path& path, const std::string& run_id) {
    return (path.string() + ".tmp." + sanitizeFileName(run_id));
}

bool writeAtomic(const fs::path& path, const std::string& content, const std::string& run_id) {
    std::error_code error;
    fs::create_directories(path.parent_path(), error);
    if (error) {
        return false;
    }

    const fs::path temporary = temporaryPath(path, run_id);
    {
        std::ofstream file(temporary, std::ios::out | std::ios::trunc);
        if (!file.is_open()) {
            return false;
        }
        file << content;
        file.flush();
        if (!file.good()) {
            return false;
        }
    }

    fs::rename(temporary, path, error);
    if (!error) {
        return true;
    }

    error.clear();
    fs::remove(path, error);
    error.clear();
    fs::rename(temporary, path, error);
    if (error) {
        fs::remove(temporary, error);
        return false;
    }
    return true;
}

std::string makeRunId() {
    const auto now = std::chrono::system_clock::now();
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    const auto sequence = recordSequence().fetch_add(1, std::memory_order_relaxed);
    return "HIL_" + std::to_string(milliseconds) + "_" + std::to_string(sequence);
}

std::string buildRequirementJson(const HILTestResultRecord& record) {
    std::ostringstream output;
    output << "[";
    for (size_t index = 0; index < record.requirement_ids.size(); ++index) {
        if (index != 0) {
            output << ",";
        }
        const auto evaluation = evaluateRequirement(record.requirement_ids[index], record);
        output << "{\"id\":\"" << jsonEscape(record.requirement_ids[index])
               << "\",\"status\":\"" << evaluation.status
               << "\",\"measured_value\":" << jsonNumber(evaluation.measured_value)
               << ",\"limit_value\":" << jsonNumber(evaluation.limit_value)
               << ",\"units\":\"" << jsonEscape(evaluation.units)
               << "\",\"basis\":\"" << jsonEscape(evaluation.basis) << "\"}";
    }
    output << "]";
    return output.str();
}

std::string buildResultJson(const HILTestResultRecord& record) {
    const auto& results = record.results;
    std::ostringstream output;
    output << std::fixed << std::setprecision(6);
    output << "{\n";
    output << "  \"schema_version\": 1,\n";
    output << "  \"record_type\": \"hil_test_result\",\n";
    output << "  \"run_id\": \"" << jsonEscape(record.run_id) << "\",\n";
    output << "  \"test_case_id\": \"" << jsonEscape(record.test_case_id) << "\",\n";
    output << "  \"test_name\": \"" << jsonEscape(record.test_name) << "\",\n";
    output << "  \"description\": \"" << jsonEscape(record.description) << "\",\n";
    output << "  \"status\": \"" << (results.test_passed ? "PASS" : "FAIL") << "\",\n";
    output << "  \"started_at\": \"" << formatTimestamp(record.started_at) << "\",\n";
    output << "  \"ended_at\": \"" << formatTimestamp(record.ended_at) << "\",\n";
    output << "  \"software_version\": \"" << jsonEscape(record.software_version) << "\",\n";
    output << "  \"hardware_configuration\": \""
           << jsonEscape(record.hardware_configuration) << "\",\n";
    output << "  \"requirement_ids\": " << jsonStringArray(record.requirement_ids) << ",\n";
    output << "  \"requirements\": " << buildRequirementJson(record) << ",\n";
    output << "  \"metrics\": {\n";
    output << "    \"actual_duration_sec\": " << jsonNumber(results.actual_duration_sec) << ",\n";
    output << "    \"total_cycles\": " << results.total_cycles << ",\n";
    output << "    \"failed_cycles\": " << results.failed_cycles << ",\n";
    output << "    \"fcc_samples\": " << results.fcc_samples << ",\n";
    output << "    \"min_loop_latency_ms\": " << jsonNumber(results.min_loop_latency_ms) << ",\n";
    output << "    \"max_loop_latency_ms\": " << jsonNumber(results.max_loop_latency_ms) << ",\n";
    output << "    \"avg_loop_latency_ms\": " << jsonNumber(results.avg_loop_latency_ms) << ",\n";
    output << "    \"max_fcc_execution_time_ms\": "
           << jsonNumber(results.max_fcc_execution_time_ms) << ",\n";
    output << "    \"avg_fcc_execution_time_ms\": "
           << jsonNumber(results.avg_fcc_execution_time_ms) << ",\n";
    output << "    \"max_sensor_pipeline_latency_ms\": "
           << jsonNumber(results.max_sensor_pipeline_latency_ms) << ",\n";
    output << "    \"max_fep_response_time_ms\": "
           << jsonNumber(results.max_fep_response_time_ms) << ",\n";
    output << "    \"max_sps_response_time_ms\": "
           << jsonNumber(results.max_sps_response_time_ms) << ",\n";
    output << "    \"max_cpu_utilization_percent\": "
           << jsonNumber(results.max_cpu_utilization_percent) << ",\n";
    output << "    \"max_altitude_error_ft\": "
           << jsonNumber(results.max_altitude_error_ft) << ",\n";
    output << "    \"max_heading_error_deg\": "
           << jsonNumber(results.max_heading_error_deg) << ",\n";
    output << "    \"max_speed_error_kts\": "
           << jsonNumber(results.max_speed_error_kts) << "\n";
    output << "  },\n";
    output << "  \"violations\": {\n";
    output << "    \"loop\": " << results.loop_timing_violations << ",\n";
    output << "    \"fcc\": " << results.fcc_timing_violations << ",\n";
    output << "    \"sensor\": " << results.sensor_timing_violations << ",\n";
    output << "    \"fep\": " << results.fep_timing_violations << ",\n";
    output << "    \"sps\": " << results.sps_timing_violations << ",\n";
    output << "    \"cpu\": " << results.cpu_utilization_violations << "\n";
    output << "  },\n";
    output << "  \"faults\": {\n";
    output << "    \"sensor_injected\": " << results.sensor_faults_injected << ",\n";
    output << "    \"sensor_detected\": " << results.sensor_faults_detected << ",\n";
    output << "    \"actuator_injected\": " << results.actuator_faults_injected << ",\n";
    output << "    \"actuator_detected\": " << results.actuator_faults_detected << ",\n";
    output << "    \"detection_time_ms\": " << jsonNumber(results.fault_detection_time_ms) << ",\n";
    output << "    \"channel_failovers_injected\": " << results.channel_failovers_injected << ",\n";
    output << "    \"channel_failovers_successful\": " << results.channel_failovers_successful << ",\n";
    output << "    \"max_failover_transient_deg\": "
           << jsonNumber(results.max_failover_transient_deg) << "\n";
    output << "  },\n";
    output << "  \"safety\": {\n";
    output << "    \"envelope_protection_triggered\": "
           << (results.envelope_protection_triggered ? "true" : "false") << ",\n";
    output << "    \"stall_protection_triggered\": "
           << (results.stall_protection_triggered ? "true" : "false") << ",\n";
    output << "    \"intervention_count\": " << results.safety_intervention_count << ",\n";
    output << "    \"response_time_ms\": " << jsonNumber(results.safety_response_time_ms) << "\n";
    output << "  },\n";
    output << "  \"errors\": " << jsonStringArray(results.error_messages) << ",\n";
    output << "  \"warnings\": " << jsonStringArray(results.warning_messages) << "\n";
    output << "}\n";
    return output.str();
}

} // namespace

HILTestResultReporter::HILTestResultReporter() = default;

HILTestResultReporter::~HILTestResultReporter() = default;

bool HILTestResultReporter::initialize(const HILResultReportingConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    if (config_.output_directory.empty()) {
        config_.output_directory = "hil_certification_results";
    }

    std::error_code error;
    fs::create_directories(config_.output_directory, error);
    initialized_ = !error && fs::is_directory(config_.output_directory, error) && !error;
    return initialized_;
}

bool HILTestResultReporter::isInitialized() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

const std::string& HILTestResultReporter::getOutputDirectory() const {
    return config_.output_directory;
}

bool HILTestResultReporter::record(const HILTestResultRecord& input_record) {
    std::lock_guard<std::mutex> local_lock(mutex_);
    if (!initialized_) {
        return false;
    }

    std::lock_guard<std::mutex> global_lock(reportingMutex());

    HILTestResultRecord record = input_record;
    if (record.run_id.empty()) {
        record.run_id = makeRunId();
    }
    if (record.test_case_id.empty()) {
        record.test_case_id = record.test_name.empty() ? "hil_test" : record.test_name;
    }
    if (record.test_name.empty()) {
        record.test_name = record.test_case_id;
    }
    if (record.started_at.time_since_epoch().count() == 0) {
        record.started_at = std::chrono::system_clock::now();
    }
    if (record.ended_at.time_since_epoch().count() == 0) {
        record.ended_at = std::chrono::system_clock::now();
    }
    if (record.software_version.empty()) {
        record.software_version = config_.software_version;
    }
    if (record.hardware_configuration.empty()) {
        record.hardware_configuration = config_.hardware_configuration;
    }

    const fs::path output_directory(config_.output_directory);
    const fs::path result_path = output_directory /
        (sanitizeFileName(record.test_case_id) + "_" +
         sanitizeFileName(record.run_id) + ".json");

    bool success = true;
    if (config_.generate_json) {
        success = writeRecordJson(record, result_path.string()) && success;
    }
    if (config_.generate_junit_xml) {
        success = writeJUnitResult(record) && success;
    }
    if (config_.generate_csv) {
        success = appendPerformanceData(record) && success;
    }
    if (config_.generate_text_evidence) {
        success = appendDO178CEvidence(record) && success;
        success = appendExecutionLog(record) && success;
    }
    if (config_.generate_fault_report) {
        success = appendFaultCompliance(record) && success;
    }
    if (config_.generate_json) {
        success = writeManifest(record, result_path.string()) && success;

        const fs::path json_lines_path = output_directory / "results.jsonl";
        std::ofstream json_lines(json_lines_path, std::ios::out | std::ios::app);
        if (!json_lines.is_open()) {
            success = false;
        } else {
            std::string compact = buildResultJson(record);
            compact.erase(std::remove(compact.begin(), compact.end(), '\n'), compact.end());
            json_lines << compact << '\n';
            success = json_lines.good() && success;
        }
    }
    return success;
}

bool HILTestResultReporter::writeRecordJson(
    const HILTestResultRecord& record,
    const std::string& path) const {
    return writeAtomic(path, buildResultJson(record), record.run_id);
}

bool HILTestResultReporter::appendExecutionLog(const HILTestResultRecord& record) const {
    const fs::path path = fs::path(config_.output_directory) / "LastTest.log";
    std::ofstream log(path, std::ios::out | std::ios::app);
    if (!log.is_open()) {
        return false;
    }

    log << "Run " << record.run_id << '\n';
    log << "Test " << record.test_case_id << " "
        << (record.results.test_passed ? "PASS" : "FAIL") << '\n';
    log << "Started " << formatTimestamp(record.started_at) << '\n';
    log << "Ended " << formatTimestamp(record.ended_at) << '\n';
    log << "Cycles " << record.results.total_cycles << '\n';
    if (!record.requirement_ids.empty()) {
        log << "Requirements " << joinValues(record.requirement_ids, ",") << '\n';
    }
    for (const auto& error : record.results.error_messages) {
        log << "Error " << error << '\n';
    }
    for (const auto& warning : record.results.warning_messages) {
        log << "Warning " << warning << '\n';
    }
    log << '\n';
    return log.good();
}

bool HILTestResultReporter::appendPerformanceData(const HILTestResultRecord& record) const {
    const fs::path path = fs::path(config_.output_directory) / "hil_performance_data.csv";
    std::error_code error;
    const bool exists = fs::exists(path, error);
    if (error) {
        return false;
    }
    const auto size = exists ? fs::file_size(path, error) : 0;
    if (error) {
        return false;
    }
    const bool write_header = !exists || size == 0;
    std::ofstream csv(path, std::ios::out | std::ios::app);
    if (!csv.is_open()) {
        return false;
    }

    if (write_header) {
        csv << "run_id,test_case_id,status,requirements,total_cycles,failed_cycles,"
               "min_loop_latency_ms,max_loop_latency_ms,avg_loop_latency_ms,max_fcc_execution_time_ms,"
               "avg_fcc_execution_time_ms,max_sensor_pipeline_latency_ms,"
               "max_fep_response_time_ms,max_cpu_utilization_percent,"
               "max_altitude_error_ft,max_heading_error_deg,max_speed_error_kts,"
               "sensor_faults_injected,sensor_faults_detected,fault_detection_time_ms\n";
    }

    const auto& results = record.results;
    csv << csvEscape(record.run_id) << ','
        << csvEscape(record.test_case_id) << ','
        << (results.test_passed ? "PASS" : "FAIL") << ','
        << csvEscape(joinValues(record.requirement_ids, ";")) << ','
        << results.total_cycles << ','
        << results.failed_cycles << ','
        << jsonNumber(results.min_loop_latency_ms) << ','
        << jsonNumber(results.max_loop_latency_ms) << ','
        << jsonNumber(results.avg_loop_latency_ms) << ','
        << jsonNumber(results.max_fcc_execution_time_ms) << ','
        << jsonNumber(results.avg_fcc_execution_time_ms) << ','
        << jsonNumber(results.max_sensor_pipeline_latency_ms) << ','
        << jsonNumber(results.max_fep_response_time_ms) << ','
        << jsonNumber(results.max_cpu_utilization_percent) << ','
        << jsonNumber(results.max_altitude_error_ft) << ','
        << jsonNumber(results.max_heading_error_deg) << ','
        << jsonNumber(results.max_speed_error_kts) << ','
        << results.sensor_faults_injected << ','
        << results.sensor_faults_detected << ','
        << jsonNumber(results.fault_detection_time_ms) << '\n';
    return csv.good();
}

bool HILTestResultReporter::appendDO178CEvidence(const HILTestResultRecord& record) const {
    const fs::path path = fs::path(config_.output_directory) / "hil_do178c_evidence.txt";
    std::ofstream evidence(path, std::ios::out | std::ios::app);
    if (!evidence.is_open()) {
        return false;
    }

    evidence << "HIL DO 178C Test Evidence\n";
    evidence << "Run ID: " << record.run_id << '\n';
    evidence << "Test Case: " << record.test_case_id << '\n';
    evidence << "Status: " << (record.results.test_passed ? "PASS" : "FAIL") << '\n';
    evidence << "Requirements: " << joinValues(record.requirement_ids, ",") << '\n';
    evidence << "Total Cycles: " << record.results.total_cycles << '\n';
    evidence << "Maximum FCC Execution Time ms: "
             << record.results.max_fcc_execution_time_ms << '\n';
    evidence << "FCC Limit ms: " << record.max_fcc_execution_time_ms << '\n';
    evidence << "Maximum Loop Latency ms: " << record.results.max_loop_latency_ms << '\n';
    evidence << "Sensor Faults Injected: " << record.results.sensor_faults_injected << '\n';
    evidence << "Sensor Faults Detected: " << record.results.sensor_faults_detected << '\n';
    evidence << "Fault Detection Time ms: " << record.results.fault_detection_time_ms << '\n';
    for (const auto& requirement_id : record.requirement_ids) {
        const auto evaluation = evaluateRequirement(requirement_id, record);
        evidence << "Requirement " << requirement_id << ": " << evaluation.status
                 << ", measured " << evaluation.measured_value
                 << " " << evaluation.units
                 << ", limit " << evaluation.limit_value << '\n';
    }
    for (const auto& error : record.results.error_messages) {
        evidence << "Error: " << error << '\n';
    }
    for (const auto& warning : record.results.warning_messages) {
        evidence << "Warning: " << warning << '\n';
    }
    evidence << '\n';
    return evidence.good();
}

bool HILTestResultReporter::appendFaultCompliance(const HILTestResultRecord& record) const {
    const fs::path path = fs::path(config_.output_directory) / "fault_compliance_report.txt";
    std::ofstream report(path, std::ios::out | std::ios::app);
    if (!report.is_open()) {
        return false;
    }

    const auto& results = record.results;
    const bool sensor_faults_exercised = results.sensor_faults_injected > 0;
    const bool channel_failover_exercised = results.channel_failovers_injected > 0;
    const bool sensor_compliant = sensor_faults_exercised &&
        results.sensor_faults_detected == results.sensor_faults_injected &&
        results.fault_detection_time_ms > 0.0 &&
        results.fault_detection_time_ms <= record.max_fault_detection_time_ms;
    const bool failover_compliant = channel_failover_exercised &&
        results.channel_failovers_successful == results.channel_failovers_injected &&
        results.max_failover_transient_deg <= 2.0;

    report << "HIL Fault Compliance Record\n";
    report << "Run ID: " << record.run_id << '\n';
    report << "Test Case: " << record.test_case_id << '\n';
    if (sensor_faults_exercised) {
        report << "Sensor Fault Status: " << (sensor_compliant ? "PASS" : "FAIL") << '\n';
    } else {
        report << "Sensor Fault Status: NOT EXERCISED\n";
    }
    report << "Sensor Faults Injected: " << results.sensor_faults_injected << '\n';
    report << "Sensor Faults Detected: " << results.sensor_faults_detected << '\n';
    report << "Sensor Fault Detection Time ms: " << results.fault_detection_time_ms << '\n';
    if (channel_failover_exercised) {
        report << "Channel Failover Status: " << (failover_compliant ? "PASS" : "FAIL") << '\n';
    } else {
        report << "Channel Failover Status: NOT EXERCISED\n";
    }
    report << "Channel Failovers Injected: " << results.channel_failovers_injected << '\n';
    report << "Channel Failovers Successful: " << results.channel_failovers_successful << '\n';
    report << "Maximum Failover Transient deg: " << results.max_failover_transient_deg << '\n';
    report << '\n';
    return report.good();
}

bool HILTestResultReporter::writeJUnitResult(const HILTestResultRecord& record) const {
    const auto& results = record.results;
    std::ostringstream xml;
    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<testsuite name=\"" << xmlEscape(config_.project_name)
        << "\" tests=\"1\" failures=\"" << (results.test_passed ? 0 : 1)
        << "\" errors=\"0\" skipped=\"0\" time=\""
        << jsonNumber(results.actual_duration_sec) << "\">\n";
    xml << "  <testcase name=\"" << xmlEscape(record.test_case_id)
        << "\" classname=\"HIL\" time=\""
        << jsonNumber(results.actual_duration_sec) << "\">\n";
    if (!results.test_passed) {
        const std::string message = results.error_messages.empty()
            ? "HIL validation failed"
            : results.error_messages.front();
        xml << "    <failure message=\"" << xmlEscape(message)
            << "\">" << xmlEscape(joinValues(results.error_messages, " | "))
            << "</failure>\n";
    }
    xml << "    <properties>\n";
    xml << "      <property name=\"run_id\" value=\"" << xmlEscape(record.run_id) << "\"/>\n";
    xml << "      <property name=\"requirements\" value=\""
        << xmlEscape(joinValues(record.requirement_ids, ",")) << "\"/>\n";
    xml << "      <property name=\"max_fcc_execution_time_ms\" value=\""
        << jsonNumber(results.max_fcc_execution_time_ms) << "\"/>\n";
    xml << "      <property name=\"max_loop_latency_ms\" value=\""
        << jsonNumber(results.max_loop_latency_ms) << "\"/>\n";
    xml << "    </properties>\n";
    xml << "  </testcase>\n";
    xml << "</testsuite>\n";

    const fs::path path = fs::path(config_.output_directory) / "Test.xml";
    return writeAtomic(path, xml.str(), record.run_id);
}

bool HILTestResultReporter::writeManifest(
    const HILTestResultRecord& record,
    const std::string& result_path) const {
    std::ostringstream manifest;
    manifest << "{\n";
    manifest << "  \"schema_version\": 1,\n";
    manifest << "  \"record_type\": \"hil_result_manifest\",\n";
    manifest << "  \"run_id\": \"" << jsonEscape(record.run_id) << "\",\n";
    manifest << "  \"latest_result\": \""
             << jsonEscape(fs::path(result_path).filename().string()) << "\",\n";
    manifest << "  \"junit_xml\": \"Test.xml\",\n";
    manifest << "  \"execution_log\": \"LastTest.log\",\n";
    manifest << "  \"performance_data\": \"hil_performance_data.csv\",\n";
    manifest << "  \"do178c_evidence\": \"hil_do178c_evidence.txt\",\n";
    manifest << "  \"fault_compliance\": \"fault_compliance_report.txt\",\n";
    manifest << "  \"status\": \"" << (record.results.test_passed ? "PASS" : "FAIL") << "\"\n";
    manifest << "}\n";

    const fs::path path = fs::path(config_.output_directory) / "manifest.json";
    return writeAtomic(path, manifest.str(), record.run_id);
}

} // namespace test
} // namespace ap
