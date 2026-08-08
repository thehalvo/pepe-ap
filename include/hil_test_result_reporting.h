#ifndef HIL_TEST_RESULT_REPORTING_H
#define HIL_TEST_RESULT_REPORTING_H

#include <chrono>
#include <mutex>
#include <string>
#include <vector>

#include "hil_test_framework.h"

namespace ap {
namespace test {

struct HILResultReportingConfig {
    std::string output_directory = "hil_certification_results";
    std::string project_name = "Autopilot System";
    std::string software_version = "unversioned";
    std::string hardware_configuration = "host";
    bool generate_json = true;
    bool generate_junit_xml = true;
    bool generate_csv = true;
    bool generate_text_evidence = true;
    bool generate_fault_report = true;
};

struct HILTestResultRecord {
    std::string run_id;
    std::string test_case_id;
    std::string test_name;
    std::string description;
    std::vector<std::string> requirement_ids;
    HILTestResults results;
    std::chrono::system_clock::time_point started_at;
    std::chrono::system_clock::time_point ended_at;
    std::string software_version = "unversioned";
    std::string hardware_configuration = "host";
    double max_fcc_execution_time_ms = 20.0;
    double max_loop_latency_ms = 50.0;
    double max_sensor_pipeline_latency_ms = 50.0;
    double max_fep_response_time_ms = 200.0;
    double max_fault_detection_time_ms = 200.0;
};

class HILTestResultReporter {
public:
    HILTestResultReporter();
    ~HILTestResultReporter();

    bool initialize(const HILResultReportingConfig& config);
    bool record(const HILTestResultRecord& record);
    bool isInitialized() const;
    const std::string& getOutputDirectory() const;

private:
    HILResultReportingConfig config_;
    bool initialized_ = false;
    mutable std::mutex mutex_;

    bool writeRecordJson(const HILTestResultRecord& record,
                         const std::string& path) const;
    bool appendExecutionLog(const HILTestResultRecord& record) const;
    bool appendPerformanceData(const HILTestResultRecord& record) const;
    bool appendDO178CEvidence(const HILTestResultRecord& record) const;
    bool appendFaultCompliance(const HILTestResultRecord& record) const;
    bool writeJUnitResult(const HILTestResultRecord& record) const;
    bool writeManifest(const HILTestResultRecord& record,
                       const std::string& result_path) const;
};

} // namespace test
} // namespace ap

#endif
