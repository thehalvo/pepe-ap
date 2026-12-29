#include "hil_test_result_reporting.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>
#include <mock_hardware_interfaces.h>

namespace {

std::string readFile(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::ostringstream content;
    content << file.rdbuf();
    return content.str();
}

class HILTestResultReportingTest : public ::testing::Test {
protected:
    void SetUp() override {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        output_directory_ = std::filesystem::temp_directory_path() /
            ("ap_hil_result_reporting_" + std::to_string(stamp));
        std::filesystem::remove_all(output_directory_);
    }

    void TearDown() override {
        std::filesystem::remove_all(output_directory_);
    }

    std::filesystem::path output_directory_;
};

TEST_F(HILTestResultReportingTest, WritesTraceableResultArtifacts) {
    ap::test::HILResultReportingConfig config;
    config.output_directory = output_directory_.string();
    config.software_version = "test build";
    config.hardware_configuration = "simulated hil";

    ap::test::HILTestResultReporter reporter;
    ASSERT_TRUE(reporter.initialize(config));

    ap::test::HILTestResultRecord record;
    record.run_id = "HIL_RESULT_REPORTING_TEST";
    record.test_case_id = "HIL_VR_CERTIFICATION_001";
    record.test_name = "HIL verification result reporting";
    record.description = "Checks durable HIL evidence output";
    record.requirement_ids = {
        "VR-FCC-01", "VR-FCC-03", "VR-FCC-04", "VR-FEP-01", "VR-FEP-04", "VR-SIF-01"
    };
    record.started_at = std::chrono::system_clock::now();
    record.ended_at = record.started_at + std::chrono::milliseconds(120);

    auto& results = record.results;
    results.test_passed = true;
    results.actual_duration_sec = 0.12;
    results.total_cycles = 6;
    results.fcc_samples = 6;
    results.min_loop_latency_ms = 1.1;
    results.max_loop_latency_ms = 2.4;
    results.avg_loop_latency_ms = 1.7;
    results.max_fcc_execution_time_ms = 2.1;
    results.avg_fcc_execution_time_ms = 1.4;
    results.sensor_faults_injected = 3;
    results.sensor_faults_detected = 3;
    results.fault_detection_time_ms = 36.0;
    results.channel_failovers_injected = 2;
    results.channel_failovers_successful = 2;
    results.max_failover_transient_deg = 1.2;
    results.envelope_protection_triggered = true;
    results.max_fep_response_time_ms = 86.0;
    results.functional_modes_tested = 4;
    results.functional_modes_passed = 4;
    results.normal_operation_validated = true;
    results.fault_operation_validated = true;

    ASSERT_TRUE(reporter.record(record));

    const auto result_path = output_directory_ /
        "HIL_VR_CERTIFICATION_001_HIL_RESULT_REPORTING_TEST.json";
    EXPECT_TRUE(std::filesystem::exists(result_path));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "Test.xml"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "hil_performance_data.csv"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "hil_do178c_evidence.txt"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "fault_compliance_report.txt"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "LastTest.log"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "manifest.json"));
    EXPECT_TRUE(std::filesystem::exists(output_directory_ / "results.jsonl"));

    const std::string json = readFile(result_path);
    EXPECT_NE(json.find("\"status\": \"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-FCC-01\",\"status\":\"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-FCC-03\",\"status\":\"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-FCC-04\",\"status\":\"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-FEP-01\",\"status\":\"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-FEP-04\",\"status\":\"PASS\""), std::string::npos);
    EXPECT_NE(json.find("\"id\":\"VR-SIF-01\",\"status\":\"PASS\""), std::string::npos);

    const std::string xml = readFile(output_directory_ / "Test.xml");
    EXPECT_NE(xml.find("<testsuite"), std::string::npos);
    EXPECT_NE(xml.find("<testcase"), std::string::npos);
    EXPECT_EQ(xml.find("<failure"), std::string::npos);

    const std::string csv = readFile(output_directory_ / "hil_performance_data.csv");
    EXPECT_NE(csv.find("run_id,test_case_id,status"), std::string::npos);
    EXPECT_NE(csv.find("HIL_RESULT_REPORTING_TEST,HIL_VR_CERTIFICATION_001,PASS"), std::string::npos);

    const std::string evidence = readFile(output_directory_ / "hil_do178c_evidence.txt");
    EXPECT_NE(evidence.find("VR-FCC-01"), std::string::npos);
    EXPECT_NE(evidence.find("VR-SIF-01"), std::string::npos);

    const std::string fault_report = readFile(output_directory_ / "fault_compliance_report.txt");
    EXPECT_NE(fault_report.find("Sensor Fault Status: PASS"), std::string::npos);
    EXPECT_NE(fault_report.find("Channel Failover Status: PASS"), std::string::npos);
}

TEST_F(HILTestResultReportingTest, BankResponseWaitsForTheModelToAcceptTheCommand) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01");
    ap::test::HILTestConfig config;
    config.enable_logging = false;
    config.enable_cpu_monitoring = false;
    config.enable_result_reporting = false;

    auto fep = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(fep->initialize(), ap::StatusCode::OK);
    auto aircraft = ap::test::HILTestUtils::createStandardAircraft();
    ASSERT_TRUE(aircraft->initialize());
    ap::test::AircraftModelState initial;
    initial.roll = 40.0;
    aircraft->setState(initial);

    ap::test::HILTestFramework framework;
    framework.addFlightEnvelopeProtection(fep);
    framework.setAircraftDynamicsModel(aircraft);
    ASSERT_TRUE(framework.initialize(config));
    framework.executeSystemCycle();
    constexpr auto bank = static_cast<size_t>(ap::LimitType::MAX_BANK_ANGLE);
    const auto pending = fep->getInterventionTimingEvidence().latest_by_limit[bank];
    ASSERT_TRUE(pending.active);
    EXPECT_FALSE(pending.delivered);
    EXPECT_EQ(pending.detected_at, framework.getCurrentAircraftState().oldest_contributing_sample);
    EXPECT_LT(framework.getCurrentControlCommands().aileron, 0.0);
    EXPECT_EQ(framework.getSafetyInterventionCount(), 0);

    const auto next_cycle = std::chrono::steady_clock::now();
    framework.executeSystemCycle();
    const auto delivered = fep->getInterventionTimingEvidence().latest_by_limit[bank];
    ASSERT_TRUE(delivered.delivered);
    EXPECT_EQ(delivered.event_id, pending.event_id);
    EXPECT_GE(delivered.delivered_at, next_cycle);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        delivered.delivered_at - pending.detected_at).count();
    EXPECT_DOUBLE_EQ(delivered.response_time_ms, elapsed_ms);
    EXPECT_LE(delivered.response_time_ms, config.max_fep_response_time_ms);
    EXPECT_GE(framework.getSafetyInterventionCount(), 1);
}

TEST_F(HILTestResultReportingTest, MissingAircraftReceiptFailsTheInterventionDeadline) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01");
    ap::test::HILTestConfig config;
    config.enable_logging = false;
    config.enable_cpu_monitoring = false;
    config.enable_result_reporting = false;
    config.max_test_duration_sec = 1.0;

    auto fep = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(fep->initialize(), ap::StatusCode::OK);
    auto air = std::make_shared<ap::test::MockAirDataSensor>();
    ASSERT_EQ(air->initialize(), ap::StatusCode::OK);
    air->setAirspeed(355.0);
    air->setAltitude(10000.0);
    ap::test::HILTestFramework framework;
    framework.addAirDataSensors({air});
    framework.addFlightEnvelopeProtection(fep);
    // Leave the aircraft disconnected so every delivery attempt is rejected.
    const auto results = framework.runTest(config, {}, [&] {
        return fep->getInterventionTimingEvidence().timing_violations > 0;
    }, {});
    const auto evidence = fep->getInterventionTimingEvidence();
    EXPECT_GT(evidence.failed_delivery_attempts, 0U);
    EXPECT_EQ(evidence.delivered_events, 0U);
    EXPECT_FALSE(results.envelope_protection_triggered);
    EXPECT_FALSE(results.test_passed);
    EXPECT_GT(results.fep_timing_violations, 0);
    EXPECT_FALSE(results.error_messages.empty());
}

TEST_F(HILTestResultReportingTest, FrameworkPersistsDirectRunResult) {
    ap::test::HILTestConfig config;
    config.enable_logging = false;
    config.enable_cpu_monitoring = false;
    config.result_directory = output_directory_.string();
    config.test_name = "direct_hil_test";
    config.max_test_duration_sec = 1.0;

    ap::test::HILTestFramework framework;
    const ap::test::HILTestResults results = framework.runTest(
        config,
        []() {},
        []() { return true; },
        [](ap::test::HILTestResults&) {});

    ASSERT_TRUE(results.test_passed);

    bool result_found = false;
    for (const auto& entry : std::filesystem::directory_iterator(output_directory_)) {
        if (entry.path().filename().string().find("direct_hil_test_") == 0 &&
            entry.path().extension() == ".json") {
            result_found = true;
            break;
        }
    }
    EXPECT_TRUE(result_found);
    framework.shutdown();
}

}
