/**
 * @file fcc_flight_test_certification_test.cpp
 * @brief Unit tests for FCC Flight Test Certification Framework
 *
 * Tests verification of VR-FCC-01 through VR-FCC-05 using actual flight test
 * data integration rather than HIL simulation alone.
 */

#include <gtest/gtest.h>
#include "fcc_flight_test_certification.h"
#include "airborne_telemetry_acquisition.h"
#include "flight_data_recorder_acquisition.h"
#include <memory>
#include <chrono>

using namespace ap::certification;
using namespace ap::flight_test;

class FCCFlightTestCertificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = createCertificationManager();

        FCCFlightTestCertificationConfig config;
        config.test_campaign_id = "TEST-2026-001";
        config.aircraft_type = "TEST-AIRCRAFT";
        config.software_part_number = "PN-12345";
        config.software_version = "1.0.0";
        config.required_cycle_time_ms = 20.0;
        config.required_latency_ms = 40.0;
        config.max_fault_detection_time_ms = 200.0;
        config.max_failover_transient_deg = 2.0;
        config.altitude_hold_tolerance_ft = 50.0;
        config.heading_hold_tolerance_deg = 2.0;
        config.required_mcdc_coverage_percent = 100.0;
        config.min_hil_correlation_score = 0.90;
        config.output_directory = "/tmp/fcc_cert_test";

        ASSERT_EQ(manager_->initialize(config), StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (manager_) {
            manager_->shutdown();
        }
    }

    FlightTestExecution createTestExecution(const std::string& id, bool with_timing_data = true) {
        FlightTestExecution execution;
        execution.execution_id = id;
        execution.flight_number = "FLT-001";
        execution.aircraft_registration = "N12345";
        execution.execution_time = std::chrono::system_clock::now();
        execution.test_pilot = "Test Pilot";
        execution.test_engineer = "Test Engineer";
        execution.test_completed = true;
        execution.data_source_type = FlightTestExecution::DataSourceType::REALTIME_TELEMETRY;

        // Create test telemetry frames with timing data
        if (with_timing_data) {
            for (int i = 0; i < 100; ++i) {
                TelemetryFrame frame;
                frame.frame_id = i;
                frame.timestamp = std::chrono::system_clock::now();
                frame.elapsed_time_sec = i * 0.02;  // 50 Hz
                frame.frame_valid = true;

                // Set timing data
                frame.timing.fcc_cycle_time_ms = 15.0 + (i % 5) * 0.5;  // 15-17ms
                frame.timing.sensor_pipeline_latency_ms = 30.0 + (i % 3) * 2.0;

                // Set flight data
                frame.flight_data.altitude_ft = 20000 + (i % 10) * 5;
                frame.flight_data.airspeed_kias = 250;
                frame.flight_data.angle_of_attack_deg = 3.0;

                // Set autopilot data
                frame.autopilot.engaged = true;
                frame.autopilot.active_mode = "ALT_HOLD";
                frame.autopilot.commanded_altitude_ft = 20000;
                frame.autopilot.commanded_heading_deg = 090;
                frame.autopilot.fcc_primary_active = true;

                // Set attitude
                frame.attitude.pitch_deg = 2.0;
                frame.attitude.roll_deg = 0.0;
                frame.attitude.heading_deg = 090 + (i % 3) * 0.5;

                execution.telemetry_data.push_back(frame);
            }
        }

        // Set test point
        execution.test_point.test_point_id = "FTP-TEST-001";
        execution.test_point.requirement_ids = {"VR-FCC-01", "VR-FCC-03"};

        return execution;
    }

    std::unique_ptr<FCCFlightTestCertificationManager> manager_;
};

// Test initialization
TEST_F(FCCFlightTestCertificationTest, InitializationSucceeds) {
    auto progress = manager_->getProgress();
    EXPECT_GE(progress.test_points_remaining, 0);
}

// Test test point registration
TEST_F(FCCFlightTestCertificationTest, TestPointRegistration) {
    FlightTestPoint point;
    point.test_point_id = "FTP-NEW-001";
    point.test_card_number = "TC-NEW-001";
    point.requirement_ids = {"VR-FCC-01"};
    point.conditions.altitude_ft_min = 10000;
    point.conditions.altitude_ft_max = 20000;

    EXPECT_EQ(manager_->registerTestPoint(point), StatusCode::SUCCESS);

    auto points = manager_->getTestPoints();
    bool found = false;
    for (const auto& p : points) {
        if (p.test_point_id == "FTP-NEW-001") {
            found = true;
            break;
        }
    }
    EXPECT_TRUE(found);
}

// Test execution recording
TEST_F(FCCFlightTestCertificationTest, TestExecutionRecording) {
    auto execution = createTestExecution("EXEC-001");
    EXPECT_EQ(manager_->recordTestExecution(execution), StatusCode::SUCCESS);
}

// Test VR-FCC-01 verification
TEST_F(FCCFlightTestCertificationTest, VerifyVRFCC01_TimingAndPerformance) {
    auto execution = createTestExecution("EXEC-VR01-001");
    manager_->recordTestExecution(execution);

    auto result = manager_->verifyVRFCC01({"EXEC-VR01-001"});

    EXPECT_EQ(result.requirement_id, "VR-FCC-01");
    EXPECT_TRUE(result.timing_results.timing_validated);
    EXPECT_LE(result.timing_results.worst_case_cycle_time_ms, 20.0);
    EXPECT_TRUE(result.timing_results.meets_requirement);
    EXPECT_EQ(result.status, FlightTestVerificationResult::Status::PASSED);
}

// Test VR-FCC-01 failure case
TEST_F(FCCFlightTestCertificationTest, VerifyVRFCC01_TimingFailure) {
    auto execution = createTestExecution("EXEC-VR01-002", false);

    // Add frames with timing violations
    for (int i = 0; i < 100; ++i) {
        TelemetryFrame frame;
        frame.frame_id = i;
        frame.timing.fcc_cycle_time_ms = 22.0;  // Exceeds 20ms requirement
        frame.timing.sensor_pipeline_latency_ms = 35.0;
        frame.autopilot.engaged = true;
        frame.autopilot.commanded_altitude_ft = 20000;
        frame.flight_data.altitude_ft = 20000;
        frame.attitude.heading_deg = 90;
        frame.autopilot.commanded_heading_deg = 90;
        execution.telemetry_data.push_back(frame);
    }

    manager_->recordTestExecution(execution);

    auto result = manager_->verifyVRFCC01({"EXEC-VR01-002"});

    EXPECT_GT(result.timing_results.worst_case_cycle_time_ms, 20.0);
    EXPECT_FALSE(result.timing_results.meets_requirement);
}

// Test VR-FCC-03 verification
TEST_F(FCCFlightTestCertificationTest, VerifyVRFCC03_CycleTime) {
    auto execution = createTestExecution("EXEC-VR03-001");
    manager_->recordTestExecution(execution);

    auto result = manager_->verifyVRFCC03({"EXEC-VR03-001"});

    EXPECT_EQ(result.requirement_id, "VR-FCC-03");
    EXPECT_TRUE(result.timing_results.timing_validated);
    EXPECT_LE(result.timing_results.worst_case_cycle_time_ms, 20.0);
    EXPECT_EQ(result.timing_results.timing_violations_observed, 0);
    EXPECT_EQ(result.status, FlightTestVerificationResult::Status::PASSED);
}

// Test VR-FCC-04 verification
TEST_F(FCCFlightTestCertificationTest, VerifyVRFCC04_FaultInjection) {
    auto execution = createTestExecution("EXEC-VR04-001");

    // Add fault injection events to telemetry
    for (auto& frame : execution.telemetry_data) {
        if (frame.frame_id >= 40 && frame.frame_id < 60) {
            // Simulate fault injection window
            frame.autopilot.fcc_status_word |= 0x0100;  // Fault injected
            frame.autopilot.fcc_status_word |= 0x0200;  // Fault detected
        }
    }

    manager_->recordTestExecution(execution);

    auto result = manager_->verifyVRFCC04({"EXEC-VR04-001"});

    EXPECT_EQ(result.requirement_id, "VR-FCC-04");
    EXPECT_TRUE(result.fault_detection_results.fault_detection_validated);
    EXPECT_GT(result.fault_detection_results.faults_injected, 0);
    EXPECT_EQ(result.fault_detection_results.detection_rate_percent, 100.0);
}

// Test VR-FCC-05 verification with traceability
TEST_F(FCCFlightTestCertificationTest, VerifyVRFCC05_Traceability) {
    // Create a simple RTM file
    std::string rtm_path = "/tmp/test_rtm.csv";
    std::ofstream rtm(rtm_path);
    rtm << "requirement_id,test_case_id,status\n";
    rtm << "FR-FCC-01,TC-001,PASS\n";
    rtm << "FR-FCC-02,TC-002,PASS\n";
    rtm << "FR-FCC-03,TC-003,PASS\n";
    rtm.close();

    auto result = manager_->verifyVRFCC05(rtm_path);

    EXPECT_EQ(result.requirement_id, "VR-FCC-05");
    EXPECT_TRUE(result.traceability_results.traceability_validated);
    EXPECT_TRUE(result.traceability_results.bidirectional_trace_complete);
    EXPECT_EQ(result.status, FlightTestVerificationResult::Status::PASSED);

    // Clean up
    std::remove(rtm_path.c_str());
}

// Test HIL correlation
TEST_F(FCCFlightTestCertificationTest, HILCorrelation) {
    auto execution = createTestExecution("EXEC-CORR-001");
    manager_->recordTestExecution(execution);

    auto correlation = manager_->correlateWithHIL("EXEC-CORR-001", "HIL-TEST-001");

    EXPECT_EQ(correlation.flight_test_id, "EXEC-CORR-001");
    EXPECT_EQ(correlation.hil_test_id, "HIL-TEST-001");
    EXPECT_GE(correlation.metrics.overall_correlation, 0.0);
    EXPECT_LE(correlation.metrics.overall_correlation, 1.0);
}

// Test batch correlation
TEST_F(FCCFlightTestCertificationTest, BatchCorrelation) {
    auto exec1 = createTestExecution("EXEC-BATCH-001");
    auto exec2 = createTestExecution("EXEC-BATCH-002");
    manager_->recordTestExecution(exec1);
    manager_->recordTestExecution(exec2);

    std::vector<std::pair<std::string, std::string>> pairs = {
        {"EXEC-BATCH-001", "HIL-001"},
        {"EXEC-BATCH-002", "HIL-002"}
    };

    auto correlations = manager_->performBatchCorrelation(pairs);

    EXPECT_EQ(correlations.size(), 2);
}

// Test evidence package generation
TEST_F(FCCFlightTestCertificationTest, EvidencePackageGeneration) {
    // Perform some verifications first
    auto execution = createTestExecution("EXEC-PKG-001");
    manager_->recordTestExecution(execution);
    manager_->verifyVRFCC01({"EXEC-PKG-001"});
    manager_->verifyVRFCC03({"EXEC-PKG-001"});

    auto package = manager_->generateEvidencePackage();

    EXPECT_FALSE(package.package_id.empty());
    EXPECT_EQ(package.aircraft_type, "TEST-AIRCRAFT");
    EXPECT_GT(package.requirements_summary.requirements_verified, 0);
}

// Test compliance matrix generation
TEST_F(FCCFlightTestCertificationTest, ComplianceMatrixGeneration) {
    auto execution = createTestExecution("EXEC-MATRIX-001");
    manager_->recordTestExecution(execution);
    manager_->verifyVRFCC01({"EXEC-MATRIX-001"});

    std::string matrix_path = "/tmp/compliance_matrix.csv";
    auto status = manager_->generateComplianceMatrix(matrix_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify file exists and has content
    std::ifstream file(matrix_path);
    EXPECT_TRUE(file.is_open());
    std::string line;
    std::getline(file, line);
    EXPECT_FALSE(line.empty());
    file.close();

    std::remove(matrix_path.c_str());
}

// Test progress tracking
TEST_F(FCCFlightTestCertificationTest, ProgressTracking) {
    auto progress1 = manager_->getProgress();
    EXPECT_EQ(progress1.test_points_completed, 0);

    auto execution = createTestExecution("EXEC-PROG-001");
    manager_->recordTestExecution(execution);

    auto progress2 = manager_->getProgress();
    EXPECT_EQ(progress2.test_points_completed, 1);

    manager_->verifyVRFCC01({"EXEC-PROG-001"});

    auto progress3 = manager_->getProgress();
    EXPECT_GT(progress3.verifications_complete, progress1.verifications_complete);
}

// Test multiple execution aggregation
TEST_F(FCCFlightTestCertificationTest, MultipleExecutionAggregation) {
    std::vector<std::string> exec_ids;

    for (int i = 0; i < 5; ++i) {
        auto execution = createTestExecution("EXEC-AGG-" + std::to_string(i));
        manager_->recordTestExecution(execution);
        exec_ids.push_back(execution.execution_id);
    }

    auto result = manager_->verifyVRFCC01(exec_ids);

    EXPECT_EQ(result.data_file_paths.size(), 5);
    EXPECT_TRUE(result.timing_results.timing_validated);
}

// Test standard requirement definitions
TEST_F(FCCFlightTestCertificationTest, StandardRequirementDefinitions) {
    auto requirements = StandardFCCVerificationRequirements::getAllRequirements();

    EXPECT_EQ(requirements.size(), 5);

    for (const auto& req : requirements) {
        EXPECT_FALSE(req.requirement_id.empty());
        EXPECT_FALSE(req.description.empty());
        EXPECT_FALSE(req.verification_method.empty());
    }
}

// Test standard test points
TEST_F(FCCFlightTestCertificationTest, StandardTestPoints) {
    auto test_points = StandardFCCVerificationRequirements::getRequiredTestPoints();

    EXPECT_GE(test_points.size(), 3);

    for (const auto& point : test_points) {
        EXPECT_FALSE(point.test_point_id.empty());
        EXPECT_FALSE(point.requirement_ids.empty());
    }
}

// Integration test with telemetry acquisition
TEST_F(FCCFlightTestCertificationTest, TelemetryIntegration) {
    auto telemetry = createTelemetryAcquisition();

    TelemetryAcquisitionConfig telem_config;
    telem_config.frame_rate_hz = 50.0;
    telem_config.recording_directory = "/tmp/telem_test";
    telem_config.aircraft_registration = "N12345";

    EXPECT_EQ(telemetry->initialize(telem_config), StatusCode::SUCCESS);

    // Start acquisition
    EXPECT_EQ(telemetry->startAcquisition("TEST-001", "FLT-001"), StatusCode::SUCCESS);

    // Simulate some acquisition time
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Stop acquisition
    EXPECT_EQ(telemetry->stopAcquisition(), StatusCode::SUCCESS);

    auto stats = telemetry->getStatistics();
    EXPECT_GE(stats.frames_acquired, 0);

    telemetry->shutdown();
}

// Integration test with FDR acquisition
TEST_F(FCCFlightTestCertificationTest, FDRAcquisition) {
    auto fdr = createFDRAcquisition();

    FDRAcquisitionConfig fdr_config;
    fdr_config.expected_format = FDRDataFormat::ARINC_717;
    fdr_config.validate_sync_words = true;

    EXPECT_EQ(fdr->initialize(fdr_config), StatusCode::SUCCESS);

    auto params = fdr->getAvailableParameters();
    EXPECT_GT(params.size(), 0);

    // Verify mandatory parameters are registered
    bool has_altitude = false;
    bool has_airspeed = false;
    for (const auto& p : params) {
        if (p.name == "ALTITUDE_BARO") has_altitude = true;
        if (p.name == "AIRSPEED") has_airspeed = true;
    }
    EXPECT_TRUE(has_altitude);
    EXPECT_TRUE(has_airspeed);

    fdr->shutdown();
}

// Test certification readiness assessment
TEST_F(FCCFlightTestCertificationTest, CertificationReadinessAssessment) {
    // Complete all verifications
    auto execution = createTestExecution("EXEC-READY-001");
    manager_->recordTestExecution(execution);

    manager_->verifyVRFCC01({"EXEC-READY-001"});
    manager_->verifyVRFCC03({"EXEC-READY-001"});

    // Create RTM for VR-FCC-05
    std::string rtm_path = "/tmp/ready_rtm.csv";
    std::ofstream rtm(rtm_path);
    rtm << "FR-FCC-01,TC-001\n";
    rtm.close();
    manager_->verifyVRFCC05(rtm_path);
    std::remove(rtm_path.c_str());

    auto package = manager_->generateEvidencePackage();

    EXPECT_GT(package.requirements_summary.requirements_verified, 0);
    EXPECT_FALSE(package.certification_statement.empty());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
