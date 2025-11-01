#include <gtest/gtest.h>
#include "environmental_qualification_testing.h"
#include <memory>
#include <chrono>

using namespace ap;

class EnvironmentalQualificationTestingTest : public ::testing::Test {
protected:
    void SetUp() override {
        eqt_ = std::make_unique<EnvironmentalQualificationTesting>();

        // Configure test suite
        config_.test_suite_id = "ENV-QUAL-TEST-001";
        config_.aircraft_type = "Test Aircraft";
        config_.system_configuration = "Autopilot System";
        config_.software_version = "v1.0.0";
        config_.hardware_version = "hw1.0";

        config_.categories_to_test = {
            EnvironmentalTestCategory::TEMPERATURE_ALTITUDE,
            EnvironmentalTestCategory::VIBRATION,
            EnvironmentalTestCategory::RADIO_FREQUENCY_SUSCEPTIBILITY
        };

        config_.severity_levels = {
            EnvironmentalSeverityLevel::CATEGORY_A,
            EnvironmentalSeverityLevel::CATEGORY_B
        };

        config_.perform_extended_duration_tests = false;
        config_.test_combined_environments = false;
        config_.max_acceptable_timing_degradation_percent = 10.0;
        config_.max_acceptable_error_rate = 0.001;
        config_.max_acceptable_functional_errors = 0;
        config_.require_zero_safety_violations = true;
        config_.generate_certification_package = true;
        config_.require_witness_signatures = false;

        ASSERT_EQ(eqt_->configureTestSuite(config_), StatusCode::OK);
    }

    void TearDown() override {
        eqt_.reset();
    }

    // Mock system under test
    void mockSystemUnderTest(const EnvironmentalTestMeasurement& measurement) {
        // Simulate system behavior under environmental stress
        // In real testing, this would be the actual autopilot system
    }

    std::unique_ptr<EnvironmentalQualificationTesting> eqt_;
    EnvironmentalTestSuiteConfig config_;
};

TEST_F(EnvironmentalQualificationTestingTest, ConfigurationTest) {
    const auto& config = eqt_->getConfiguration();

    EXPECT_EQ(config.test_suite_id, "ENV-QUAL-TEST-001");
    EXPECT_EQ(config.aircraft_type, "Test Aircraft");
    EXPECT_EQ(config.categories_to_test.size(), 3);
    EXPECT_EQ(config.severity_levels.size(), 2);
}

TEST_F(EnvironmentalQualificationTestingTest, TemperatureProfileCreation) {
    auto profile_a = TemperatureTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    EXPECT_EQ(profile_a.low_operating_temp_c, -55.0);
    EXPECT_EQ(profile_a.high_operating_temp_c, 70.0);
    EXPECT_EQ(profile_a.low_storage_temp_c, -65.0);
    EXPECT_EQ(profile_a.high_storage_temp_c, 85.0);

    auto profile_b = TemperatureTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_B);

    EXPECT_EQ(profile_b.low_operating_temp_c, -45.0);
    EXPECT_EQ(profile_b.high_operating_temp_c, 70.0);
}

TEST_F(EnvironmentalQualificationTestingTest, AltitudeProfileCreation) {
    auto profile_a = AltitudeTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    EXPECT_EQ(profile_a.max_pressure_altitude_ft, 55000.0);
    EXPECT_EQ(profile_a.min_pressure_altitude_ft, 0.0);

    auto profile_b = AltitudeTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_B);

    EXPECT_EQ(profile_b.max_pressure_altitude_ft, 50000.0);
}

TEST_F(EnvironmentalQualificationTestingTest, VibrationProfileCreation) {
    auto profile_a = VibrationTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    EXPECT_EQ(profile_a.amplitude_g_rms, 5.0);
    EXPECT_EQ(profile_a.frequency_min_hz, 10.0);
    EXPECT_EQ(profile_a.frequency_max_hz, 2000.0);
    EXPECT_FALSE(profile_a.sine_wave); // Random vibration
}

TEST_F(EnvironmentalQualificationTestingTest, ShockProfileCreation) {
    auto profile_a = ShockTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    EXPECT_EQ(profile_a.peak_acceleration_g, 20.0);
    EXPECT_EQ(profile_a.pulse_duration_ms, 6.0);
    EXPECT_EQ(profile_a.shocks_per_axis, 3);
}

TEST_F(EnvironmentalQualificationTestingTest, EMIProfileCreation) {
    auto profile = EMITestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    EXPECT_EQ(profile.field_strength_v_per_m, 200.0);
    EXPECT_EQ(profile.frequency_min_mhz, 0.1);
    EXPECT_EQ(profile.frequency_max_mhz, 18000.0);
    EXPECT_FALSE(profile.test_standards.empty());
}

TEST_F(EnvironmentalQualificationTestingTest, TemperatureTestExecution) {
    TemperatureTestProfile profile;
    profile.low_operating_temp_c = -40.0;
    profile.high_operating_temp_c = 60.0;
    profile.ramp_rate_c_per_min = 10.0;
    profile.soak_duration_minutes = 1.0; // Short duration for testing
    profile.thermal_cycle_count = 1;

    auto result = eqt_->executeTemperatureTest(
        profile,
        [this](const EnvironmentalTestMeasurement& m) {
            mockSystemUnderTest(m);
        });

    EXPECT_GT(result.measurements.size(), 0);
    EXPECT_GT(result.duration.count(), 0);

    // Verify temperature range was covered
    bool found_low = false;
    bool found_high = false;
    for (const auto& m : result.measurements) {
        if (m.temperature_c <= -39.0) found_low = true;
        if (m.temperature_c >= 59.0) found_high = true;
    }
    EXPECT_TRUE(found_low);
    EXPECT_TRUE(found_high);
}

TEST_F(EnvironmentalQualificationTestingTest, AltitudeTestExecution) {
    AltitudeTestProfile profile;
    profile.min_pressure_altitude_ft = 0.0;
    profile.max_pressure_altitude_ft = 10000.0; // Reduced for testing
    profile.soak_duration_minutes = 0.5; // Short duration
    profile.altitude_cycle_count = 1;
    profile.rapid_decompression_rate_ft_per_sec = 1000.0;

    auto result = eqt_->executeAltitudeTest(
        profile,
        [this](const EnvironmentalTestMeasurement& m) {
            mockSystemUnderTest(m);
        });

    EXPECT_GT(result.measurements.size(), 0);

    // Verify altitude range was covered
    bool found_ground = false;
    bool found_altitude = false;
    for (const auto& m : result.measurements) {
        if (m.pressure_altitude_ft < 100.0) found_ground = true;
        if (m.pressure_altitude_ft >= 9900.0) found_altitude = true;
    }
    EXPECT_TRUE(found_ground);
    EXPECT_TRUE(found_altitude);
}

TEST_F(EnvironmentalQualificationTestingTest, VibrationTestExecution) {
    VibrationTestProfile profile;
    profile.frequency_min_hz = 10.0;
    profile.frequency_max_hz = 100.0; // Reduced range for testing
    profile.amplitude_g_rms = 2.0;
    profile.duration_minutes_per_axis = 0.1; // Very short for testing
    profile.resonant_frequencies = {50.0}; // One resonant frequency
    profile.sine_wave = false;

    auto result = eqt_->executeVibrationTest(
        profile,
        [this](const EnvironmentalTestMeasurement& m) {
            mockSystemUnderTest(m);
        });

    EXPECT_GT(result.measurements.size(), 0);

    // Verify vibration was applied
    bool found_vibration = false;
    for (const auto& m : result.measurements) {
        if (m.vibration_g_rms > 0.0) found_vibration = true;
    }
    EXPECT_TRUE(found_vibration);
}

TEST_F(EnvironmentalQualificationTestingTest, EMITestExecution) {
    EMITestProfile profile;
    profile.frequency_min_mhz = 1.0;
    profile.frequency_max_mhz = 10.0; // Reduced range for testing
    profile.field_strength_v_per_m = 100.0;
    profile.modulation_percent = 80.0;
    profile.modulation_frequency_hz = 1000.0;

    auto result = eqt_->executeEMITest(
        profile,
        [this](const EnvironmentalTestMeasurement& m) {
            mockSystemUnderTest(m);
        });

    EXPECT_GT(result.measurements.size(), 0);

    // Verify EMI field was applied
    bool found_emi = false;
    for (const auto& m : result.measurements) {
        if (m.emi_field_strength_v_per_m > 0.0) found_emi = true;
    }
    EXPECT_TRUE(found_emi);
}

TEST_F(EnvironmentalQualificationTestingTest, PerformanceEvaluation) {
    std::vector<EnvironmentalTestMeasurement> measurements;

    // Create sample measurements
    for (int i = 0; i < 100; ++i) {
        EnvironmentalTestMeasurement m;
        m.timestamp = std::chrono::steady_clock::now();
        m.software_operational = true;
        m.cycle_time_ms = 20.0; // Nominal 50Hz
        m.cpu_load_percent = 60.0;
        m.memory_used_percent = 45.0;
        m.error_count = 0;
        m.fep_operational = true;
        m.sps_operational = true;
        m.sensor_fusion_operational = true;
        measurements.push_back(m);
    }

    auto performance = eqt_->evaluatePerformance(measurements);

    EXPECT_EQ(performance.total_test_cycles, 100);
    EXPECT_EQ(performance.successful_cycles, 100);
    EXPECT_EQ(performance.functional_errors, 0);
    EXPECT_NEAR(performance.measured_cycle_time_ms, 20.0, 0.1);
    EXPECT_TRUE(performance.timing_requirements_met);
    EXPECT_TRUE(performance.safety_monitors_functional);
    EXPECT_TRUE(performance.performance_acceptable);
}

TEST_F(EnvironmentalQualificationTestingTest, PerformanceRequirementsCheck) {
    SoftwareEnvironmentalPerformance good_performance;
    good_performance.timing_requirements_met = true;
    good_performance.safety_monitors_functional = true;
    good_performance.performance_acceptable = true;
    good_performance.functional_errors = 0;

    EXPECT_TRUE(eqt_->meetsPerformanceRequirements(good_performance));

    SoftwareEnvironmentalPerformance bad_performance;
    bad_performance.timing_requirements_met = false;
    bad_performance.safety_monitors_functional = true;
    bad_performance.performance_acceptable = false;
    bad_performance.functional_errors = 5;

    EXPECT_FALSE(eqt_->meetsPerformanceRequirements(bad_performance));
}

TEST_F(EnvironmentalQualificationTestingTest, CertificationPackageGeneration) {
    std::vector<EnvironmentalTestResult> test_results;

    // Create sample test results
    for (int i = 0; i < 3; ++i) {
        EnvironmentalTestResult result;
        result.test_passed = true;
        result.functional_test_passed = true;
        result.timing_test_passed = true;
        result.safety_test_passed = true;
        result.performance_test_passed = true;
        result.do160g_compliant = true;
        result.do178c_compliant = true;
        result.arp4754a_compliant = true;

        result.test_conditions.category =
            static_cast<EnvironmentalTestCategory>(i);

        test_results.push_back(result);
    }

    auto package = eqt_->generateCertificationPackage(test_results);

    EXPECT_EQ(package.total_tests_performed, 3);
    EXPECT_EQ(package.tests_passed, 3);
    EXPECT_EQ(package.tests_failed, 0);
    EXPECT_EQ(package.pass_rate_percent, 100.0);
    EXPECT_TRUE(package.all_do160g_tests_passed);
    EXPECT_TRUE(package.all_do178c_requirements_met);
    EXPECT_TRUE(package.all_arp4754a_requirements_met);
    EXPECT_TRUE(package.certification_ready);
    EXPECT_FALSE(package.package_id.empty());
}

TEST_F(EnvironmentalQualificationTestingTest, DO160GComplianceValidation) {
    std::vector<EnvironmentalTestResult> passing_results;

    for (int i = 0; i < 3; ++i) {
        EnvironmentalTestResult result;
        result.test_passed = true;
        result.do160g_compliant = true;
        passing_results.push_back(result);
    }

    EXPECT_TRUE(eqt_->validateDO160GCompliance(passing_results));

    std::vector<EnvironmentalTestResult> failing_results = passing_results;
    failing_results[1].do160g_compliant = false;

    EXPECT_FALSE(eqt_->validateDO160GCompliance(failing_results));
}

TEST_F(EnvironmentalQualificationTestingTest, DO178CRequirementsValidation) {
    std::vector<EnvironmentalTestResult> passing_results;

    for (int i = 0; i < 3; ++i) {
        EnvironmentalTestResult result;
        result.test_passed = true;
        result.do178c_compliant = true;
        passing_results.push_back(result);
    }

    EXPECT_TRUE(eqt_->validateDO178CRequirements(passing_results));

    std::vector<EnvironmentalTestResult> failing_results = passing_results;
    failing_results[0].do178c_compliant = false;

    EXPECT_FALSE(eqt_->validateDO178CRequirements(failing_results));
}

TEST_F(EnvironmentalQualificationTestingTest, ARP4754ARequirementsValidation) {
    std::vector<EnvironmentalTestResult> passing_results;

    for (int i = 0; i < 3; ++i) {
        EnvironmentalTestResult result;
        result.test_passed = true;
        result.arp4754a_compliant = true;
        passing_results.push_back(result);
    }

    EXPECT_TRUE(eqt_->validateARP4754ARequirements(passing_results));

    std::vector<EnvironmentalTestResult> failing_results = passing_results;
    failing_results[2].arp4754a_compliant = false;

    EXPECT_FALSE(eqt_->validateARP4754ARequirements(failing_results));
}

TEST_F(EnvironmentalQualificationTestingTest, EnvironmentalCoverageCalculation) {
    std::vector<EnvironmentalTestResult> test_results;

    // Test 5 different categories
    for (int i = 0; i < 5; ++i) {
        EnvironmentalTestResult result;
        result.test_conditions.category =
            static_cast<EnvironmentalTestCategory>(i);
        test_results.push_back(result);
    }

    double coverage = eqt_->calculateEnvironmentalCoverage(test_results);

    // 5 out of 17 total DO-160G categories
    EXPECT_NEAR(coverage, (5.0 / 17.0) * 100.0, 0.1);
}

TEST_F(EnvironmentalQualificationTestingTest, TestHistoryManagement) {
    EXPECT_EQ(eqt_->getAllTestResults().size(), 0);

    EnvironmentalTestResult result1;
    result1.test_conditions.category = EnvironmentalTestCategory::TEMPERATURE_ALTITUDE;
    eqt_->addTestResult(result1);

    EnvironmentalTestResult result2;
    result2.test_conditions.category = EnvironmentalTestCategory::VIBRATION;
    eqt_->addTestResult(result2);

    EXPECT_EQ(eqt_->getAllTestResults().size(), 2);

    auto temp_results = eqt_->getTestResultsByCategory(
        EnvironmentalTestCategory::TEMPERATURE_ALTITUDE);
    EXPECT_EQ(temp_results.size(), 1);

    auto vibe_results = eqt_->getTestResultsByCategory(
        EnvironmentalTestCategory::VIBRATION);
    EXPECT_EQ(vibe_results.size(), 1);

    eqt_->clearTestHistory();
    EXPECT_EQ(eqt_->getAllTestResults().size(), 0);
}

TEST_F(EnvironmentalQualificationTestingTest, DO160GReportGeneration) {
    std::vector<EnvironmentalTestResult> test_results;

    EnvironmentalTestResult result;
    result.test_passed = true;
    result.do160g_compliant = true;
    result.test_conditions.category = EnvironmentalTestCategory::TEMPERATURE_ALTITUDE;
    result.test_conditions.test_date = std::chrono::system_clock::now();
    result.duration = std::chrono::seconds(100);

    result.performance.measured_cycle_time_ms = 20.0;
    result.performance.max_cycle_time_ms = 21.0;
    result.performance.functional_errors = 0;
    result.performance.timing_violations = 0;
    result.performance.cpu_utilization_percent = 65.0;

    test_results.push_back(result);

    std::string output_file = "/tmp/do160g_report_test.txt";
    bool generated = eqt_->generateDO160GComplianceReport(test_results, output_file);

    EXPECT_TRUE(generated);

    // Verify file was created
    std::ifstream report(output_file);
    EXPECT_TRUE(report.is_open());
    if (report.is_open()) {
        std::string line;
        std::getline(report, line);
        EXPECT_FALSE(line.empty());
        report.close();
    }
}

TEST_F(EnvironmentalQualificationTestingTest, DO178CReportGeneration) {
    std::vector<EnvironmentalTestResult> test_results;

    EnvironmentalTestResult result;
    result.test_passed = true;
    result.do178c_compliant = true;
    test_results.push_back(result);

    std::string output_file = "/tmp/do178c_report_test.txt";
    bool generated = eqt_->generateDO178CEnvironmentalReport(test_results, output_file);

    EXPECT_TRUE(generated);

    std::ifstream report(output_file);
    EXPECT_TRUE(report.is_open());
    if (report.is_open()) {
        report.close();
    }
}

TEST_F(EnvironmentalQualificationTestingTest, ARP4754AReportGeneration) {
    std::vector<EnvironmentalTestResult> test_results;

    EnvironmentalTestResult result;
    result.test_passed = true;
    result.arp4754a_compliant = true;
    test_results.push_back(result);

    std::string output_file = "/tmp/arp4754a_report_test.txt";
    bool generated = eqt_->generateARP4754AEnvironmentalReport(test_results, output_file);

    EXPECT_TRUE(generated);

    std::ifstream report(output_file);
    EXPECT_TRUE(report.is_open());
    if (report.is_open()) {
        report.close();
    }
}

TEST_F(EnvironmentalQualificationTestingTest, TraceabilityMatrixGeneration) {
    std::vector<EnvironmentalTestResult> test_results;

    for (int i = 0; i < 3; ++i) {
        EnvironmentalTestResult result;
        result.test_passed = true;
        result.do160g_compliant = true;
        result.test_conditions.category = static_cast<EnvironmentalTestCategory>(i);
        test_results.push_back(result);
    }

    std::string output_file = "/tmp/traceability_matrix_test.csv";
    bool generated = eqt_->generateTraceabilityMatrix(test_results, output_file);

    EXPECT_TRUE(generated);

    std::ifstream matrix(output_file);
    EXPECT_TRUE(matrix.is_open());
    if (matrix.is_open()) {
        std::string header;
        std::getline(matrix, header);
        EXPECT_FALSE(header.empty());
        EXPECT_NE(header.find("Requirement ID"), std::string::npos);
        matrix.close();
    }
}

TEST_F(EnvironmentalQualificationTestingTest, CertificationEvidenceArchiving) {
    CertificationEvidencePackage package;
    package.package_id = "TEST-PKG-001";
    package.generation_date = std::chrono::system_clock::now();
    package.total_tests_performed = 10;
    package.tests_passed = 10;
    package.tests_failed = 0;
    package.pass_rate_percent = 100.0;
    package.certification_ready = true;
    package.test_report_path = "test_report.pdf";
    package.certification_report_path = "cert_report.pdf";
    package.traceability_matrix_path = "traceability.xlsx";

    std::string archive_path = "/tmp/cert_evidence_archive";
    bool archived = eqt_->archiveCertificationEvidence(package, archive_path);

    EXPECT_TRUE(archived);

    // Verify manifest was created
    std::ifstream manifest(archive_path + "/manifest.txt");
    EXPECT_TRUE(manifest.is_open());
    if (manifest.is_open()) {
        std::string line;
        std::getline(manifest, line);
        EXPECT_FALSE(line.empty());
        manifest.close();
    }
}

TEST_F(EnvironmentalQualificationTestingTest, CombinedEnvironmentTest) {
    EnvironmentalTestConditions conditions;
    conditions.category = EnvironmentalTestCategory::COMBINED_ENVIRONMENT;
    conditions.severity_level = EnvironmentalSeverityLevel::CATEGORY_A;
    conditions.combined_temperature_vibration = true;

    conditions.temperature_profile = TemperatureTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);
    conditions.vibration_profile = VibrationTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    // Reduce test duration for unit testing
    conditions.temperature_profile.high_operating_temp_c = 30.0; // Reduced range
    conditions.vibration_profile.amplitude_g_rms = 1.0;

    auto result = eqt_->executeCombinedEnvironmentTest(
        conditions,
        [this](const EnvironmentalTestMeasurement& m) {
            mockSystemUnderTest(m);
        });

    EXPECT_GT(result.measurements.size(), 0);

    // Verify both stressors were applied simultaneously
    bool found_combined = false;
    for (const auto& m : result.measurements) {
        if (m.temperature_c > 25.0 && m.vibration_g_rms > 0.0) {
            found_combined = true;
            break;
        }
    }
    EXPECT_TRUE(found_combined);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
