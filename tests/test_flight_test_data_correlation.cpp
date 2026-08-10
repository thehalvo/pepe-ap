#include "flight_test_data_correlation.h"
#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <cmath>
#include <random>

using namespace flight_test_correlation;

class FlightTestDataCorrelationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.min_correlation_for_cert = 0.90;
        config_.max_normalized_rmse = 0.10;
        config_.min_within_tolerance_pct = 95.0;
        config_.auto_align_time_series = true;
        config_.max_time_lag_sec = 2.0;

        engine_ = std::make_unique<FlightTestDataCorrelationEngine>(config_);
    }

    // Helper to generate synthetic HIL test data
    TestDataTimeSeries generateSyntheticHILData(
        const std::string& test_id,
        TestScenarioType scenario,
        double duration_sec,
        double sample_rate_hz,
        bool add_noise = false) {

        TestDataTimeSeries series;
        series.test_id = test_id;
        series.scenario_type = scenario;
        series.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;
        series.test_duration_sec = duration_sec;
        series.primary_phase = FlightPhase::CRUISE;

        // Environmental conditions
        series.avg_environment.temperature_celsius = 15.0;
        series.avg_environment.pressure_altitude_ft = 10000.0;
        series.avg_environment.density_altitude_ft = 10500.0;
        series.avg_environment.turbulence_level = 0.2;

        std::default_random_engine generator(42);
        std::normal_distribution<double> noise(0.0, 1.0);

        double dt = 1.0 / sample_rate_hz;
        for (double t = 0.0; t <= duration_sec; t += dt) {
            GenericTestDataPoint point;
            point.test_id = test_id;
            point.scenario_type = scenario;
            point.timestamp_sec = t;
            point.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;

            // Generate realistic aircraft state
            double phase = 2.0 * M_PI * 0.1 * t;  // Slow oscillation

            point.state.airspeed_kias = 250.0 + 10.0 * std::sin(phase);
            point.state.altitude_ft = 10000.0 + 50.0 * std::cos(phase);
            point.state.aoa_deg = 5.0 + 2.0 * std::sin(phase * 2.0);
            point.state.pitch_deg = 3.0 + 2.0 * std::sin(phase);
            point.state.roll_deg = 0.0 + 5.0 * std::sin(phase * 1.5);
            point.state.yaw_deg = 0.0;
            point.state.pitch_rate_dps = 2.0 * std::cos(phase);
            point.state.roll_rate_dps = 3.0 * std::cos(phase * 1.5);
            point.state.yaw_rate_dps = 0.5;
            point.state.vertical_speed_fpm = 100.0 * std::sin(phase);
            point.state.load_factor_g = 1.0 + 0.1 * std::sin(phase * 3.0);

            point.state.phase = FlightPhase::CRUISE;
            point.state.environment = series.avg_environment;

            // Add scenario-specific metrics
            if (scenario == TestScenarioType::FEP_INTERVENTION) {
                point.metrics["fep_response_time_ms"] = 150.0 + (add_noise ? noise(generator) * 10.0 : 0.0);
                point.metrics["fep_intervention_magnitude"] = 0.3;
                point.state.fep_active = true;
            } else if (scenario == TestScenarioType::SPS_WARNING_ACTIVATION) {
                point.metrics["response_time_ms"] = 120.0 + (add_noise ? noise(generator) * 8.0 : 0.0);
                point.metrics["aoa_margin_deg"] = 3.0;
                point.state.sps_active = true;
                point.state.stick_shaker_active = true;
            }

            // Add noise if requested
            if (add_noise) {
                point.state.airspeed_kias += noise(generator) * 0.5;
                point.state.altitude_ft += noise(generator) * 10.0;
                point.state.aoa_deg += noise(generator) * 0.1;
            }

            series.data_points.push_back(point);
        }

        return series;
    }

    // Helper to generate synthetic flight test data (similar to HIL but with slight differences)
    TestDataTimeSeries generateSyntheticFlightData(
        const std::string& test_id,
        TestScenarioType scenario,
        double duration_sec,
        double sample_rate_hz,
        double correlation_factor = 0.95) {

        // Start with HIL data
        auto series = generateSyntheticHILData(test_id, scenario, duration_sec, sample_rate_hz, true);
        series.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;

        std::default_random_engine generator(43);
        std::normal_distribution<double> drift(0.0, 1.0);

        // Add systematic bias and additional noise to simulate flight test differences
        for (auto& point : series.data_points) {
            point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;

            // Add small systematic bias
            point.state.airspeed_kias += 1.0 + drift(generator) * (1.0 - correlation_factor) * 2.0;
            point.state.altitude_ft += 20.0 + drift(generator) * (1.0 - correlation_factor) * 30.0;
            point.state.aoa_deg += 0.2 + drift(generator) * (1.0 - correlation_factor) * 0.3;

            // Timing variations
            if (point.metrics.count("fep_response_time_ms") > 0) {
                point.metrics["fep_response_time_ms"] += 5.0 + drift(generator) * (1.0 - correlation_factor) * 15.0;
            }
            if (point.metrics.count("response_time_ms") > 0) {
                point.metrics["response_time_ms"] += 3.0 + drift(generator) * (1.0 - correlation_factor) * 10.0;
            }
        }

        return series;
    }

    CorrelationConfig config_;
    std::unique_ptr<FlightTestDataCorrelationEngine> engine_;
};

// Test 1: Basic scenario matching
TEST_F(FlightTestDataCorrelationTest, ScenarioMatchingBasic) {
    // Generate matching HIL and flight test data
    auto hil_data = generateSyntheticHILData("HIL-001", TestScenarioType::FEP_INTERVENTION, 60.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-001", TestScenarioType::FEP_INTERVENTION, 60.0, 10.0, 0.95);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto matches = engine_->findMatchingScenarios(0.7);

    ASSERT_EQ(matches.size(), 1);
    EXPECT_EQ(matches[0].hil_test_id, "HIL-001");
    EXPECT_EQ(matches[0].flight_test_id, "FLT-001");
    EXPECT_GT(matches[0].match_score, 0.7);
}

// Test 2: High correlation scenario
TEST_F(FlightTestDataCorrelationTest, HighCorrelationScenario) {
    auto hil_data = generateSyntheticHILData("HIL-002", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-002", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.98);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto result = engine_->correlateScenarios("HIL-002", "FLT-002");

    EXPECT_GT(result.overall_correlation_score, 0.90);
    EXPECT_LT(result.overall_rmse_normalized, 0.10);
    EXPECT_TRUE(result.suitable_for_certification_credit);
    EXPECT_EQ(result.discrepancies.size(), 0);
}

// Test 3: Low correlation scenario
TEST_F(FlightTestDataCorrelationTest, LowCorrelationScenario) {
    auto hil_data = generateSyntheticHILData("HIL-003", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-003", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.60);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto result = engine_->correlateScenarios("HIL-003", "FLT-003");

    EXPECT_LT(result.overall_correlation_score, 0.90);
    EXPECT_FALSE(result.suitable_for_certification_credit);
    EXPECT_GT(result.discrepancies.size(), 0);
}

// Test 4: Parameter correlation
TEST_F(FlightTestDataCorrelationTest, ParameterCorrelation) {
    std::vector<double> hil_values = {100.0, 101.0, 102.0, 103.0, 104.0, 105.0};
    std::vector<double> flight_values = {100.5, 101.2, 102.1, 103.3, 104.0, 105.2};
    std::vector<double> timestamps = {0.0, 1.0, 2.0, 3.0, 4.0, 5.0};

    auto corr = engine_->correlateParameter("airspeed_kias", hil_values, flight_values, timestamps);

    EXPECT_GT(corr.pearson_correlation, 0.99);
    EXPECT_LT(corr.mean_absolute_error, 0.5);
    EXPECT_LT(corr.root_mean_square_error, 0.5);
    EXPECT_TRUE(corr.meets_certification_criteria);
}

// Test 5: Time series alignment
TEST_F(FlightTestDataCorrelationTest, TimeSeriesAlignment) {
    auto hil_data = generateSyntheticHILData("HIL-004", TestScenarioType::FEP_INTERVENTION, 20.0, 10.0);

    // Create flight data with time offset
    auto flight_data = generateSyntheticFlightData("FLT-004", TestScenarioType::FEP_INTERVENTION, 20.0, 10.0, 0.95);
    for (auto& point : flight_data.data_points) {
        point.timestamp_sec += 1.0;  // 1 second offset
    }

    auto alignment = engine_->alignTimeSeries(hil_data.data_points, flight_data.data_points);

    EXPECT_NEAR(alignment.time_offset_sec, -1.0, 0.2);  // Should detect the -1 second offset
    EXPECT_GT(alignment.alignment_quality, 0.8);
}

// Test 6: Batch correlation
TEST_F(FlightTestDataCorrelationTest, BatchCorrelation) {
    // Load multiple test pairs
    for (int i = 0; i < 3; ++i) {
        std::string hil_id = "HIL-00" + std::to_string(i + 5);
        std::string flt_id = "FLT-00" + std::to_string(i + 5);

        auto hil = generateSyntheticHILData(hil_id, TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
        auto flt = generateSyntheticFlightData(flt_id, TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.92);

        engine_->loadHILTestData(hil);
        engine_->loadFlightTestData(flt);
    }

    auto results = engine_->correlateAllMatches(0.7);

    EXPECT_EQ(results.size(), 3);
    for (const auto& result : results) {
        EXPECT_GT(result.overall_correlation_score, 0.85);
    }
}

// Test 7: Discrepancy detection
TEST_F(FlightTestDataCorrelationTest, DiscrepancyDetection) {
    auto hil_data = generateSyntheticHILData("HIL-007", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-007", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.65);
    for (auto& point : flight_data.data_points) {
        point.state.altitude_ft += 1500.0;
    }

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto result = engine_->correlateScenarios("HIL-007", "FLT-007");

    EXPECT_GT(result.discrepancies.size(), 0);

    // Check that discrepancies are sorted by severity
    for (size_t i = 1; i < result.discrepancies.size(); ++i) {
        EXPECT_LE(result.discrepancies[i].severity, result.discrepancies[i-1].severity);
    }

    // Verify discrepancy has recommended action
    EXPECT_FALSE(result.discrepancies[0].recommended_action.empty());
}

// Test 8: Overall statistics
TEST_F(FlightTestDataCorrelationTest, OverallStatistics) {
    // Load multiple scenarios with varying correlation quality
    auto hil1 = generateSyntheticHILData("HIL-008", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flt1 = generateSyntheticFlightData("FLT-008", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.95);

    auto hil2 = generateSyntheticHILData("HIL-009", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);
    auto flt2 = generateSyntheticFlightData("FLT-009", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.70);

    engine_->loadHILTestData(hil1);
    engine_->loadFlightTestData(flt1);
    engine_->loadHILTestData(hil2);
    engine_->loadFlightTestData(flt2);

    engine_->correlateScenarios("HIL-008", "FLT-008");
    engine_->correlateScenarios("HIL-009", "FLT-009");

    auto stats = engine_->computeOverallStatistics();

    EXPECT_EQ(stats.total_scenarios_analyzed, 2);
    EXPECT_GE(stats.scenarios_meeting_criteria, 1);
    EXPECT_GT(stats.avg_correlation_score, 0.0);
}

// Test 9: Certification report generation
TEST_F(FlightTestDataCorrelationTest, CertificationReportGeneration) {
    auto hil_data = generateSyntheticHILData("HIL-010", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-010", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.95);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);
    engine_->correlateScenarios("HIL-010", "FLT-010");

    auto report = engine_->generateCertificationReport();

    EXPECT_FALSE(report.report_id.empty());
    EXPECT_GT(report.statistics.total_scenarios_analyzed, 0);
    EXPECT_FALSE(report.certification_statement.empty());
    EXPECT_FALSE(report.do178c_compliance.compliance_summary.empty());
}

// Test 10: Quick correlation check
TEST_F(FlightTestDataCorrelationTest, QuickCorrelationCheck) {
    std::vector<double> hil_values = {100.0, 101.0, 102.0, 103.0, 104.0};
    std::vector<double> flight_values_good = {100.2, 101.1, 102.0, 103.1, 104.0};
    std::vector<double> flight_values_bad = {110.0, 90.0, 105.0, 95.0, 100.0};

    auto check_good = quickCheckParameter("airspeed_kias", hil_values, flight_values_good, 0.90, 10.0);
    auto check_bad = quickCheckParameter("airspeed_kias", hil_values, flight_values_bad, 0.90, 10.0);

    EXPECT_TRUE(check_good.passes);
    EXPECT_GT(check_good.correlation, 0.99);
    EXPECT_THAT(check_good.status_message, ::testing::HasSubstr("PASS"));

    EXPECT_FALSE(check_bad.passes);
    EXPECT_LT(check_bad.correlation, 0.90);
    EXPECT_THAT(check_bad.status_message, ::testing::HasSubstr("FAIL"));
}

// Test 11: Environmental condition matching
TEST_F(FlightTestDataCorrelationTest, EnvironmentalConditionMatching) {
    EnvironmentalConditions env1;
    env1.temperature_celsius = 15.0;
    env1.pressure_altitude_ft = 10000.0;
    env1.turbulence_level = 0.2;

    EnvironmentalConditions env2;
    env2.temperature_celsius = 16.0;
    env2.pressure_altitude_ft = 10100.0;
    env2.turbulence_level = 0.21;

    EnvironmentalConditions env3;
    env3.temperature_celsius = 25.0;
    env3.pressure_altitude_ft = 15000.0;
    env3.turbulence_level = 0.8;

    EXPECT_TRUE(env1.matches(env2, 0.1));
    EXPECT_FALSE(env1.matches(env3, 0.1));
}

// Test 12: Timing requirement validation
TEST_F(FlightTestDataCorrelationTest, TimingRequirementValidation) {
    auto hil_data = generateSyntheticHILData("HIL-011", TestScenarioType::FEP_INTERVENTION, 20.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-011", TestScenarioType::FEP_INTERVENTION, 20.0, 10.0, 0.95);

    // Add timing metrics that meet requirements
    for (auto& point : hil_data.data_points) {
        point.metrics["fep_response_time_ms"] = 150.0;
    }
    for (auto& point : flight_data.data_points) {
        point.metrics["fep_response_time_ms"] = 155.0;
    }

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto result = engine_->correlateScenarios("HIL-011", "FLT-011");

    ASSERT_GT(result.timing_validations.size(), 0);
    EXPECT_TRUE(result.timing_validations[0].meets_requirement);
    EXPECT_LT(result.timing_validations[0].hil_timing_ms, 200.0);
    EXPECT_LT(result.timing_validations[0].flight_timing_ms, 200.0);
}

// Test 13: SPS scenario correlation
TEST_F(FlightTestDataCorrelationTest, SPSScenarioCorrelation) {
    auto hil_data = generateSyntheticHILData("HIL-012", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-012", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.93);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);

    auto result = engine_->correlateScenarios("HIL-012", "FLT-012");

    EXPECT_EQ(result.scenario_type, TestScenarioType::SPS_WARNING_ACTIVATION);
    EXPECT_GT(result.overall_correlation_score, 0.85);

    // Check that SPS-specific parameters are correlated
    EXPECT_TRUE(result.parameter_correlations.count("aoa_deg") > 0);
    EXPECT_TRUE(result.parameter_correlations.count("response_time_ms") > 0);
}

// Test 14: Multiple scenario type matching
TEST_F(FlightTestDataCorrelationTest, MultipleScenarioTypes) {
    // Load different scenario types
    auto hil_fep = generateSyntheticHILData("HIL-FEP", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto hil_sps = generateSyntheticHILData("HIL-SPS", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);

    auto flt_fep = generateSyntheticFlightData("FLT-FEP", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.95);
    auto flt_sps = generateSyntheticFlightData("FLT-SPS", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.93);

    engine_->loadHILTestData(hil_fep);
    engine_->loadHILTestData(hil_sps);
    engine_->loadFlightTestData(flt_fep);
    engine_->loadFlightTestData(flt_sps);

    auto matches = engine_->findMatchingScenarios(0.7);

    // Should find 2 matches (FEP with FEP, SPS with SPS), not cross-type
    EXPECT_EQ(matches.size(), 2);

    bool found_fep = false, found_sps = false;
    for (const auto& match : matches) {
        if (match.hil_test_id == "HIL-FEP" && match.flight_test_id == "FLT-FEP") {
            found_fep = true;
        }
        if (match.hil_test_id == "HIL-SPS" && match.flight_test_id == "FLT-SPS") {
            found_sps = true;
        }
    }

    EXPECT_TRUE(found_fep);
    EXPECT_TRUE(found_sps);
}

// Test 15: Report export
TEST_F(FlightTestDataCorrelationTest, ReportExport) {
    auto hil_data = generateSyntheticHILData("HIL-013", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-013", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.95);

    engine_->loadHILTestData(hil_data);
    engine_->loadFlightTestData(flight_data);
    engine_->correlateScenarios("HIL-013", "FLT-013");

    auto report = engine_->generateCertificationReport();

    // Export to files
    std::string md_path = "/tmp/test_correlation_report.md";
    std::string json_path = "/tmp/test_correlation_report.json";

    engine_->exportReportToMarkdown(report, md_path);
    engine_->exportReportToJSON(report, json_path);

    // Verify files were created
    std::ifstream md_file(md_path);
    std::ifstream json_file(json_path);

    EXPECT_TRUE(md_file.good());
    EXPECT_TRUE(json_file.good());

    // Clean up
    md_file.close();
    json_file.close();
    std::remove(md_path.c_str());
    std::remove(json_path.c_str());
}

// Test 16: DO-178C compliance assessment
TEST_F(FlightTestDataCorrelationTest, DO178CComplianceAssessment) {
    // Create test data for different protection systems
    auto hil_fep = generateSyntheticHILData("HIL-FEP-COMP", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flt_fep = generateSyntheticFlightData("FLT-FEP-COMP", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.95);

    auto hil_sps = generateSyntheticHILData("HIL-SPS-COMP", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0);
    auto flt_sps = generateSyntheticFlightData("FLT-SPS-COMP", TestScenarioType::SPS_WARNING_ACTIVATION, 30.0, 10.0, 0.94);

    engine_->loadHILTestData(hil_fep);
    engine_->loadFlightTestData(flt_fep);
    engine_->loadHILTestData(hil_sps);
    engine_->loadFlightTestData(flt_sps);

    engine_->correlateScenarios("HIL-FEP-COMP", "FLT-FEP-COMP");
    engine_->correlateScenarios("HIL-SPS-COMP", "FLT-SPS-COMP");

    auto report = engine_->generateCertificationReport();

    EXPECT_TRUE(report.do178c_compliance.envelope_protection_validated);
    EXPECT_TRUE(report.do178c_compliance.stall_protection_validated);
    EXPECT_TRUE(report.do178c_compliance.timing_requirements_validated);
}

// Test 17: Edge case - empty data
TEST_F(FlightTestDataCorrelationTest, EmptyDataHandling) {
    TestDataTimeSeries empty_hil;
    empty_hil.test_id = "EMPTY-HIL";
    empty_hil.scenario_type = TestScenarioType::FEP_INTERVENTION;

    TestDataTimeSeries empty_flight;
    empty_flight.test_id = "EMPTY-FLT";
    empty_flight.scenario_type = TestScenarioType::FEP_INTERVENTION;

    engine_->loadHILTestData(empty_hil);
    engine_->loadFlightTestData(empty_flight);

    auto result = engine_->correlateScenarios("EMPTY-HIL", "EMPTY-FLT");

    EXPECT_EQ(result.overall_correlation_score, 0.0);
    EXPECT_FALSE(result.suitable_for_certification_credit);
}

// Test 18: Configuration customization
TEST_F(FlightTestDataCorrelationTest, ConfigurationCustomization) {
    CorrelationConfig custom_config;
    custom_config.min_correlation_for_cert = 0.85;
    custom_config.max_normalized_rmse = 0.15;
    custom_config.min_within_tolerance_pct = 90.0;

    FlightTestDataCorrelationEngine custom_engine(custom_config);

    auto hil_data = generateSyntheticHILData("HIL-014", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0);
    auto flight_data = generateSyntheticFlightData("FLT-014", TestScenarioType::FEP_INTERVENTION, 30.0, 10.0, 0.87);

    custom_engine.loadHILTestData(hil_data);
    custom_engine.loadFlightTestData(flight_data);

    auto result = custom_engine.correlateScenarios("HIL-014", "FLT-014");

    // With relaxed criteria, this should pass
    EXPECT_TRUE(result.suitable_for_certification_credit);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
