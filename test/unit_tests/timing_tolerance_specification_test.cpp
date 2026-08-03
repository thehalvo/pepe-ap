#include <gtest/gtest.h>
#include "timing_tolerance_specification.h"
#include <thread>
#include <chrono>
#include <fstream>

namespace ap {
namespace test {

class TimingToleranceSpecificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        spec_ = std::make_unique<TimingToleranceSpecification>(CertificationLevel::DAL_A);
    }

    void TearDown() override {
        spec_.reset();
    }

    std::unique_ptr<TimingToleranceSpecification> spec_;
};

TEST_F(TimingToleranceSpecificationTest, InitializeDefaultTolerances) {
    StatusCode status = spec_->initializeDefaultTolerances();
    EXPECT_EQ(status, StatusCode::OK);

    auto bands = spec_->getAllToleranceBands();
    EXPECT_GE(bands.size(), 8u);

    EXPECT_TRUE(bands.find("PR-FEP-01") != bands.end());
    EXPECT_TRUE(bands.find("PR-FCC-01") != bands.end());
    EXPECT_TRUE(bands.find("PR-FCC-02") != bands.end());
    EXPECT_TRUE(bands.find("SR-FCC-06") != bands.end());
    EXPECT_TRUE(bands.find("PR-AFDM-01") != bands.end());
    EXPECT_TRUE(bands.find("PR-AFDM-05") != bands.end());
    EXPECT_TRUE(bands.find("SR-FCC-03") != bands.end());
    EXPECT_TRUE(bands.find("SR-FCC-08") != bands.end());
}

TEST_F(TimingToleranceSpecificationTest, FEPInterventionToleranceBandConfiguration) {
    TimingToleranceBand band = TimingToleranceSpecification::getFEPInterventionToleranceBand();

    EXPECT_EQ(band.requirement_id, "PR-FEP-01");
    EXPECT_EQ(band.requirement_name, "FEP Intervention Timing");
    EXPECT_DOUBLE_EQ(band.target_time_ms, 200.0);
    EXPECT_DOUBLE_EQ(band.upper_absolute_tolerance_ms, 10.0);
    EXPECT_DOUBLE_EQ(band.lower_absolute_tolerance_ms, -10.0);
    EXPECT_EQ(band.band_type, ToleranceBandType::ABSOLUTE_SYMMETRIC);
    EXPECT_EQ(band.enforcement_mode, ToleranceEnforcementMode::STRICT);
    EXPECT_EQ(band.dal_level, CertificationLevel::DAL_A);

    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 210.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 190.0);

    EXPECT_TRUE(band.isValid());
}

TEST_F(TimingToleranceSpecificationTest, FCCCycleToleranceBandConfiguration) {
    TimingToleranceBand band = TimingToleranceSpecification::getFCCCycleToleranceBand();

    EXPECT_EQ(band.requirement_id, "PR-FCC-01");
    EXPECT_DOUBLE_EQ(band.target_time_ms, 20.0);
    EXPECT_DOUBLE_EQ(band.upper_absolute_tolerance_ms, 1.0);
    EXPECT_DOUBLE_EQ(band.lower_absolute_tolerance_ms, -1.0);

    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 21.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 19.0);
}

TEST_F(TimingToleranceSpecificationTest, SensorLatencyToleranceBandConfiguration) {
    TimingToleranceBand band = TimingToleranceSpecification::getSensorLatencyToleranceBand();

    EXPECT_EQ(band.requirement_id, "PR-FCC-02");
    EXPECT_DOUBLE_EQ(band.target_time_ms, 40.0);
    EXPECT_DOUBLE_EQ(band.upper_absolute_tolerance_ms, 2.0);
    EXPECT_DOUBLE_EQ(band.lower_absolute_tolerance_ms, -2.0);

    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 42.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 38.0);
}

TEST_F(TimingToleranceSpecificationTest, ChannelFailoverToleranceBandConfiguration) {
    TimingToleranceBand band = TimingToleranceSpecification::getChannelFailoverToleranceBand();

    EXPECT_EQ(band.requirement_id, "SR-FCC-06");
    EXPECT_DOUBLE_EQ(band.target_time_ms, 200.0);
    EXPECT_DOUBLE_EQ(band.upper_absolute_tolerance_ms, 10.0);
    EXPECT_DOUBLE_EQ(band.lower_absolute_tolerance_ms, -10.0);

    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 210.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 190.0);
}

TEST_F(TimingToleranceSpecificationTest, RegisterToleranceBand) {
    TimingToleranceBand band = TimingToleranceSpecification::getFEPInterventionToleranceBand();
    StatusCode status = spec_->registerToleranceBand(band);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = spec_->getToleranceBand("PR-FEP-01");
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->requirement_id, "PR-FEP-01");
    EXPECT_DOUBLE_EQ(retrieved->target_time_ms, 200.0);
}

TEST_F(TimingToleranceSpecificationTest, RegisterInvalidToleranceBand) {
    TimingToleranceBand invalid_band;
    invalid_band.requirement_id = "INVALID";
    invalid_band.target_time_ms = -100.0;
    invalid_band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    invalid_band.upper_absolute_tolerance_ms = 10.0;
    invalid_band.lower_absolute_tolerance_ms = -10.0;

    EXPECT_FALSE(invalid_band.isValid());

    StatusCode status = spec_->registerToleranceBand(invalid_band);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(TimingToleranceSpecificationTest, ValidateTimingWithinTolerance) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    auto result = spec_->validateTiming("PR-FEP-01", 200.0, "Test context");
    EXPECT_TRUE(result.within_tolerance);
    EXPECT_EQ(result.violation_type, "NONE");
    EXPECT_DOUBLE_EQ(result.deviation_ms, 0.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, 10.0);

    result = spec_->validateTiming("PR-FEP-01", 195.0, "Test context");
    EXPECT_TRUE(result.within_tolerance);
    EXPECT_DOUBLE_EQ(result.deviation_ms, -5.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, 5.0);

    result = spec_->validateTiming("PR-FEP-01", 205.0, "Test context");
    EXPECT_TRUE(result.within_tolerance);
    EXPECT_DOUBLE_EQ(result.deviation_ms, 5.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, 5.0);

    result = spec_->validateTiming("PR-FEP-01", 210.0, "Test context");
    EXPECT_TRUE(result.within_tolerance);
    EXPECT_DOUBLE_EQ(result.deviation_ms, 10.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, 0.0);

    result = spec_->validateTiming("PR-FEP-01", 190.0, "Test context");
    EXPECT_TRUE(result.within_tolerance);
    EXPECT_DOUBLE_EQ(result.deviation_ms, -10.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, 0.0);
}

TEST_F(TimingToleranceSpecificationTest, ValidateTimingViolationUpperExceeded) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    auto result = spec_->validateTiming("PR-FEP-01", 215.0, "Test context");
    EXPECT_FALSE(result.within_tolerance);
    EXPECT_EQ(result.violation_type, "UPPER_EXCEEDED");
    EXPECT_DOUBLE_EQ(result.deviation_ms, 15.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, -5.0);
}

TEST_F(TimingToleranceSpecificationTest, ValidateTimingViolationLowerExceeded) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    auto result = spec_->validateTiming("PR-FEP-01", 185.0, "Test context");
    EXPECT_FALSE(result.within_tolerance);
    EXPECT_EQ(result.violation_type, "LOWER_EXCEEDED");
    EXPECT_DOUBLE_EQ(result.deviation_ms, -15.0);
    EXPECT_DOUBLE_EQ(result.margin_to_limit_ms, -5.0);
}

TEST_F(TimingToleranceSpecificationTest, ValidateTimingUnknownRequirement) {
    auto result = spec_->validateTiming("UNKNOWN-REQ", 100.0, "Test context");
    EXPECT_FALSE(result.within_tolerance);
    EXPECT_EQ(result.violation_type, "REQUIREMENT_NOT_FOUND");
}

TEST_F(TimingToleranceSpecificationTest, IsWithinTolerance) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    EXPECT_TRUE(spec_->isWithinTolerance("PR-FEP-01", 200.0));
    EXPECT_TRUE(spec_->isWithinTolerance("PR-FEP-01", 210.0));
    EXPECT_TRUE(spec_->isWithinTolerance("PR-FEP-01", 190.0));
    EXPECT_FALSE(spec_->isWithinTolerance("PR-FEP-01", 211.0));
    EXPECT_FALSE(spec_->isWithinTolerance("PR-FEP-01", 189.0));
    EXPECT_FALSE(spec_->isWithinTolerance("UNKNOWN", 200.0));
}

TEST_F(TimingToleranceSpecificationTest, GetMarginToLimit) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 200.0), 10.0);
    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 195.0), 5.0);
    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 205.0), 5.0);
    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 210.0), 0.0);
    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 190.0), 0.0);

    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 215.0), -5.0);
    EXPECT_DOUBLE_EQ(spec_->getMarginToLimit("PR-FEP-01", 185.0), -5.0);
}

TEST_F(TimingToleranceSpecificationTest, RecordViolation) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    auto record = spec_->recordViolation("PR-FEP-01", 215.0,
                                         "Normal flight", "Clear weather, cruising");

    EXPECT_EQ(record.requirement_id, "PR-FEP-01");
    EXPECT_DOUBLE_EQ(record.measured_value_ms, 215.0);
    EXPECT_DOUBLE_EQ(record.target_value_ms, 200.0);
    EXPECT_DOUBLE_EQ(record.deviation_ms, 15.0);
    EXPECT_DOUBLE_EQ(record.upper_limit_ms, 210.0);
    EXPECT_DOUBLE_EQ(record.lower_limit_ms, 190.0);
    EXPECT_EQ(record.consecutive_violation_count, 1u);
    EXPECT_FALSE(record.recommended_action.empty());
    EXPECT_TRUE(record.certification_impact);

    auto violations = spec_->getViolationRecords();
    EXPECT_EQ(violations.size(), 1u);
}

TEST_F(TimingToleranceSpecificationTest, ConsecutiveViolationTracking) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    spec_->validateTiming("PR-FEP-01", 215.0);
    spec_->validateTiming("PR-FEP-01", 216.0);
    spec_->validateTiming("PR-FEP-01", 217.0);

    auto stats = spec_->getStatistics("PR-FEP-01");
    EXPECT_EQ(stats.total_validations, 3u);
    EXPECT_EQ(stats.total_violations, 3u);

    spec_->validateTiming("PR-FEP-01", 200.0);

    spec_->validateTiming("PR-FEP-01", 215.0);

    auto record = spec_->recordViolation("PR-FEP-01", 218.0, "Test", "Test");
    EXPECT_EQ(record.consecutive_violation_count, 2u);
}

TEST_F(TimingToleranceSpecificationTest, StatisticsAccumulation) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    spec_->validateTiming("PR-FEP-01", 198.0);
    spec_->validateTiming("PR-FEP-01", 200.0);
    spec_->validateTiming("PR-FEP-01", 202.0);
    spec_->validateTiming("PR-FEP-01", 199.0);
    spec_->validateTiming("PR-FEP-01", 201.0);

    auto stats = spec_->getStatistics("PR-FEP-01");
    EXPECT_EQ(stats.total_validations, 5u);
    EXPECT_EQ(stats.total_violations, 0u);
    EXPECT_DOUBLE_EQ(stats.violation_rate_percent, 0.0);
    EXPECT_TRUE(stats.meets_certification_criteria);
    EXPECT_EQ(stats.certification_status, "COMPLIANT");

    EXPECT_GT(stats.mean_deviation_ms, 0.0);
    EXPECT_GE(stats.std_deviation_ms, 0.0);
}

TEST_F(TimingToleranceSpecificationTest, CertificationCriteriaEvaluation) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    for (int i = 0; i < 100; ++i) {
        spec_->validateTiming("PR-FEP-01", 200.0 + (i % 10) - 5);
    }

    EXPECT_TRUE(spec_->meetsCertificationCriteria());

    for (int i = 0; i < 10; ++i) {
        spec_->validateTiming("PR-FEP-01", 215.0);
    }

    auto stats = spec_->getStatistics("PR-FEP-01");
    EXPECT_GT(stats.violation_rate_percent, 0.0);
}

TEST_F(TimingToleranceSpecificationTest, ResetStatistics) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    spec_->validateTiming("PR-FEP-01", 215.0);
    spec_->validateTiming("PR-FEP-01", 200.0);

    auto stats_before = spec_->getStatistics("PR-FEP-01");
    EXPECT_EQ(stats_before.total_validations, 2u);

    spec_->resetStatistics();

    auto stats_after = spec_->getStatistics("PR-FEP-01");
    EXPECT_EQ(stats_after.total_validations, 0u);
    EXPECT_EQ(stats_after.total_violations, 0u);

    auto violations = spec_->getViolationRecords();
    EXPECT_TRUE(violations.empty());
}

TEST_F(TimingToleranceSpecificationTest, GenerateCertificationReport) {
    spec_->initializeDefaultTolerances();

    spec_->validateTiming("PR-FEP-01", 200.0);
    spec_->validateTiming("PR-FEP-01", 205.0);
    spec_->validateTiming("PR-FCC-01", 19.5);
    spec_->validateTiming("PR-FCC-01", 20.0);

    std::string report = spec_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("TIMING TOLERANCE SPECIFICATION CERTIFICATION REPORT"), std::string::npos);
    EXPECT_NE(report.find("PR-FEP-01"), std::string::npos);
    EXPECT_NE(report.find("PR-FCC-01"), std::string::npos);
    EXPECT_NE(report.find("200"), std::string::npos);
    EXPECT_NE(report.find("+10"), std::string::npos);
}

TEST_F(TimingToleranceSpecificationTest, ExportToCSV) {
    spec_->initializeDefaultTolerances();

    std::string temp_file = "/tmp/timing_tolerance_test.csv";
    StatusCode status = spec_->exportSpecification(temp_file, "CSV");
    EXPECT_EQ(status, StatusCode::OK);

    std::ifstream file(temp_file);
    EXPECT_TRUE(file.is_open());

    std::string line;
    std::getline(file, line);
    EXPECT_NE(line.find("Requirement_ID"), std::string::npos);

    std::getline(file, line);
    EXPECT_FALSE(line.empty());

    file.close();
    std::remove(temp_file.c_str());
}

TEST_F(TimingToleranceSpecificationTest, ExportToJSON) {
    spec_->initializeDefaultTolerances();

    std::string temp_file = "/tmp/timing_tolerance_test.json";
    StatusCode status = spec_->exportSpecification(temp_file, "JSON");
    EXPECT_EQ(status, StatusCode::OK);

    std::ifstream file(temp_file);
    EXPECT_TRUE(file.is_open());

    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("timing_tolerances"), std::string::npos);
    EXPECT_NE(content.find("PR-FEP-01"), std::string::npos);
    EXPECT_NE(content.find("200"), std::string::npos);

    file.close();
    std::remove(temp_file.c_str());
}

TEST_F(TimingToleranceSpecificationTest, WarningThresholdConfiguration) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());
    spec_->setWarningThreshold(0.75);

    auto result = spec_->validateTiming("PR-FEP-01", 205.0);
    EXPECT_TRUE(result.within_tolerance);

    auto result2 = spec_->validateTiming("PR-FEP-01", 208.0);
    EXPECT_TRUE(result2.within_tolerance);
    EXPECT_FALSE(result2.within_warning_threshold);
}

TEST_F(TimingToleranceSpecificationTest, PercentageToleranceBand) {
    TimingToleranceBand band;
    band.requirement_id = "TEST-PCT";
    band.requirement_name = "Percentage Test";
    band.target_time_ms = 100.0;
    band.band_type = ToleranceBandType::PERCENTAGE_SYMMETRIC;
    band.upper_absolute_tolerance_ms = 0.0;
    band.lower_absolute_tolerance_ms = 0.0;
    band.upper_percentage_tolerance = 0.05;
    band.lower_percentage_tolerance = -0.05;
    band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    band.dal_level = CertificationLevel::DAL_B;
    band.max_consecutive_violations = 3;
    band.max_violation_rate_percent = 0.1;
    band.rationale = "Test percentage tolerance";
    band.traced_requirements = "TEST";

    EXPECT_TRUE(band.isValid());
    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 105.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 95.0);

    spec_->registerToleranceBand(band);

    EXPECT_TRUE(spec_->isWithinTolerance("TEST-PCT", 100.0));
    EXPECT_TRUE(spec_->isWithinTolerance("TEST-PCT", 104.0));
    EXPECT_TRUE(spec_->isWithinTolerance("TEST-PCT", 96.0));
    EXPECT_FALSE(spec_->isWithinTolerance("TEST-PCT", 106.0));
    EXPECT_FALSE(spec_->isWithinTolerance("TEST-PCT", 94.0));
}

TEST_F(TimingToleranceSpecificationTest, CombinedToleranceBand) {
    TimingToleranceBand band;
    band.requirement_id = "TEST-COMBINED";
    band.requirement_name = "Combined Test";
    band.target_time_ms = 200.0;
    band.band_type = ToleranceBandType::COMBINED;
    band.upper_absolute_tolerance_ms = 15.0;
    band.lower_absolute_tolerance_ms = -15.0;
    band.upper_percentage_tolerance = 0.05;
    band.lower_percentage_tolerance = -0.05;
    band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    band.dal_level = CertificationLevel::DAL_A;
    band.max_consecutive_violations = 3;
    band.max_violation_rate_percent = 0.1;
    band.rationale = "Test combined tolerance";
    band.traced_requirements = "TEST";

    EXPECT_TRUE(band.isValid());
    EXPECT_DOUBLE_EQ(band.getUpperLimit(), 210.0);
    EXPECT_DOUBLE_EQ(band.getLowerLimit(), 190.0);
}

TEST_F(TimingToleranceSpecificationTest, ScopedToleranceValidation) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFCCCycleToleranceBand());

    {
        ScopedToleranceValidation validation(*spec_, "PR-FCC-01", "Test cycle");
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    auto stats = spec_->getStatistics("PR-FCC-01");
    EXPECT_EQ(stats.total_validations, 1u);
}

TEST_F(TimingToleranceSpecificationTest, ThreadSafety) {
    spec_->initializeDefaultTolerances();

    std::vector<std::thread> threads;
    const int num_threads = 4;
    const int validations_per_thread = 100;

    for (int t = 0; t < num_threads; ++t) {
        threads.emplace_back([this, t, validations_per_thread]() {
            for (int i = 0; i < validations_per_thread; ++i) {
                double timing = 195.0 + (t * 5) + (i % 10);
                spec_->validateTiming("PR-FEP-01", timing, "Thread " + std::to_string(t));
            }
        });
    }

    for (auto& thread : threads) {
        thread.join();
    }

    auto stats = spec_->getStatistics("PR-FEP-01");
    EXPECT_EQ(stats.total_validations, num_threads * validations_per_thread);
}

TEST_F(TimingToleranceSpecificationTest, CriticalTimingToleranceConstants) {
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::FEP_INTERVENTION_TARGET_MS, 200.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::FEP_INTERVENTION_TOLERANCE_MS, 10.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::FCC_CYCLE_TARGET_MS, 20.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::FCC_CYCLE_TOLERANCE_MS, 1.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::SENSOR_LATENCY_TARGET_MS, 40.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::SENSOR_LATENCY_TOLERANCE_MS, 2.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::CHANNEL_FAILOVER_TARGET_MS, 200.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::CHANNEL_FAILOVER_TOLERANCE_MS, 10.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::PILOT_OVERRIDE_TARGET_MS, 100.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::PILOT_OVERRIDE_TOLERANCE_MS, 5.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::MODE_ENGAGEMENT_TARGET_MS, 1000.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::MODE_ENGAGEMENT_TOLERANCE_MS, 50.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::SENSOR_DISCREPANCY_TARGET_MS, 100.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::SENSOR_DISCREPANCY_TOLERANCE_MS, 5.0);

    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::WATCHDOG_DETECTION_TARGET_MS, 50.0);
    EXPECT_DOUBLE_EQ(CriticalTimingTolerances::WATCHDOG_DETECTION_TOLERANCE_MS, 2.5);
}

TEST_F(TimingToleranceSpecificationTest, DeviationPercentageCalculation) {
    spec_->registerToleranceBand(TimingToleranceSpecification::getFEPInterventionToleranceBand());

    auto result = spec_->validateTiming("PR-FEP-01", 220.0);
    EXPECT_DOUBLE_EQ(result.deviation_percentage, 10.0);

    auto result2 = spec_->validateTiming("PR-FEP-01", 210.0);
    EXPECT_DOUBLE_EQ(result2.deviation_percentage, 5.0);

    auto result3 = spec_->validateTiming("PR-FEP-01", 200.0);
    EXPECT_DOUBLE_EQ(result3.deviation_percentage, 0.0);

    auto result4 = spec_->validateTiming("PR-FEP-01", 180.0);
    EXPECT_DOUBLE_EQ(result4.deviation_percentage, -10.0);
}

TEST_F(TimingToleranceSpecificationTest, ToleranceBandRationaleDocumentation) {
    TimingToleranceBand fep_band = TimingToleranceSpecification::getFEPInterventionToleranceBand();
    EXPECT_FALSE(fep_band.rationale.empty());
    EXPECT_NE(fep_band.rationale.find("200ms"), std::string::npos);
    EXPECT_NE(fep_band.rationale.find("10ms"), std::string::npos);
    EXPECT_NE(fep_band.rationale.find("DO-178C"), std::string::npos);

    TimingToleranceBand fcc_band = TimingToleranceSpecification::getFCCCycleToleranceBand();
    EXPECT_FALSE(fcc_band.rationale.empty());
    EXPECT_NE(fcc_band.rationale.find("20ms"), std::string::npos);
    EXPECT_NE(fcc_band.rationale.find("1ms"), std::string::npos);
}

TEST_F(TimingToleranceSpecificationTest, RequirementTraceability) {
    TimingToleranceBand band = TimingToleranceSpecification::getFEPInterventionToleranceBand();
    EXPECT_FALSE(band.traced_requirements.empty());
    EXPECT_NE(band.traced_requirements.find("PR-FEP-01"), std::string::npos);
    EXPECT_NE(band.traced_requirements.find("VR-FEP-04"), std::string::npos);

    band = TimingToleranceSpecification::getChannelFailoverToleranceBand();
    EXPECT_NE(band.traced_requirements.find("SR-FCC-06"), std::string::npos);
    EXPECT_NE(band.traced_requirements.find("SR-FCC-05"), std::string::npos);
}

} // namespace test
} // namespace ap
