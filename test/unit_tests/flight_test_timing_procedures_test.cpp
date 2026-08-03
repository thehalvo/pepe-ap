#include <gtest/gtest.h>
#include "flight_test_timing_procedures.h"
#include <chrono>
#include <thread>

using namespace ap::flight_test::timing;

class FlightTestTimingProcedureManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = std::make_unique<FlightTestTimingProcedureManager>();

        config_.program_id = "TEST-PROG-001";
        config_.aircraft_type = "TEST-AC";
        config_.software_version = "1.0.0";
        config_.output_directory = "/tmp/test_output";
    }

    void TearDown() override {
        if (manager_) {
            manager_->shutdown();
        }
    }

    std::unique_ptr<FlightTestTimingProcedureManager> manager_;
    FlightTestTimingConfig config_;
};

TEST_F(FlightTestTimingProcedureManagerTest, InitializeSuccess) {
    auto status = manager_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(FlightTestTimingProcedureManagerTest, InitializeTwiceFails) {
    auto status = manager_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = manager_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::ALREADY_INITIALIZED);
}

TEST_F(FlightTestTimingProcedureManagerTest, ShutdownWithoutInitializeFails) {
    auto status = manager_->shutdown();
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

TEST_F(FlightTestTimingProcedureManagerTest, RegisterTestCard) {
    manager_->initialize(config_);

    TimingFlightTestCard card;
    card.test_card_id = "TC-TEST-001";
    card.test_card_number = "FT-TEST-001";
    card.title = "Test Card";
    card.objective = "Test objective";
    card.requirements_verified = {"PR-FCC-01"};
    card.dal_level = ap::DesignAssuranceLevel::DAL_A;
    card.test_condition = TimingTestCondition::NOMINAL;

    auto status = manager_->registerTestCard(card);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    auto cards = manager_->getTestCards();
    EXPECT_EQ(cards.size(), 1);
    EXPECT_EQ(cards[0].test_card_id, "TC-TEST-001");
}

TEST_F(FlightTestTimingProcedureManagerTest, GetTestCardsByCondition) {
    manager_->initialize(config_);

    TimingFlightTestCard nominal_card;
    nominal_card.test_card_id = "TC-NOM-001";
    nominal_card.test_condition = TimingTestCondition::NOMINAL;
    manager_->registerTestCard(nominal_card);

    TimingFlightTestCard fault_card;
    fault_card.test_card_id = "TC-FAULT-001";
    fault_card.test_condition = TimingTestCondition::CHANNEL_FAILOVER;
    manager_->registerTestCard(fault_card);

    auto nominal_cards = manager_->getTestCardsForCondition(TimingTestCondition::NOMINAL);
    EXPECT_EQ(nominal_cards.size(), 1);
    EXPECT_EQ(nominal_cards[0].test_card_id, "TC-NOM-001");

    auto fault_cards = manager_->getTestCardsForCondition(TimingTestCondition::CHANNEL_FAILOVER);
    EXPECT_EQ(fault_cards.size(), 1);
    EXPECT_EQ(fault_cards[0].test_card_id, "TC-FAULT-001");
}

TEST_F(FlightTestTimingProcedureManagerTest, TestExecutionLifecycle) {
    manager_->initialize(config_);

    TimingFlightTestCard card;
    card.test_card_id = "TC-EXEC-001";
    card.test_condition = TimingTestCondition::NOMINAL;

    TimingAcceptanceCriteria criterion;
    criterion.criteria_id = "AC-001";
    criterion.requirement_id = "PR-FCC-01";
    criterion.parameter_name = "FCC_CYCLE_TIME";
    criterion.criteria_type = AcceptanceCriteriaType::ABSOLUTE_LIMIT;
    criterion.limit_value_ms = 20.0;
    card.acceptance_criteria.push_back(criterion);

    manager_->registerTestCard(card);

    auto status = manager_->startTestExecution("TC-EXEC-001", "FLT-001");
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    TimingMeasurement measurement;
    measurement.measurement_id = "TM-001";
    measurement.timestamp = std::chrono::high_resolution_clock::now();
    measurement.timing_parameter = "FCC_CYCLE_TIME";
    measurement.measured_value_ms = 15.0;
    measurement.required_limit_ms = 20.0;
    measurement.margin_ms = 5.0;
    measurement.within_limit = true;

    status = manager_->recordMeasurement(measurement);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    auto result = manager_->stopTestExecution();
    EXPECT_EQ(result.test_card_id, "TC-EXEC-001");
    EXPECT_EQ(result.flight_number, "FLT-001");
    EXPECT_TRUE(result.test_completed);
    EXPECT_EQ(result.measurements.size(), 1);
}

TEST_F(FlightTestTimingProcedureManagerTest, RecordMeasurementWithoutExecutionFails) {
    manager_->initialize(config_);

    TimingMeasurement measurement;
    measurement.measurement_id = "TM-001";

    auto status = manager_->recordMeasurement(measurement);
    EXPECT_EQ(status, ap::StatusCode::ERROR_INVALID_STATE);
}

TEST_F(FlightTestTimingProcedureManagerTest, StartExecutionWithInvalidCardFails) {
    manager_->initialize(config_);

    auto status = manager_->startTestExecution("NONEXISTENT", "FLT-001");
    EXPECT_EQ(status, ap::StatusCode::INVALID_PARAMETER);
}

TEST_F(FlightTestTimingProcedureManagerTest, CalculateStatistics) {
    manager_->initialize(config_);

    std::vector<TimingMeasurement> measurements;
    for (int i = 0; i < 100; i++) {
        TimingMeasurement m;
        m.timing_parameter = "FCC_CYCLE_TIME";
        m.measured_value_ms = 10.0 + (i % 10);
        m.required_limit_ms = 20.0;
        m.within_limit = m.measured_value_ms <= m.required_limit_ms;
        measurements.push_back(m);
    }

    auto stats = manager_->calculateStatistics(measurements, "FCC_CYCLE_TIME");

    EXPECT_EQ(stats.parameter, "FCC_CYCLE_TIME");
    EXPECT_EQ(stats.sample_count, 100);
    EXPECT_DOUBLE_EQ(stats.minimum_ms, 10.0);
    EXPECT_DOUBLE_EQ(stats.maximum_ms, 19.0);
    EXPECT_NEAR(stats.average_ms, 14.5, 0.1);
    EXPECT_EQ(stats.violations, 0);
}

TEST_F(FlightTestTimingProcedureManagerTest, AnalyzeTimingDataPassesWithinLimit) {
    manager_->initialize(config_);

    std::vector<TimingMeasurement> measurements;
    for (int i = 0; i < 100; i++) {
        TimingMeasurement m;
        m.timing_parameter = "FCC_CYCLE_TIME";
        m.measured_value_ms = 15.0;
        m.within_limit = true;
        measurements.push_back(m);
    }

    std::vector<TimingAcceptanceCriteria> criteria;
    TimingAcceptanceCriteria criterion;
    criterion.criteria_id = "AC-001";
    criterion.parameter_name = "FCC_CYCLE_TIME";
    criterion.criteria_type = AcceptanceCriteriaType::ABSOLUTE_LIMIT;
    criterion.limit_value_ms = 20.0;
    criterion.minimum_sample_count = 50;
    criteria.push_back(criterion);

    bool passed = manager_->analyzeTimingData(measurements, criteria);
    EXPECT_TRUE(passed);
}

TEST_F(FlightTestTimingProcedureManagerTest, AnalyzeTimingDataFailsOverLimit) {
    manager_->initialize(config_);

    std::vector<TimingMeasurement> measurements;
    for (int i = 0; i < 100; i++) {
        TimingMeasurement m;
        m.timing_parameter = "FCC_CYCLE_TIME";
        m.measured_value_ms = 25.0;
        m.within_limit = false;
        measurements.push_back(m);
    }

    std::vector<TimingAcceptanceCriteria> criteria;
    TimingAcceptanceCriteria criterion;
    criterion.criteria_id = "AC-001";
    criterion.parameter_name = "FCC_CYCLE_TIME";
    criterion.criteria_type = AcceptanceCriteriaType::ABSOLUTE_LIMIT;
    criterion.limit_value_ms = 20.0;
    criterion.minimum_sample_count = 50;
    criteria.push_back(criterion);

    bool passed = manager_->analyzeTimingData(measurements, criteria);
    EXPECT_FALSE(passed);
}

TEST_F(FlightTestTimingProcedureManagerTest, CorrelateWithHIL) {
    manager_->initialize(config_);

    TimingFlightTestCard card;
    card.test_card_id = "TC-CORR-001";
    manager_->registerTestCard(card);

    manager_->startTestExecution("TC-CORR-001", "FLT-001");

    for (int i = 0; i < 100; i++) {
        TimingMeasurement m;
        m.timing_parameter = "FCC_CYCLE_TIME";
        m.measured_value_ms = 15.0;
        m.within_limit = true;
        manager_->recordMeasurement(m);
    }

    auto result = manager_->stopTestExecution();

    auto correlation = manager_->correlateWithHIL(result, "HIL-TEST-001");

    EXPECT_FALSE(correlation.correlation_id.empty());
    EXPECT_EQ(correlation.flight_test_id, result.result_id);
    EXPECT_EQ(correlation.hil_test_id, "HIL-TEST-001");
    EXPECT_GE(correlation.overall_correlation_score, 0.0);
    EXPECT_LE(correlation.overall_correlation_score, 1.0);
}

class StandardTimingTestCardFactoryTest : public ::testing::Test {
protected:
    void validateTestCard(const TimingFlightTestCard& card) {
        EXPECT_FALSE(card.test_card_id.empty());
        EXPECT_FALSE(card.test_card_number.empty());
        EXPECT_FALSE(card.title.empty());
        EXPECT_FALSE(card.objective.empty());
        EXPECT_FALSE(card.requirements_verified.empty());
        EXPECT_FALSE(card.procedure.execution_steps.empty());
        EXPECT_FALSE(card.acceptance_criteria.empty());
        EXPECT_GT(card.data_requirements.minimum_sample_rate_hz, 0);
    }
};

TEST_F(StandardTimingTestCardFactoryTest, CreateFCCCycleTimeNominal) {
    auto card = StandardTimingTestCardFactory::createFCCCycleTimeNominal();

    validateTestCard(card);
    EXPECT_EQ(card.test_card_id, "TC-TIM-001");
    EXPECT_EQ(card.test_condition, TimingTestCondition::NOMINAL);
    EXPECT_EQ(card.dal_level, ap::DesignAssuranceLevel::DAL_A);

    bool has_pr_fcc_01 = false;
    for (const auto& req : card.requirements_verified) {
        if (req == "PR-FCC-01") has_pr_fcc_01 = true;
    }
    EXPECT_TRUE(has_pr_fcc_01);
}

TEST_F(StandardTimingTestCardFactoryTest, CreateFCCCycleTimeWorstCase) {
    auto card = StandardTimingTestCardFactory::createFCCCycleTimeWorstCase();

    validateTestCard(card);
    EXPECT_EQ(card.test_card_id, "TC-TIM-002");
    EXPECT_EQ(card.test_condition, TimingTestCondition::WORST_CASE_LOAD);

    bool has_cr_pt_04 = false;
    for (const auto& req : card.requirements_verified) {
        if (req == "CR-PT-04") has_cr_pt_04 = true;
    }
    EXPECT_TRUE(has_cr_pt_04);
}

TEST_F(StandardTimingTestCardFactoryTest, CreateFEPResponseTest) {
    auto card = StandardTimingTestCardFactory::createFEPResponseTimeTest();

    validateTestCard(card);
    EXPECT_EQ(card.test_card_id, "TC-TIM-004");

    bool has_200ms_limit = false;
    for (const auto& criterion : card.acceptance_criteria) {
        if (criterion.parameter_name == "FEP_RESPONSE_TIME" &&
            criterion.limit_value_ms == 200.0) {
            has_200ms_limit = true;
        }
    }
    EXPECT_TRUE(has_200ms_limit);
}

TEST_F(StandardTimingTestCardFactoryTest, CreateChannelFailoverTest) {
    auto card = StandardTimingTestCardFactory::createChannelFailoverTimingTest();

    validateTestCard(card);
    EXPECT_EQ(card.test_card_id, "TC-TIM-007");
    EXPECT_EQ(card.test_condition, TimingTestCondition::CHANNEL_FAILOVER);

    bool has_sr_fcc_06 = false;
    bool has_sr_fcc_07 = false;
    for (const auto& req : card.requirements_verified) {
        if (req == "SR-FCC-06") has_sr_fcc_06 = true;
        if (req == "SR-FCC-07") has_sr_fcc_07 = true;
    }
    EXPECT_TRUE(has_sr_fcc_06);
    EXPECT_TRUE(has_sr_fcc_07);
}

TEST_F(StandardTimingTestCardFactoryTest, CreateNominalTestSuite) {
    auto cards = StandardTimingTestCardFactory::createNominalTestSuite();

    EXPECT_GT(cards.size(), 0);

    for (const auto& card : cards) {
        validateTestCard(card);
        EXPECT_EQ(card.test_condition, TimingTestCondition::NOMINAL);
    }
}

TEST_F(StandardTimingTestCardFactoryTest, CreateFaultConditionTestSuite) {
    auto cards = StandardTimingTestCardFactory::createFaultConditionTestSuite();

    EXPECT_GT(cards.size(), 0);

    for (const auto& card : cards) {
        validateTestCard(card);
        EXPECT_NE(card.test_condition, TimingTestCondition::NOMINAL);
    }
}

TEST_F(StandardTimingTestCardFactoryTest, CreateCompleteCertificationSuite) {
    auto cards = StandardTimingTestCardFactory::createCompleteCertificationSuite();

    EXPECT_EQ(cards.size(), 11);

    bool has_nominal = false;
    bool has_fault = false;
    for (const auto& card : cards) {
        if (card.test_condition == TimingTestCondition::NOMINAL) has_nominal = true;
        if (card.test_condition == TimingTestCondition::CHANNEL_FAILOVER) has_fault = true;
    }
    EXPECT_TRUE(has_nominal);
    EXPECT_TRUE(has_fault);
}

class FlightTestTimingDataCollectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        collector_ = std::make_unique<FlightTestTimingDataCollector>();
    }

    std::unique_ptr<FlightTestTimingDataCollector> collector_;
};

TEST_F(FlightTestTimingDataCollectorTest, InitializeAndStart) {
    auto status = collector_->initialize(100.0);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = collector_->startCollection();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = collector_->stopCollection();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(FlightTestTimingDataCollectorTest, RecordFCCCycleTime) {
    collector_->initialize(100.0);
    collector_->startCollection();

    TimingMeasurement::AircraftContext context;
    context.altitude_ft = 10000;
    context.airspeed_kts = 200;
    context.autopilot_mode = "ALT_HOLD";

    for (int i = 0; i < 10; i++) {
        collector_->recordFCCCycleTime(15.0, context);
    }

    auto measurements = collector_->getMeasurements();
    EXPECT_EQ(measurements.size(), 10);

    for (const auto& m : measurements) {
        EXPECT_EQ(m.timing_parameter, "FCC_CYCLE_TIME");
        EXPECT_DOUBLE_EQ(m.measured_value_ms, 15.0);
        EXPECT_DOUBLE_EQ(m.required_limit_ms, 20.0);
        EXPECT_TRUE(m.within_limit);
    }
}

TEST_F(FlightTestTimingDataCollectorTest, RecordFEPResponse) {
    collector_->initialize(100.0);
    collector_->startCollection();

    TimingMeasurement::AircraftContext context;
    context.altitude_ft = 15000;
    context.bank_angle_deg = 28;

    collector_->recordFEPResponse(150.0, "BANK_ANGLE", context);

    auto measurements = collector_->getMeasurements();
    EXPECT_EQ(measurements.size(), 1);
    EXPECT_EQ(measurements[0].timing_parameter, "FEP_RESPONSE_TIME");
    EXPECT_DOUBLE_EQ(measurements[0].measured_value_ms, 150.0);
    EXPECT_DOUBLE_EQ(measurements[0].required_limit_ms, 200.0);
    EXPECT_TRUE(measurements[0].within_limit);
}

TEST_F(FlightTestTimingDataCollectorTest, RecordModeTransition) {
    collector_->initialize(100.0);
    collector_->startCollection();

    TimingMeasurement::AircraftContext context;

    collector_->recordModeTransition(800.0, "HDG_HOLD", "ALT_HOLD", context);

    auto measurements = collector_->getMeasurements();
    EXPECT_EQ(measurements.size(), 1);
    EXPECT_EQ(measurements[0].timing_parameter, "MODE_TRANSITION_TIME");
    EXPECT_DOUBLE_EQ(measurements[0].measured_value_ms, 800.0);
    EXPECT_TRUE(measurements[0].within_limit);
}

TEST_F(FlightTestTimingDataCollectorTest, RecordWithoutCollectionDoesNothing) {
    collector_->initialize(100.0);

    TimingMeasurement::AircraftContext context;
    collector_->recordFCCCycleTime(15.0, context);

    auto measurements = collector_->getMeasurements();
    EXPECT_EQ(measurements.size(), 0);
}

TEST_F(FlightTestTimingDataCollectorTest, DataQualityMetrics) {
    collector_->initialize(100.0);
    collector_->startCollection();

    TimingMeasurement::AircraftContext context;
    for (int i = 0; i < 100; i++) {
        collector_->recordFCCCycleTime(15.0, context);
    }

    auto quality = collector_->getDataQuality();
    EXPECT_GT(quality.actual_sample_rate_hz, 0);
    EXPECT_EQ(quality.data_completeness_percent, 100.0);
    EXPECT_EQ(quality.dropped_samples, 0);
}

TEST_F(FlightTestTimingDataCollectorTest, CallbackInvoked) {
    collector_->initialize(100.0);

    int callback_count = 0;
    collector_->registerCallback([&callback_count](const TimingMeasurement& m) {
        callback_count++;
    });

    collector_->startCollection();

    TimingMeasurement::AircraftContext context;
    collector_->recordFCCCycleTime(15.0, context);
    collector_->recordFCCCycleTime(16.0, context);

    EXPECT_EQ(callback_count, 2);
}

class TimingAnalysisUtilsTest : public ::testing::Test {};

TEST_F(TimingAnalysisUtilsTest, CalculatePercentile) {
    std::vector<double> values = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};

    double p50 = TimingAnalysisUtils::calculatePercentile(values, 50.0);
    EXPECT_NEAR(p50, 5.5, 0.1);

    double p90 = TimingAnalysisUtils::calculatePercentile(values, 90.0);
    EXPECT_NEAR(p90, 9.1, 0.1);

    double p99 = TimingAnalysisUtils::calculatePercentile(values, 99.0);
    EXPECT_NEAR(p99, 9.91, 0.1);
}

TEST_F(TimingAnalysisUtilsTest, CalculatePercentileEmpty) {
    std::vector<double> values;
    double p50 = TimingAnalysisUtils::calculatePercentile(values, 50.0);
    EXPECT_DOUBLE_EQ(p50, 0.0);
}

TEST_F(TimingAnalysisUtilsTest, CalculateCorrelationCoefficient) {
    std::vector<double> x = {1, 2, 3, 4, 5};
    std::vector<double> y = {1, 2, 3, 4, 5};

    double corr = TimingAnalysisUtils::calculateCorrelationCoefficient(x, y);
    EXPECT_NEAR(corr, 1.0, 0.001);

    std::vector<double> y_neg = {5, 4, 3, 2, 1};
    double corr_neg = TimingAnalysisUtils::calculateCorrelationCoefficient(x, y_neg);
    EXPECT_NEAR(corr_neg, -1.0, 0.001);
}

TEST_F(TimingAnalysisUtilsTest, DetectOutliers) {
    std::vector<double> values = {10, 10, 10, 10, 10, 10, 10, 10, 10, 100};

    auto outliers = TimingAnalysisUtils::detectOutliers(values, 2.0);
    EXPECT_EQ(outliers.size(), 1);
    EXPECT_EQ(outliers[0], 9);
}

TEST_F(TimingAnalysisUtilsTest, CheckTrendStability) {
    std::vector<TimingMeasurement> measurements;
    for (int i = 0; i < 200; i++) {
        TimingMeasurement m;
        m.measured_value_ms = 15.0;
        measurements.push_back(m);
    }

    bool stable = TimingAnalysisUtils::checkTrendStability(measurements, 10.0);
    EXPECT_TRUE(stable);
}

TEST_F(TimingAnalysisUtilsTest, GenerateComplianceStatement) {
    std::vector<TimingTestCardResult> results;

    TimingTestCardResult result1;
    result1.all_criteria_passed = true;
    results.push_back(result1);

    TimingTestCardResult result2;
    result2.all_criteria_passed = true;
    results.push_back(result2);

    std::string statement = TimingAnalysisUtils::generateComplianceStatement(
        results, TimingTestCondition::NOMINAL);

    EXPECT_FALSE(statement.empty());
    EXPECT_NE(statement.find("comply"), std::string::npos);
}

TEST_F(TimingAnalysisUtilsTest, GenerateComplianceStatementFailure) {
    std::vector<TimingTestCardResult> results;

    TimingTestCardResult result1;
    result1.all_criteria_passed = false;
    results.push_back(result1);

    std::string statement = TimingAnalysisUtils::generateComplianceStatement(
        results, TimingTestCondition::NOMINAL);

    EXPECT_FALSE(statement.empty());
    EXPECT_NE(statement.find("not been demonstrated"), std::string::npos);
}

class CertificationReadinessTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = std::make_unique<FlightTestTimingProcedureManager>();

        config_.program_id = "TEST-PROG-001";
        config_.aircraft_type = "TEST-AC";
        config_.software_version = "1.0.0";

        manager_->initialize(config_);
    }

    std::unique_ptr<FlightTestTimingProcedureManager> manager_;
    FlightTestTimingConfig config_;
};

TEST_F(CertificationReadinessTest, InitialReadinessIsZero) {
    auto readiness = manager_->getCertificationReadiness();

    EXPECT_FALSE(readiness.nominal_tests_complete);
    EXPECT_FALSE(readiness.fault_tests_complete);
    EXPECT_FALSE(readiness.hil_correlation_complete);
}

TEST_F(CertificationReadinessTest, ReadinessHasOutstandingItems) {
    auto readiness = manager_->getCertificationReadiness();

    EXPECT_FALSE(readiness.outstanding_items.empty());
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
