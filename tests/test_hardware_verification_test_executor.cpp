#include <gtest/gtest.h>
#include "hardware_verification_test_executor.h"
#include "hardware_evidence_aggregator.h"
#include <filesystem>

namespace ap {
namespace hardware {
namespace verification {
namespace test {

namespace fs = std::filesystem;

class HardwareVerificationTestExecutorTest : public ::testing::Test {
protected:
    void SetUp() override {
        test_output_dir_ = "./test_hw_verification_output";
        fs::create_directories(test_output_dir_);

        executor_ = std::make_unique<HardwareVerificationTestExecutor>();

        HardwareTestExecutorConfig config;
        config.output_directory = test_output_dir_;
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.auto_generate_evidence = true;
        config.generate_html_reports = true;
        config.generate_json_results = true;

        executor_->initialize(config);
    }

    void TearDown() override {
        executor_->shutdown();
        fs::remove_all(test_output_dir_);
    }

    std::string test_output_dir_;
    std::unique_ptr<HardwareVerificationTestExecutor> executor_;
};

TEST_F(HardwareVerificationTestExecutorTest, InitializeShutdown) {
    auto executor = std::make_unique<HardwareVerificationTestExecutor>();

    HardwareTestExecutorConfig config;
    config.output_directory = test_output_dir_ + "/init_test";

    EXPECT_EQ(executor->initialize(config), StatusCode::OK);
    EXPECT_EQ(executor->shutdown(), StatusCode::OK);
}

TEST_F(HardwareVerificationTestExecutorTest, RegisterTestProcedure) {
    auto procedure = HardwareVerificationTestExecutorFactory::createARINC429TestProcedure(
        "TEST-BOARD-001", 4);

    EXPECT_EQ(executor_->registerTestProcedure(procedure), StatusCode::OK);

    auto retrieved = executor_->getTestProcedure(procedure.procedure_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->procedure_name, procedure.procedure_name);
    EXPECT_EQ(retrieved->steps.size(), procedure.steps.size());
}

TEST_F(HardwareVerificationTestExecutorTest, ExecuteTestWithSteps) {
    auto procedure = HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
        "TEST-BOARD-002");

    EXPECT_EQ(executor_->registerTestProcedure(procedure), StatusCode::OK);

    auto result = executor_->executeTest(
        procedure.procedure_id,
        "TEST-EXEC-001",
        TestEnvironment::BENCH_TEST,
        "Test Engineer");

    EXPECT_EQ(result.test_id, "TEST-EXEC-001");
    EXPECT_EQ(result.overall_status, HardwareTestStatus::IN_PROGRESS);

    HardwareTestStepResult step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.status = HardwareTestStatus::PASSED;
    step1.start_time = std::chrono::system_clock::now();
    step1.end_time = std::chrono::system_clock::now();
    step1.duration_ms = std::chrono::milliseconds(100);

    EXPECT_EQ(executor_->recordStepResult("TEST-EXEC-001", step1), StatusCode::OK);

    HardwareTestStepResult step2;
    step2.step_id = "STEP-002";
    step2.step_number = 2;
    step2.status = HardwareTestStatus::PASSED;
    step2.start_time = std::chrono::system_clock::now();
    step2.end_time = std::chrono::system_clock::now();
    step2.duration_ms = std::chrono::milliseconds(150);

    EXPECT_EQ(executor_->recordStepResult("TEST-EXEC-001", step2), StatusCode::OK);

    auto final_result = executor_->finalizeTest("TEST-EXEC-001", "Witness Engineer");

    EXPECT_EQ(final_result.overall_status, HardwareTestStatus::PASSED);
    EXPECT_EQ(final_result.total_steps, 2);
    EXPECT_EQ(final_result.passed_steps, 2);
    EXPECT_EQ(final_result.failed_steps, 0);
    EXPECT_DOUBLE_EQ(final_result.pass_rate, 100.0);
    EXPECT_EQ(final_result.witnessed_by, "Witness Engineer");
}

TEST_F(HardwareVerificationTestExecutorTest, ExecuteTestWithFailure) {
    auto procedure = HardwareVerificationTestExecutorFactory::createSignalIntegrityProcedure(
        "TEST-BOARD-003");

    EXPECT_EQ(executor_->registerTestProcedure(procedure), StatusCode::OK);

    executor_->executeTest(
        procedure.procedure_id,
        "TEST-EXEC-002",
        TestEnvironment::BENCH_TEST,
        "Test Engineer");

    HardwareTestStepResult step1;
    step1.step_id = "STEP-001";
    step1.step_number = 1;
    step1.status = HardwareTestStatus::PASSED;
    step1.start_time = std::chrono::system_clock::now();
    step1.end_time = std::chrono::system_clock::now();

    executor_->recordStepResult("TEST-EXEC-002", step1);

    EXPECT_EQ(executor_->markStepFailed(
        "TEST-EXEC-002", "STEP-001", "Rise time exceeded specification"), StatusCode::OK);

    auto final_result = executor_->finalizeTest("TEST-EXEC-002");

    EXPECT_EQ(final_result.overall_status, HardwareTestStatus::FAILED);
    EXPECT_EQ(final_result.failed_steps, 1);
    EXPECT_LT(final_result.pass_rate, 100.0);
}

TEST_F(HardwareVerificationTestExecutorTest, RecordMeasurements) {
    auto procedure = HardwareVerificationTestExecutorFactory::createARINC429TestProcedure(
        "TEST-BOARD-004", 2);

    executor_->registerTestProcedure(procedure);
    executor_->executeTest(procedure.procedure_id, "TEST-EXEC-003",
                          TestEnvironment::HIL, "Test Engineer");

    HardwareTestStepResult step;
    step.step_id = "STEP-001";
    step.step_number = 1;
    step.status = HardwareTestStatus::IN_PROGRESS;
    step.start_time = std::chrono::system_clock::now();

    executor_->recordStepResult("TEST-EXEC-003", step);

    HardwareTestResultDetail measurement;
    measurement.measurement_id = "MEAS-001";
    measurement.measurement_name = "Bit Rate";
    measurement.measurement_unit = "kbps";
    measurement.measured_value = 100.0;
    measurement.expected_min = 99.0;
    measurement.expected_max = 101.0;
    measurement.within_limits = true;

    EXPECT_EQ(executor_->recordMeasurement("TEST-EXEC-003", "STEP-001", measurement),
              StatusCode::OK);

    executor_->markStepPassed("TEST-EXEC-003", "STEP-001");
    auto result = executor_->finalizeTest("TEST-EXEC-003");

    ASSERT_FALSE(result.step_results.empty());
    ASSERT_FALSE(result.step_results[0].measurements.empty());
    EXPECT_EQ(result.step_results[0].measurements[0].measurement_name, "Bit Rate");
    EXPECT_TRUE(result.step_results[0].measurements[0].within_limits);
}

TEST_F(HardwareVerificationTestExecutorTest, GenerateResultFile) {
    auto procedure = HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
        "TEST-BOARD-005");

    executor_->registerTestProcedure(procedure);
    executor_->executeTest(procedure.procedure_id, "TEST-EXEC-004",
                          TestEnvironment::BENCH_TEST, "Test Engineer");

    HardwareTestStepResult step;
    step.step_id = "STEP-001";
    step.step_number = 1;
    step.status = HardwareTestStatus::PASSED;
    step.start_time = std::chrono::system_clock::now();
    step.end_time = std::chrono::system_clock::now();

    executor_->recordStepResult("TEST-EXEC-004", step);
    auto result = executor_->finalizeTest("TEST-EXEC-004");

    std::string json_path = test_output_dir_ + "/test_result.json";
    EXPECT_EQ(executor_->generateTestResultFile(result, json_path), StatusCode::OK);
    EXPECT_TRUE(fs::exists(json_path));

    std::string html_path = test_output_dir_ + "/test_report.html";
    EXPECT_EQ(executor_->generateHTMLReport(result, html_path), StatusCode::OK);
    EXPECT_TRUE(fs::exists(html_path));
}

TEST_F(HardwareVerificationTestExecutorTest, ExecuteTestSuite) {
    auto proc1 = HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
        "BOARD-001");
    auto proc2 = HardwareVerificationTestExecutorFactory::createSignalIntegrityProcedure(
        "BOARD-001");

    executor_->registerTestProcedure(proc1);
    executor_->registerTestProcedure(proc2);

    std::vector<std::string> procedures = {proc1.procedure_id, proc2.procedure_id};

    auto suite_result = executor_->executeTestSuite(
        procedures,
        "SUITE-001",
        "COMPONENT-001",
        TestEnvironment::BENCH_TEST,
        "Test Engineer");

    EXPECT_EQ(suite_result.suite_id, "SUITE-001");
    EXPECT_EQ(suite_result.component_id, "COMPONENT-001");
    EXPECT_EQ(suite_result.test_results.size(), 2);
}

TEST_F(HardwareVerificationTestExecutorTest, RequirementsTraceability) {
    auto procedure = HardwareVerificationTestExecutorFactory::createSensorInterfaceTestProcedure(
        "BOARD-002", "AIRSPEED");

    executor_->registerTestProcedure(procedure);
    executor_->executeTest(procedure.procedure_id, "TEST-EXEC-005",
                          TestEnvironment::HIL, "Test Engineer");

    executor_->linkToRequirement("TEST-EXEC-005", "FR-SIF-01");
    executor_->linkToRequirement("TEST-EXEC-005", "PR-SIF-01");

    auto tests = executor_->getTestsForRequirement("FR-SIF-01");
    EXPECT_FALSE(tests.empty());
    EXPECT_EQ(tests[0], "TEST-EXEC-005");
}

TEST_F(HardwareVerificationTestExecutorTest, ExecutionStatistics) {
    auto procedure = HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
        "BOARD-003");

    executor_->registerTestProcedure(procedure);

    for (int i = 0; i < 3; i++) {
        std::string test_id = "TEST-STATS-" + std::to_string(i);
        executor_->executeTest(procedure.procedure_id, test_id,
                              TestEnvironment::BENCH_TEST, "Test Engineer");

        HardwareTestStepResult step;
        step.step_id = "STEP-001";
        step.step_number = 1;
        step.status = (i < 2) ? HardwareTestStatus::PASSED : HardwareTestStatus::FAILED;
        step.start_time = std::chrono::system_clock::now();
        step.end_time = std::chrono::system_clock::now();

        executor_->recordStepResult(test_id, step);
        executor_->finalizeTest(test_id);
    }

    auto stats = executor_->getExecutionStatistics();

    EXPECT_EQ(stats["total_tests"], 3.0);
    EXPECT_EQ(stats["passed_tests"], 2.0);
    EXPECT_EQ(stats["failed_tests"], 1.0);
    EXPECT_NEAR(stats["overall_pass_rate"], 66.67, 0.1);
}

TEST_F(HardwareVerificationTestExecutorTest, DALCompliance) {
    auto executor = HardwareVerificationTestExecutorFactory::createDALAExecutor(
        test_output_dir_ + "/dal_a");

    ASSERT_NE(executor, nullptr);

    auto procedure = HardwareVerificationTestExecutorFactory::createPOSTVerificationProcedure(
        "DAL-A-BOARD");

    executor->registerTestProcedure(procedure);
    executor->executeTest(procedure.procedure_id, "DAL-A-TEST",
                         TestEnvironment::HIL, "DAL A Engineer");

    HardwareTestStepResult step;
    step.step_id = "STEP-001";
    step.step_number = 1;
    step.status = HardwareTestStatus::PASSED;
    step.start_time = std::chrono::system_clock::now();
    step.end_time = std::chrono::system_clock::now();

    executor->recordStepResult("DAL-A-TEST", step);
    executor->finalizeTest("DAL-A-TEST");

    executor->shutdown();
}

class HardwareEvidenceAggregatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        test_output_dir_ = "./test_hw_evidence_output";
        fs::create_directories(test_output_dir_);

        aggregator_ = std::make_unique<evidence::HardwareEvidenceAggregator>();

        evidence::EvidenceAggregatorConfig config;
        config.output_directory = test_output_dir_;
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.generate_html_reports = true;
        config.generate_json_summaries = true;

        aggregator_->initialize(config);
    }

    void TearDown() override {
        aggregator_->shutdown();
        fs::remove_all(test_output_dir_);
    }

    std::string test_output_dir_;
    std::unique_ptr<evidence::HardwareEvidenceAggregator> aggregator_;
};

TEST_F(HardwareEvidenceAggregatorTest, CollectTestResult) {
    HardwareTestCaseResult test_result;
    test_result.test_id = "TEST-001";
    test_result.test_name = "ARINC 429 Interface Test";
    test_result.overall_status = HardwareTestStatus::PASSED;
    test_result.execution_end = std::chrono::system_clock::now();
    test_result.executed_by = "Test Engineer";
    test_result.pass_rate = 100.0;
    test_result.verified_requirements = {"IR-FCC-01", "IR-SIF-01"};

    auto record = aggregator_->collectTestResult(test_result);

    EXPECT_FALSE(record.record_id.empty());
    EXPECT_EQ(record.test_id, "TEST-001");
    EXPECT_TRUE(record.passed);
    EXPECT_EQ(record.result_status, "PASSED");
    EXPECT_DOUBLE_EQ(record.pass_percentage, 100.0);
}

TEST_F(HardwareEvidenceAggregatorTest, CollectSuiteResults) {
    HardwareTestSuiteResult suite_result;
    suite_result.suite_id = "SUITE-001";
    suite_result.component_id = "COMP-001";
    suite_result.execution_date = std::chrono::system_clock::now();

    HardwareTestCaseResult test1;
    test1.test_id = "TEST-001";
    test1.test_name = "Test 1";
    test1.overall_status = HardwareTestStatus::PASSED;
    test1.pass_rate = 100.0;
    suite_result.test_results.push_back(test1);

    HardwareTestCaseResult test2;
    test2.test_id = "TEST-002";
    test2.test_name = "Test 2";
    test2.overall_status = HardwareTestStatus::PASSED;
    test2.pass_rate = 100.0;
    suite_result.test_results.push_back(test2);

    auto records = aggregator_->collectSuiteResults(suite_result);

    EXPECT_EQ(records.size(), 2);
    EXPECT_TRUE(records[0].passed);
    EXPECT_TRUE(records[1].passed);
}

TEST_F(HardwareEvidenceAggregatorTest, GenerateComponentSummary) {
    HardwareTestSuiteResult suite_result;
    suite_result.suite_id = "SUITE-002";
    suite_result.component_id = "COMP-002";
    suite_result.execution_date = std::chrono::system_clock::now();

    HardwareTestCaseResult test;
    test.test_id = "TEST-003";
    test.test_name = "Component Test";
    test.overall_status = HardwareTestStatus::PASSED;
    test.pass_rate = 100.0;
    test.verified_requirements = {"REQ-001"};
    suite_result.test_results.push_back(test);

    aggregator_->collectSuiteResults(suite_result);

    auto summary = aggregator_->generateComponentSummary("COMP-002");

    EXPECT_EQ(summary.component_id, "COMP-002");
    EXPECT_EQ(summary.total_test_cases, 1);
    EXPECT_EQ(summary.passed_test_cases, 1);
    EXPECT_DOUBLE_EQ(summary.test_pass_rate, 100.0);
}

TEST_F(HardwareEvidenceAggregatorTest, GenerateCertificationPackage) {
    HardwareTestSuiteResult suite;
    suite.suite_id = "SUITE-003";
    suite.component_id = "COMP-003";
    suite.component_name = "Test Component";
    suite.dal_level = HardwareDAL::LEVEL_B;

    HardwareTestCaseResult test;
    test.test_id = "TEST-004";
    test.test_name = "Package Test";
    test.overall_status = HardwareTestStatus::PASSED;
    test.pass_rate = 100.0;
    test.approved = true;
    suite.test_results.push_back(test);

    aggregator_->collectSuiteResults(suite);

    auto package = aggregator_->generateCertificationPackage(
        "Test Package",
        {"COMP-003"},
        "Package Generator");

    EXPECT_FALSE(package.package_id.empty());
    EXPECT_EQ(package.package_name, "Test Package");
    EXPECT_EQ(package.total_components, 1);
    EXPECT_EQ(package.total_tests, 1);
    EXPECT_EQ(package.passed_tests, 1);
}

TEST_F(HardwareEvidenceAggregatorTest, ExportEvidencePackage) {
    HardwareTestSuiteResult suite;
    suite.suite_id = "SUITE-004";
    suite.component_id = "COMP-004";
    suite.component_name = "Export Test Component";

    HardwareTestCaseResult test;
    test.test_id = "TEST-005";
    test.test_name = "Export Test";
    test.overall_status = HardwareTestStatus::PASSED;
    test.pass_rate = 100.0;
    test.approved = true;
    suite.test_results.push_back(test);

    aggregator_->collectSuiteResults(suite);

    auto package = aggregator_->generateCertificationPackage(
        "Export Test Package",
        {"COMP-004"},
        "Exporter");

    std::string export_dir = test_output_dir_ + "/export";
    auto status = aggregator_->exportEvidencePackage(package, export_dir);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(fs::exists(export_dir + "/" + package.package_id));
    EXPECT_TRUE(fs::exists(export_dir + "/" + package.package_id + "/MANIFEST.txt"));
}

TEST_F(HardwareEvidenceAggregatorTest, EvidenceStatistics) {
    HardwareTestSuiteResult suite;
    suite.suite_id = "SUITE-005";
    suite.component_id = "COMP-005";

    for (int i = 0; i < 5; i++) {
        HardwareTestCaseResult test;
        test.test_id = "TEST-STAT-" + std::to_string(i);
        test.test_name = "Statistics Test " + std::to_string(i);
        test.overall_status = (i < 4) ? HardwareTestStatus::PASSED : HardwareTestStatus::FAILED;
        test.pass_rate = (i < 4) ? 100.0 : 0.0;
        suite.test_results.push_back(test);
    }

    aggregator_->collectSuiteResults(suite);

    auto stats = aggregator_->getEvidenceStatistics();

    EXPECT_EQ(stats["total_pass_fail_records"], 5.0);
    EXPECT_EQ(stats["passed_tests"], 4.0);
    EXPECT_EQ(stats["failed_tests"], 1.0);
    EXPECT_NEAR(stats["overall_pass_rate"], 80.0, 0.1);
}

TEST_F(HardwareEvidenceAggregatorTest, LinkEvidenceToRequirement) {
    std::string test_file = test_output_dir_ + "/test_evidence.txt";
    std::ofstream file(test_file);
    file << "Test evidence content";
    file.close();

    auto record = aggregator_->collectEvidenceFile(
        test_file,
        evidence::DO254EvidenceCategory::VERIFICATION_RESULTS,
        "Test evidence file",
        "Collector");

    EXPECT_EQ(aggregator_->linkEvidenceToRequirement(record.file_id, "REQ-001"),
              StatusCode::OK);

    auto evidence = aggregator_->getEvidenceForRequirement("REQ-001");
    EXPECT_FALSE(evidence.empty());
    EXPECT_EQ(evidence[0].file_id, record.file_id);
}

TEST_F(HardwareEvidenceAggregatorTest, FactoryMethods) {
    auto dal_a_aggregator = evidence::HardwareEvidenceAggregatorFactory::createDALAAggregator(
        test_output_dir_ + "/dal_a");
    ASSERT_NE(dal_a_aggregator, nullptr);

    auto dal_b_aggregator = evidence::HardwareEvidenceAggregatorFactory::createDALBAggregator(
        test_output_dir_ + "/dal_b");
    ASSERT_NE(dal_b_aggregator, nullptr);

    dal_a_aggregator->shutdown();
    dal_b_aggregator->shutdown();
}

} // namespace test
} // namespace verification
} // namespace hardware
} // namespace ap
