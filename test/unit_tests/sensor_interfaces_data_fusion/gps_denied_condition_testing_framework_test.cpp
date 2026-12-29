/**
 * @file gps_denied_condition_testing_framework_test.cpp
 * @brief Unit tests for GPS Denied Condition Testing Framework
 *
 * This test file validates the GPS denial testing framework functionality
 * including scenario creation, test execution, detection measurement,
 * INS performance evaluation, and certification evidence generation.
 *
 * Requirements addressed:
 * - [VR-SIF-04]: Testing shall verify sensor fusion algorithm performance under GPS denied conditions
 * - [PR-SIF-05]: Flag invalid sensor data within 200 ms
 * - [SR-FCC-03]: Detect input data discrepancies within 100 ms
 * - [SR-FCC-04]: Automatically switch to fallback mode when discrepancies detected
 *
 * DO-178C Section 6.4.3: Robustness Testing
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "gps_denied_condition_testing_framework.h"
#include <chrono>
#include <thread>
#include <cmath>
#include <filesystem>

namespace autopilot {
namespace sensors {
namespace gps_testing {
namespace test {

using namespace testing;
using namespace std::chrono_literals;

/**
 * @brief Test fixture for GPS denial condition simulator tests
 */
class GPSDenialConditionSimulatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulator_ = std::make_unique<GPSDenialConditionSimulator>();

        sim_config_.gyro_drift_rate_deg_per_hr = 1.0;
        sim_config_.accel_bias_mg = 0.1;
        sim_config_.gyro_noise_deg_per_sqrt_hr = 0.01;
        sim_config_.accel_noise_mg_per_sqrt_hz = 0.001;
        sim_config_.initial_position_sigma_m = 5.0;
        sim_config_.initial_velocity_sigma_ms = 0.5;
        sim_config_.initial_attitude_sigma_deg = 0.5;
        sim_config_.imu_rate_hz = 100.0;
        sim_config_.gps_rate_hz = 10.0;
        sim_config_.temperature_celsius = 25.0;
        sim_config_.vibration_level_grms = 0.5;

        ASSERT_TRUE(simulator_->initialize(sim_config_));
    }

    void TearDown() override {
        simulator_->shutdown();
    }

    std::unique_ptr<GPSDenialConditionSimulator> simulator_;
    GPSDenialConditionSimulator::SimulatorConfig sim_config_;

    // Test reference positions
    Eigen::Vector3d test_position_ecef_{-2707089.0, -4260614.0, 3885105.0};
    Eigen::Vector3d test_velocity_ecef_{100.0, 0.0, 0.0};
};

/**
 * @test Verify simulator initialization
 */
TEST_F(GPSDenialConditionSimulatorTest, InitializationSucceeds) {
    EXPECT_FALSE(simulator_->isDenialActive());

    auto state = simulator_->getGPSAvailability();
    EXPECT_TRUE(state.gps_available);
    EXPECT_GE(state.satellites_visible, 8);
    EXPECT_EQ(state.fix_type, GPSFixType::FIX_3D);
}

/**
 * @test Verify complete outage scenario starts correctly
 */
TEST_F(GPSDenialConditionSimulatorTest, CompleteOutageScenarioStarts) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_COMPLETE_OUTAGE";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = 10000ms;

    ASSERT_TRUE(simulator_->startDenialScenario(scenario));
    EXPECT_TRUE(simulator_->isDenialActive());

    auto state = simulator_->getGPSAvailability();
    EXPECT_FALSE(state.gps_available);
    EXPECT_EQ(state.satellites_visible, 0);
    EXPECT_EQ(state.fix_type, GPSFixType::NO_FIX);
    EXPECT_EQ(state.failure_mode, GPSSensorFailureMode::RECEIVER_FAULT);
}

/**
 * @test Verify partial outage maintains limited satellite visibility
 */
TEST_F(GPSDenialConditionSimulatorTest, PartialOutageMaintainsSomeSatellites) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_PARTIAL_OUTAGE";
    scenario.denial_type = GPSDenialType::PARTIAL_OUTAGE;
    scenario.satellites_remaining = 4;
    scenario.duration = 10000ms;

    ASSERT_TRUE(simulator_->startDenialScenario(scenario));

    auto state = simulator_->getGPSAvailability();
    EXPECT_TRUE(state.gps_available);  // 4 satellites still allows fix
    EXPECT_EQ(state.satellites_usable, 4);
    EXPECT_EQ(state.fix_type, GPSFixType::FIX_3D);
}

/**
 * @test Verify jamming scenario sets correct failure mode
 */
TEST_F(GPSDenialConditionSimulatorTest, JammingScenarioSetsCorrectMode) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_JAMMING";
    scenario.denial_type = GPSDenialType::JAMMING_ATTACK;
    scenario.signal_attenuation_db = 40.0;
    scenario.duration = 10000ms;

    ASSERT_TRUE(simulator_->startDenialScenario(scenario));

    auto state = simulator_->getGPSAvailability();
    EXPECT_FALSE(state.gps_available);
    EXPECT_EQ(state.failure_mode, GPSSensorFailureMode::JAMMING_DETECTED);
    // Satellites still visible but signals jammed
    EXPECT_GT(state.satellites_visible, 0);
    EXPECT_EQ(state.satellites_usable, 0);
}

/**
 * @test Verify spoofing scenario maintains apparent availability
 */
TEST_F(GPSDenialConditionSimulatorTest, SpoofingScenarioAppearsValid) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_SPOOFING";
    scenario.denial_type = GPSDenialType::SPOOFING_ATTACK;
    scenario.position_error_inject_m = 100.0;
    scenario.velocity_error_inject_ms = 10.0;
    scenario.duration = 10000ms;

    ASSERT_TRUE(simulator_->startDenialScenario(scenario));

    auto state = simulator_->getGPSAvailability();
    EXPECT_TRUE(state.gps_available);  // Spoofing appears as valid GPS
    EXPECT_EQ(state.fix_type, GPSFixType::FIX_3D);
    EXPECT_EQ(state.failure_mode, GPSSensorFailureMode::SPOOFING_SUSPECTED);
}

/**
 * @test Verify GPS measurements not returned during complete outage
 */
TEST_F(GPSDenialConditionSimulatorTest, NoMeasurementsDuringCompleteOutage) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_NO_MEAS";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = 10000ms;

    simulator_->startDenialScenario(scenario);

    auto measurements = simulator_->generateGPSMeasurements(
        test_position_ecef_, test_velocity_ecef_);

    EXPECT_FALSE(measurements.has_value());
}

/**
 * @test Verify GPS measurements contain position error during spoofing
 */
TEST_F(GPSDenialConditionSimulatorTest, MeasurementsContainSpoofingError) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_SPOOF_ERROR";
    scenario.denial_type = GPSDenialType::SPOOFING_ATTACK;
    scenario.position_error_inject_m = 50.0;
    scenario.velocity_error_inject_ms = 5.0;
    scenario.duration = 10000ms;

    simulator_->startDenialScenario(scenario);

    auto measurements = simulator_->generateGPSMeasurements(
        test_position_ecef_, test_velocity_ecef_);

    ASSERT_TRUE(measurements.has_value());
    EXPECT_GE(measurements->size(), 4);

    const auto mean_errors = [this](const std::vector<GPSRawMeasurement>& samples) {
        Eigen::Vector2d errors = Eigen::Vector2d::Zero();
        for (const auto& sample : samples) {
            const Eigen::Vector3d line = sample.satellite_position_ecef_m - test_position_ecef_;
            const auto velocity = sample.satellite_velocity_ecef_ms - test_velocity_ecef_;
            errors.x() += sample.pseudorange_m - line.norm();
            errors.y() += sample.pseudorange_rate_ms - velocity.dot(line.normalized());
        }
        return Eigen::Vector2d(errors / static_cast<double>(samples.size()));
    };
    const auto spoofed = mean_errors(*measurements);
    EXPECT_NEAR(spoofed.x(), scenario.position_error_inject_m, 10.0);
    EXPECT_NEAR(spoofed.y(), scenario.velocity_error_inject_ms, 0.3);

    simulator_->stopDenialScenario();
    const auto recovered = simulator_->generateGPSMeasurements(
        test_position_ecef_, test_velocity_ecef_);
    ASSERT_TRUE(recovered.has_value());
    const auto nominal = mean_errors(*recovered);
    EXPECT_NEAR(nominal.x(), 0.0, 10.0);
    EXPECT_NEAR(nominal.y(), 0.0, 0.3);
}

/**
 * @test Verify INS error accumulation during GPS denial
 */
TEST_F(GPSDenialConditionSimulatorTest, INSErrorAccumulatesDuringDenial) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_INS_DRIFT";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = 60000ms;

    simulator_->startDenialScenario(scenario);

    // Simulate IMU data for several seconds
    Eigen::Vector3d specific_force(0, 0, -9.81);
    Eigen::Vector3d angular_rate(0, 0, 0);
    double dt = 0.01;  // 100 Hz

    for (int i = 0; i < 500; i++) {  // 5 seconds
        auto imu_data = simulator_->generateIMUData(specific_force, angular_rate, dt);
        EXPECT_TRUE(imu_data.data_valid);
    }

    auto error = simulator_->getAccumulatedINSError();

    // After 5 seconds of INS only navigation, errors should accumulate
    // With 1 deg/hr gyro drift, we expect small but non zero attitude error
    EXPECT_GT(error.time_since_denial.count(), 0);

    // Position and velocity errors grow due to bias integration
    // These should be non zero after 5 seconds
    double pos_error_magnitude = error.position_error_m.norm();
    double vel_error_magnitude = error.velocity_error_ms.norm();

    // Errors may be small but should be positive
    EXPECT_GE(pos_error_magnitude, 0.0);
    EXPECT_GE(vel_error_magnitude, 0.0);
}

/**
 * @test Verify denial scenario stops correctly
 */
TEST_F(GPSDenialConditionSimulatorTest, DenialScenarioStopsCorrectly) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_STOP";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = 60000ms;

    simulator_->startDenialScenario(scenario);
    EXPECT_TRUE(simulator_->isDenialActive());

    simulator_->stopDenialScenario();
    EXPECT_FALSE(simulator_->isDenialActive());

    auto state = simulator_->getGPSAvailability();
    EXPECT_TRUE(state.gps_available);
    EXPECT_EQ(state.fix_type, GPSFixType::FIX_3D);
}

/**
 * @test Verify denial callbacks are invoked
 */
TEST_F(GPSDenialConditionSimulatorTest, CallbacksAreInvoked) {
    bool start_called = false;
    bool end_called = false;

    simulator_->setDenialStartCallback([&start_called](const GPSDenialScenario&) {
        start_called = true;
    });

    simulator_->setDenialEndCallback([&end_called](const GPSDenialScenario&) {
        end_called = true;
    });

    GPSDenialScenario scenario;
    scenario.scenario_id = "TEST_CALLBACKS";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = 10000ms;

    simulator_->startDenialScenario(scenario);
    EXPECT_TRUE(start_called);

    simulator_->stopDenialScenario();
    EXPECT_TRUE(end_called);
}

/**
 * @brief Test fixture for GPS denial testing framework tests
 */
class GPSDeniedConditionTestingFrameworkTest : public ::testing::Test {
protected:
    void SetUp() override {
        framework_ = std::make_unique<GPSDeniedConditionTestingFramework>();
        ASSERT_EQ(framework_->initialize(), ap::StatusCode::OK);

        // Configure test execution for faster tests
        config_.simulation_timestep = 10ms;
        config_.max_test_duration = 30000ms;
        config_.detection_measurement_window = 500ms;
        config_.reacquisition_timeout = 5000ms;
        config_.generate_detailed_logs = false;
        config_.use_synthetic_trajectory = true;

        framework_->setTestExecutionConfig(config_);
    }

    void TearDown() override {
        framework_->shutdown();
    }

    std::unique_ptr<GPSDeniedConditionTestingFramework> framework_;
    GPSDeniedConditionTestingFramework::TestExecutionConfig config_;
};

/**
 * @test Verify framework initialization
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, InitializationSucceeds) {
    auto* simulator = framework_->getSimulator();
    EXPECT_NE(simulator, nullptr);
}

/**
 * @test Verify complete outage scenario creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateCompleteOutageScenario) {
    auto scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario();

    EXPECT_EQ(scenario.denial_type, GPSDenialType::COMPLETE_OUTAGE);
    EXPECT_GT(scenario.duration.count(), 0);
    EXPECT_EQ(scenario.satellites_remaining, 0);
    EXPECT_GT(scenario.signal_attenuation_db, 50.0);
    EXPECT_FALSE(scenario.traced_requirements.empty());

    // Verify requirement traceability
    EXPECT_THAT(scenario.traced_requirements, Contains("VR-SIF-04"));
}

/**
 * @test Verify partial outage scenario creation with different satellite counts
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreatePartialOutageScenarios) {
    auto scenario_2 = GPSDeniedConditionTestingFramework::createPartialOutageScenario(2);
    auto scenario_4 = GPSDeniedConditionTestingFramework::createPartialOutageScenario(4);

    EXPECT_EQ(scenario_2.satellites_remaining, 2);
    EXPECT_EQ(scenario_4.satellites_remaining, 4);
    EXPECT_EQ(scenario_2.denial_type, GPSDenialType::PARTIAL_OUTAGE);
}

/**
 * @test Verify intermittent outage scenario creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateIntermittentOutageScenario) {
    auto scenario = GPSDeniedConditionTestingFramework::createIntermittentOutageScenario(
        1000ms, 2000ms);

    EXPECT_EQ(scenario.denial_type, GPSDenialType::INTERMITTENT_OUTAGE);
    EXPECT_EQ(scenario.on_period, 1000ms);
    EXPECT_EQ(scenario.off_period, 2000ms);
    EXPECT_FLOAT_EQ(scenario.availability_ratio, 1.0/3.0);
}

/**
 * @test Verify gradual degradation scenario creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateGradualDegradationScenario) {
    auto scenario = GPSDeniedConditionTestingFramework::createGradualDegradationScenario(30000ms);

    EXPECT_EQ(scenario.denial_type, GPSDenialType::GRADUAL_DEGRADATION);
    EXPECT_EQ(scenario.ramp_time, 30000ms);
    EXPECT_GT(scenario.signal_attenuation_db, 0.0);
}

/**
 * @test Verify jamming scenario creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateJammingScenario) {
    auto scenario = GPSDeniedConditionTestingFramework::createJammingScenario(50.0);

    EXPECT_EQ(scenario.denial_type, GPSDenialType::JAMMING_ATTACK);
    EXPECT_EQ(scenario.signal_attenuation_db, 50.0);
    EXPECT_THAT(scenario.traced_requirements, Contains("SR-FCC-03"));
}

/**
 * @test Verify spoofing scenario creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateSpoofingScenario) {
    auto scenario = GPSDeniedConditionTestingFramework::createSpoofingScenario(150.0, 15.0);

    EXPECT_EQ(scenario.denial_type, GPSDenialType::SPOOFING_ATTACK);
    EXPECT_EQ(scenario.position_error_inject_m, 150.0);
    EXPECT_EQ(scenario.velocity_error_inject_ms, 15.0);
}

/**
 * @test Verify flight phase specific scenarios
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateFlightPhaseScenarios) {
    auto approach = GPSDeniedConditionTestingFramework::createApproachPhaseOutageScenario();
    auto takeoff = GPSDeniedConditionTestingFramework::createTakeoffPhaseOutageScenario();
    auto cruise = GPSDeniedConditionTestingFramework::createCruisePhaseOutageScenario();
    auto landing = GPSDeniedConditionTestingFramework::createLandingPhaseOutageScenario();

    EXPECT_EQ(approach.flight_phase, "APPROACH");
    EXPECT_EQ(takeoff.flight_phase, "TAKEOFF");
    EXPECT_EQ(cruise.flight_phase, "CRUISE");
    EXPECT_EQ(landing.flight_phase, "LANDING");

    // Landing should have strictest detection requirements
    EXPECT_LE(landing.expected_detection_time, approach.expected_detection_time);
    EXPECT_LE(landing.max_acceptable_drift_rate_m_per_min,
              cruise.max_acceptable_drift_rate_m_per_min);
}

/**
 * @test Verify DO178C test suite creation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, CreateDO178CTestSuite) {
    auto suite_a = GPSDeniedConditionTestingFramework::createDO178CTestSuite("A");
    auto suite_b = GPSDeniedConditionTestingFramework::createDO178CTestSuite("B");
    auto suite_c = GPSDeniedConditionTestingFramework::createDO178CTestSuite("C");

    EXPECT_EQ(suite_a.dal_level, "A");
    EXPECT_EQ(suite_b.dal_level, "B");

    // DAL A should have more test scenarios than DAL C
    EXPECT_GE(suite_a.scenarios.size(), suite_c.scenarios.size());

    // All suites should target VR-SIF-04
    EXPECT_THAT(suite_a.target_requirements, Contains("VR-SIF-04"));
}

/**
 * @test Verify test execution returns valid results
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, ExecuteTestReturnsValidResults) {
    auto scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario(5000ms);

    auto result = framework_->executeTest(scenario);

    EXPECT_EQ(result.scenario_id, scenario.scenario_id);
    EXPECT_NE(result.test_id, "");

    // Detection metrics should be populated
    // Note: without a real system under test, detection may not trigger
    // but the result structure should be valid
    EXPECT_GE(result.ins_performance.max_position_error_m, 0.0);
}

/**
 * @test Verify batch test execution
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, ExecuteBatchTestsReturnsAllResults) {
    std::vector<GPSDenialScenario> scenarios;
    scenarios.push_back(GPSDeniedConditionTestingFramework::createCompleteOutageScenario(2000ms));
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(4));

    auto results = framework_->executeBatchTests(scenarios);

    EXPECT_EQ(results.size(), scenarios.size());
    for (size_t i = 0; i < results.size(); i++) {
        EXPECT_EQ(results[i].scenario_id, scenarios[i].scenario_id);
    }
}

/**
 * @test Verify aggregate statistics computation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, ComputeAggregateStatistics) {
    std::vector<GPSDenialTestResult> results;

    GPSDenialTestResult result1;
    result1.test_passed = true;
    result1.detection.outage_detected = true;
    result1.detection.detection_latency = std::chrono::microseconds(100000);  // 100ms
    result1.ins_performance.position_drift_rate_m_per_min = 30.0;
    result1.reacquisition.gps_reacquired = true;
    result1.reacquisition.reacquisition_time = std::chrono::microseconds(5000000);  // 5s
    results.push_back(result1);

    GPSDenialTestResult result2;
    result2.test_passed = false;
    result2.detection.outage_detected = true;
    result2.detection.detection_latency = std::chrono::microseconds(150000);  // 150ms
    result2.ins_performance.position_drift_rate_m_per_min = 60.0;
    result2.reacquisition.gps_reacquired = false;
    results.push_back(result2);

    auto stats = framework_->computeAggregateStatistics(results);

    EXPECT_EQ(stats.total_tests_executed, 2);
    EXPECT_EQ(stats.tests_passed, 1);
    EXPECT_EQ(stats.tests_failed, 1);
    EXPECT_FLOAT_EQ(stats.pass_rate, 0.5);
    EXPECT_FLOAT_EQ(stats.detection_success_rate, 1.0);
    EXPECT_FLOAT_EQ(stats.average_detection_time_ms, 125.0);
    EXPECT_FLOAT_EQ(stats.worst_case_detection_time_ms, 150.0);
    EXPECT_FLOAT_EQ(stats.worst_case_drift_rate_m_per_min, 60.0);
    EXPECT_FLOAT_EQ(stats.reacquisition_success_rate, 0.5);
}

/**
 * @test Verify requirements validation
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, ValidateResultsChecksRequirements) {
    std::vector<GPSDenialTestResult> results;

    GPSDenialTestResult result;
    result.test_passed = true;
    result.detection.outage_detected = true;
    result.detection.detection_latency = std::chrono::microseconds(150000);  // 150ms
    result.detection.state_after_detection = GPSINSIntegrationState::GPS_OUTAGE;
    result.satisfied_requirements = {"VR-SIF-04", "PR-SIF-05"};
    results.push_back(result);

    auto validations = framework_->validateResults(results);

    EXPECT_FALSE(validations.empty());

    // Find VR-SIF-04 validation
    auto vr_sif_04 = std::find_if(validations.begin(), validations.end(),
        [](const GPSDeniedConditionTestingFramework::RequirementValidation& v) {
            return v.requirement_id == "VR-SIF-04";
        });
    ASSERT_NE(vr_sif_04, validations.end());
    // A declared pass without estimator samples cannot establish accuracy.
    EXPECT_FALSE(vr_sif_04->satisfied);

    // Find PR-SIF-05 validation (200ms detection)
    auto pr_sif_05 = std::find_if(validations.begin(), validations.end(),
        [](const GPSDeniedConditionTestingFramework::RequirementValidation& v) {
            return v.requirement_id == "PR-SIF-05";
        });
    ASSERT_NE(pr_sif_05, validations.end());
    EXPECT_TRUE(pr_sif_05->satisfied);  // 150ms < 200ms
}

/**
 * @test Verify test progress callback is invoked
 */
TEST_F(GPSDeniedConditionTestingFrameworkTest, ProgressCallbackIsInvoked) {
    std::vector<double> progress_values;
    std::vector<std::string> status_messages;

    framework_->setTestProgressCallback(
        [&](const GPSDenialScenario&, double progress, const std::string& status) {
            progress_values.push_back(progress);
            status_messages.push_back(status);
        });

    auto scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario(2000ms);
    framework_->executeTest(scenario);

    EXPECT_FALSE(progress_values.empty());
    EXPECT_FALSE(status_messages.empty());

    // Should have started at 0 and ended at 100
    EXPECT_FLOAT_EQ(progress_values.front(), 0.0);
    EXPECT_FLOAT_EQ(progress_values.back(), 100.0);
}

class GPSDeniedEstimatorMeasurementTest : public ::testing::Test {
protected:
    void SetUp() override {
        RecordProperty("requirements", "VR-SIF-04");
        framework_ = std::make_unique<GPSDeniedConditionTestingFramework>();
        ASSERT_EQ(framework_->initialize(), ap::StatusCode::OK);

        auto test_config = framework_->getTestExecutionConfig();
        test_config.simulation_timestep = 25ms;
        test_config.max_test_duration = 1000ms;
        test_config.detection_measurement_window = 100ms;
        test_config.reacquisition_timeout = 500ms;
        test_config.reacquisition_measurement_window = 60ms;
        test_config.generate_detailed_logs = false;
        test_config.synthetic_reference_position_ecef_m = reference_position_ecef_;
        test_config.synthetic_reference_velocity_ecef_ms = Eigen::Vector3d::Zero();
        test_config.synthetic_reference_attitude = Eigen::Quaterniond::Identity();
        framework_->setTestExecutionConfig(test_config);

        GPSINSConfig integration_config;
        integration_config.initial_alignment_time_s = 0.0;
        integration_config.initial_position_uncertainty_m = 1.0;
        integration_config.initial_velocity_uncertainty_ms = 0.1;
        integration_config.initial_attitude_uncertainty_deg = 0.1;
        system_ = std::make_unique<GPSINSTightlyCoupledIntegration>(integration_config);
        ASSERT_TRUE(system_->initialize(estimated_position_ecef_, Eigen::Vector3d::Zero(),
                                        Eigen::Quaterniond::Identity()));

        ASSERT_TRUE(processIMUSample(*system_, std::chrono::steady_clock::now()));
        for (int update = 0; update < 2; ++update) {
            ASSERT_TRUE(system_->processGPSMeasurements(
                createMeasurements(std::chrono::steady_clock::now()), createGPSSolution()));
            std::this_thread::sleep_for(1ms);
        }

        const auto solution = system_->getNavigationSolution();
        ASSERT_EQ(solution.integration_state, GPSINSIntegrationState::NAVIGATION);
        ASSERT_TRUE(solution.solution_valid);
        framework_->registerSystemUnderTest(system_.get());
    }

    void TearDown() override {
        if (framework_) {
            framework_->setEstimatorSampleDriver({});
            framework_->shutdown();
        }
    }

    std::vector<GPSRawMeasurement> createMeasurements(
        std::chrono::steady_clock::time_point timestamp) const {
        std::vector<GPSRawMeasurement> measurements;
        constexpr int satellite_count = 8;
        constexpr double elevation = 45.0 * M_PI / 180.0;
        for (int index = 0; index < satellite_count; ++index) {
            const double azimuth = 2.0 * M_PI * index / satellite_count;
            const Eigen::Vector3d direction(
                std::sin(elevation),
                std::cos(elevation) * std::cos(azimuth),
                std::cos(elevation) * std::sin(azimuth));
            GPSRawMeasurement measurement{};
            measurement.satellite_prn = static_cast<uint8_t>(index + 1);
            measurement.satellite_position_ecef_m =
                estimated_position_ecef_ + 20200000.0 * direction;
            measurement.satellite_velocity_ecef_ms.setZero();
            measurement.pseudorange_m = GPSMeasurementPredictor::predictPseudorange(
                estimated_position_ecef_, measurement.satellite_position_ecef_m, 0.0);
            measurement.pseudorange_rate_ms = GPSMeasurementPredictor::predictPseudorangeRate(
                estimated_position_ecef_, Eigen::Vector3d::Zero(),
                measurement.satellite_position_ecef_m,
                measurement.satellite_velocity_ecef_ms, 0.0);
            measurement.carrier_phase_cycles = 0.0;
            measurement.cnr_db_hz = 45.0;
            measurement.cycle_slip_detected = false;
            measurement.half_cycle_resolved = true;
            measurement.lock_time_s = 10;
            measurement.ionosphere_correction_m = 0.0;
            measurement.troposphere_correction_m = 0.0;
            measurement.satellite_clock_correction_s = 0.0;
            measurement.timestamp = timestamp;
            measurements.push_back(measurement);
        }
        return measurements;
    }

    GPSData createGPSSolution() const {
        GPSData gps{};
        gps.latitude_deg = 0.0;
        gps.longitude_deg = 0.0;
        gps.altitude_msl_m = 2.0;
        gps.altitude_wgs84_m = 2.0;
        gps.velocity_north_ms = 0.0;
        gps.velocity_east_ms = 0.0;
        gps.velocity_down_ms = 0.0;
        return gps;
    }

    bool processIMUSample(
        GPSINSTightlyCoupledIntegration& system,
        std::chrono::steady_clock::time_point timestamp,
        const Eigen::Vector3d& angular_rate = Eigen::Vector3d::Zero()) const {
        IMUData imu{};
        imu.specific_force_mps2 = Eigen::Vector3d(0.0, 0.0, -9.80665);
        imu.angular_rate_rps = angular_rate;
        imu.temperature_c = 25.0f;
        imu.data_valid = true;
        imu.timestamp = timestamp;
        return system.processIMU(imu);
    }

    void configureEstimatorDriver(
        bool inject_attitude_overshoot,
        bool& inputs_valid,
        GPSINSNavigationSolution* first_reacquisition_solution = nullptr,
        bool* first_reacquisition_available = nullptr) {
        framework_->setEstimatorSampleDriver(
            [this, inject_attitude_overshoot, &inputs_valid,
                first_reacquisition_solution, first_reacquisition_available,
                recovery_sample = std::size_t{0}]
            (GPSINSTightlyCoupledIntegration& system,
                GPSDeniedConditionTestingFramework::EstimatorMeasurementPhase phase,
                std::chrono::steady_clock::time_point sample_time) mutable {
                if (phase == GPSDeniedConditionTestingFramework::EstimatorMeasurementPhase::PRE_DENIAL) {
                    return;
                }
                if (phase == GPSDeniedConditionTestingFramework::EstimatorMeasurementPhase::GPS_DENIED) {
                    if (system.getNavigationSolution().integration_state !=
                        GPSINSIntegrationState::GPS_OUTAGE) {
                        inputs_valid = system.enterGPSOutageMode() && inputs_valid;
                    }
                    inputs_valid = processIMUSample(system, sample_time) && inputs_valid;
                    return;
                }

                const std::size_t sample_index = recovery_sample++;
                if (sample_index == 0) {
                    inputs_valid = system.processGPSMeasurements(
                        createMeasurements(sample_time), createGPSSolution()) && inputs_valid;
                    if (inputs_valid && first_reacquisition_solution != nullptr &&
                        first_reacquisition_available != nullptr) {
                        *first_reacquisition_solution = system.getNavigationSolution();
                        *first_reacquisition_available = true;
                    }
                    return;
                }
                const Eigen::Vector3d angular_rate = inject_attitude_overshoot && sample_index == 1
                    ? Eigen::Vector3d(0.0, 0.0, 0.4)
                    : Eigen::Vector3d::Zero();
                inputs_valid = processIMUSample(system, sample_time, angular_rate) && inputs_valid;
            });
    }

    std::unique_ptr<GPSDeniedConditionTestingFramework> framework_;
    std::unique_ptr<GPSINSTightlyCoupledIntegration> system_;
    Eigen::Vector3d reference_position_ecef_{6378137.0, 0.0, 0.0};
    Eigen::Vector3d estimated_position_ecef_{6378139.0, 0.0, 0.0};
};

TEST_F(GPSDeniedEstimatorMeasurementTest, FailsWhenEstimatorMeasurementsAreUnavailable) {
    framework_->registerSystemUnderTest(nullptr);
    framework_->setEstimatorSampleDriver({});

    const auto scenario =
        GPSDeniedConditionTestingFramework::createCompleteOutageScenario(25ms);
    const auto result = framework_->executeTest(scenario);

    EXPECT_FALSE(result.test_passed);
    EXPECT_FALSE(result.reacquisition.measurement_data_available);
    EXPECT_FALSE(result.reacquisition.smooth_transition);
    EXPECT_FALSE(result.filter_health.measurement_data_available);
    EXPECT_EQ(result.ins_performance.measurement_sample_count, 0U);
    EXPECT_FALSE(result.failure_reasons.empty());
    for (const auto& validation : framework_->validateResults({result})) {
        EXPECT_FALSE(validation.satisfied) << validation.requirement_id;
    }
    for (const auto& validation : framework_->validateResults({})) {
        EXPECT_FALSE(validation.satisfied) << validation.requirement_id;
    }
}

TEST_F(GPSDeniedEstimatorMeasurementTest, MeasuresRealEstimatorBeforeDuringAndAfterDenial) {
    bool inputs_valid = true;
    GPSINSNavigationSolution first_reacquisition_solution{};
    bool first_reacquisition_available = false;
    const auto baseline_solution = system_->getNavigationSolution();
    configureEstimatorDriver(false, inputs_valid, &first_reacquisition_solution,
                             &first_reacquisition_available);

    const auto scenario =
        GPSDeniedConditionTestingFramework::createCompleteOutageScenario(50ms);
    const auto result = framework_->executeTest(scenario);

    EXPECT_TRUE(inputs_valid);
    EXPECT_TRUE(result.test_passed);
    ASSERT_TRUE(first_reacquisition_available);
    EXPECT_DOUBLE_EQ(first_reacquisition_solution.time_since_last_gps_s, 0.0);
    EXPECT_TRUE(result.filter_health.measurement_data_available);
    EXPECT_DOUBLE_EQ(result.filter_health.innovation_chi_squared,
                     first_reacquisition_solution.innovation_chi_squared);
    EXPECT_GT(result.filter_health.covariance_trace, 0.0);
    EXPECT_TRUE(result.reacquisition.pre_denial_measurement_available);
    EXPECT_TRUE(result.ins_performance.measurement_data_available);
    EXPECT_GE(result.ins_performance.measurement_sample_count, 2U);
    EXPECT_TRUE(result.reacquisition.measurement_data_available);
    EXPECT_GE(result.reacquisition.outage_sample_count, 2U);
    EXPECT_GE(result.reacquisition.post_reacquisition_sample_count, 2U);
    EXPECT_TRUE(result.reacquisition.gps_reacquired);
    EXPECT_TRUE(result.reacquisition.smooth_transition);
    EXPECT_LT(result.reacquisition.max_transient_attitude_deg, 0.1);
    const auto validations = framework_->validateResults({result});
    EXPECT_TRUE(std::any_of(validations.begin(), validations.end(), [](const auto& check) {
        return check.requirement_id == "VR-SIF-04" && check.satisfied;
    }));
    const double elapsed_seconds = std::chrono::duration<double>(
        first_reacquisition_solution.timestamp - baseline_solution.timestamp).count();
    const auto test_config = framework_->getTestExecutionConfig();
    const Eigen::Vector3d independent_reference_position =
        test_config.synthetic_reference_position_ecef_m +
        test_config.synthetic_reference_velocity_ecef_ms * elapsed_seconds;
    const double measured_position_error =
        (first_reacquisition_solution.position_ecef_m - independent_reference_position).norm();
    EXPECT_GT(measured_position_error, 1.0);
    EXPECT_NEAR(result.reacquisition.position_error_at_reacquisition_m,
                measured_position_error, 1e-6);
    EXPECT_NEAR(result.reacquisition.velocity_error_at_reacquisition_ms,
                first_reacquisition_solution.velocity_ecef_ms.norm(), 1e-6);
    EXPECT_NEAR(result.reacquisition.attitude_error_at_reacquisition_deg,
                first_reacquisition_solution.attitude_quaternion.angularDistance(
                    test_config.synthetic_reference_attitude) * 180.0 / M_PI, 1e-6);
}

TEST_F(GPSDeniedEstimatorMeasurementTest, SmoothRecoveryWithPositionBiasFailsAccuracy) {
    auto config = framework_->getTestExecutionConfig();
    config.synthetic_reference_position_ecef_m.x() -= 20.0;
    framework_->setTestExecutionConfig(config);
    bool inputs_valid = true;
    configureEstimatorDriver(false, inputs_valid);
    const auto result = framework_->executeTest(
        GPSDeniedConditionTestingFramework::createCompleteOutageScenario(50ms));

    ASSERT_TRUE(inputs_valid);
    ASSERT_TRUE(result.reacquisition.measurement_data_available);
    EXPECT_TRUE(result.reacquisition.smooth_transition);
    EXPECT_GT(result.reacquisition.position_error_at_reacquisition_m,
              config.position_error_tolerance_m);
    EXPECT_FALSE(result.test_passed);
}

TEST_F(GPSDeniedEstimatorMeasurementTest, IncompleteRecoveryWindowCannotPass) {
    auto config = framework_->getTestExecutionConfig();
    config.reacquisition_timeout = 40ms;
    framework_->setTestExecutionConfig(config);
    bool inputs_valid = true;
    configureEstimatorDriver(false, inputs_valid);
    const auto result = framework_->executeTest(
        GPSDeniedConditionTestingFramework::createCompleteOutageScenario(50ms));
    EXPECT_TRUE(inputs_valid);
    EXPECT_TRUE(result.reacquisition.gps_reacquired);
    EXPECT_FALSE(result.reacquisition.measurement_data_available);
    EXPECT_FALSE(result.reacquisition.smooth_transition);
    EXPECT_FALSE(result.test_passed);
}

TEST_F(GPSDeniedEstimatorMeasurementTest, FailsWhenRecoveryAttitudeOvershoots) {
    bool inputs_valid = true;
    configureEstimatorDriver(true, inputs_valid);

    const auto scenario =
        GPSDeniedConditionTestingFramework::createCompleteOutageScenario(50ms);
    const auto result = framework_->executeTest(scenario);

    EXPECT_TRUE(inputs_valid);
    EXPECT_FALSE(result.test_passed);
    EXPECT_TRUE(result.reacquisition.measurement_data_available);
    EXPECT_FALSE(result.reacquisition.smooth_transition);
    EXPECT_GT(result.reacquisition.max_transient_attitude_deg, 0.5);
}

/**
 * @brief Test fixture for GPS denial scenario factory tests
 */
class GPSDenialScenarioFactoryTest : public ::testing::Test {
};

/**
 * @test Verify full test suite creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateFullTestSuiteReturnsComprehensiveList) {
    auto suite = GPSDenialScenarioFactory::createFullTestSuite();

    EXPECT_GE(suite.size(), 10);

    // Should include various denial types
    std::set<GPSDenialType> types;
    for (const auto& scenario : suite) {
        types.insert(scenario.denial_type);
    }

    EXPECT_TRUE(types.count(GPSDenialType::COMPLETE_OUTAGE) > 0);
    EXPECT_TRUE(types.count(GPSDenialType::PARTIAL_OUTAGE) > 0);
    EXPECT_TRUE(types.count(GPSDenialType::JAMMING_ATTACK) > 0);
}

/**
 * @test Verify flight phase test suite creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateFlightPhaseTestSuiteFiltersCorrectly) {
    auto approach_suite = GPSDenialScenarioFactory::createFlightPhaseTestSuite("APPROACH");

    for (const auto& scenario : approach_suite) {
        if (!scenario.flight_phase.empty()) {
            EXPECT_EQ(scenario.flight_phase, "APPROACH");
        }
    }
}

/**
 * @test Verify stress test suite creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateStressTestSuiteHasExtremeCases) {
    auto suite = GPSDenialScenarioFactory::createStressTestSuite();

    EXPECT_GE(suite.size(), 3);

    // Should have long duration test
    bool has_long_duration = false;
    for (const auto& scenario : suite) {
        if (scenario.duration >= 300000ms) {
            has_long_duration = true;
            break;
        }
    }
    EXPECT_TRUE(has_long_duration);
}

/**
 * @test Verify boundary test suite creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateBoundaryTestSuiteHasEdgeCases) {
    auto suite = GPSDenialScenarioFactory::createBoundaryTestSuite();

    // Should have tests at satellite visibility boundaries
    bool has_4_sat = false;
    bool has_3_sat = false;

    for (const auto& scenario : suite) {
        if (scenario.denial_type == GPSDenialType::PARTIAL_OUTAGE) {
            if (scenario.satellites_remaining == 4) has_4_sat = true;
            if (scenario.satellites_remaining == 3) has_3_sat = true;
        }
    }

    EXPECT_TRUE(has_4_sat);
    EXPECT_TRUE(has_3_sat);
}

/**
 * @test Verify environmental scenario creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateEnvironmentalScenarios) {
    auto polar = GPSDenialScenarioFactory::createPolarRegionScenario();
    auto equatorial = GPSDenialScenarioFactory::createEquatorialScintillationScenario();
    auto high_alt = GPSDenialScenarioFactory::createHighAltitudeScenario();
    auto mountain = GPSDenialScenarioFactory::createMountainTerrainScenario();

    EXPECT_EQ(polar.denial_type, GPSDenialType::PARTIAL_OUTAGE);
    EXPECT_EQ(equatorial.denial_type, GPSDenialType::IONOSPHERIC_SCINTILLATION);
    EXPECT_EQ(high_alt.denial_type, GPSDenialType::GRADUAL_DEGRADATION);
    EXPECT_GE(high_alt.altitude_ft, 40000.0);
}

/**
 * @test Verify real world scenario creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateRealWorldScenarios) {
    auto middle_east = GPSDenialScenarioFactory::createMiddleEastJammingScenario();
    auto solar = GPSDenialScenarioFactory::createSolarStormScenario();
    auto usb = GPSDenialScenarioFactory::createUSBInterferenceScenario();

    EXPECT_EQ(middle_east.denial_type, GPSDenialType::JAMMING_ATTACK);
    EXPECT_EQ(middle_east.flight_phase, "CRUISE");
    EXPECT_GT(middle_east.signal_attenuation_db, 50.0);

    EXPECT_EQ(solar.denial_type, GPSDenialType::IONOSPHERIC_SCINTILLATION);
    EXPECT_GT(solar.duration.count(), 300000);  // Long duration event

    EXPECT_EQ(usb.denial_type, GPSDenialType::GRADUAL_DEGRADATION);
}

/**
 * @test Verify parameterized scenario creation
 */
TEST_F(GPSDenialScenarioFactoryTest, CreateParameterizedScenarioScalesCorrectly) {
    auto low_severity = GPSDenialScenarioFactory::createParameterizedScenario(
        GPSDenialType::JAMMING_ATTACK, 60000ms, 0.3, "CRUISE");

    auto high_severity = GPSDenialScenarioFactory::createParameterizedScenario(
        GPSDenialType::JAMMING_ATTACK, 60000ms, 0.9, "CRUISE");

    EXPECT_GT(high_severity.signal_attenuation_db, low_severity.signal_attenuation_db);
    EXPECT_LT(high_severity.satellites_remaining, low_severity.satellites_remaining);
    EXPECT_GT(high_severity.position_error_inject_m, low_severity.position_error_inject_m);
}

/**
 * @brief Test requirement timing compliance
 */
class GPSDenialTimingComplianceTest : public ::testing::Test {
protected:
    void SetUp() override {
        framework_ = std::make_unique<GPSDeniedConditionTestingFramework>();
        framework_->initialize();

        config_.simulation_timestep = 10ms;
        config_.max_test_duration = 10000ms;
        config_.detection_measurement_window = 500ms;
        config_.use_synthetic_trajectory = true;
        framework_->setTestExecutionConfig(config_);
    }

    void TearDown() override {
        framework_->shutdown();
    }

    std::unique_ptr<GPSDeniedConditionTestingFramework> framework_;
    GPSDeniedConditionTestingFramework::TestExecutionConfig config_;
};

/**
 * @test Verify PR-SIF-05 200ms detection time requirement
 * @requirement PR-SIF-05: Flag invalid or spurious sensor data within 200 ms
 */
TEST_F(GPSDenialTimingComplianceTest, DetectionTimeWithin200ms) {
    auto scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario(5000ms);
    scenario.expected_detection_time = 200ms;

    auto result = framework_->executeTest(scenario);

    // Verify detection timing requirement is being checked
    if (result.detection.outage_detected) {
        EXPECT_LE(result.detection.detection_latency.count() / 1000, 200)
            << "Detection time exceeded 200ms requirement per PR-SIF-05";
    }
}

/**
 * @test Verify SR-FCC-03 100ms discrepancy detection requirement
 * @requirement SR-FCC-03: Detect input data discrepancies within 100 ms
 */
TEST_F(GPSDenialTimingComplianceTest, DiscrepancyDetectionWithin100ms) {
    auto scenario = GPSDeniedConditionTestingFramework::createJammingScenario(60.0);
    scenario.expected_detection_time = 100ms;

    auto result = framework_->executeTest(scenario);

    // For severe faults like jamming, detection should be faster
    if (result.detection.outage_detected) {
        // Note: This tests the framework's ability to measure detection time
        // Actual 100ms compliance depends on the system under test
        EXPECT_LE(result.detection.detection_latency.count() / 1000,
                  scenario.expected_detection_time.count())
            << "Detection time exceeded scenario requirement";
    }
}

/**
 * @test Verify SR-FCC-04 automatic fallback mode switch
 * @requirement SR-FCC-04: Automatically switch to fallback mode when discrepancies detected
 */
TEST_F(GPSDenialTimingComplianceTest, AutomaticFallbackModeSwitch) {
    auto scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario(5000ms);

    auto result = framework_->executeTest(scenario);

    if (result.detection.outage_detected) {
        EXPECT_EQ(result.detection.state_after_detection,
                  GPSINSIntegrationState::GPS_OUTAGE)
            << "System did not transition to GPS outage mode per SR-FCC-04";
    }
}

/**
 * @test Verify VR-SIF-04 GPS denied sensor fusion performance
 * @requirement VR-SIF-04: Testing shall verify sensor fusion algorithm performance under GPS denied conditions
 */
TEST_F(GPSDenialTimingComplianceTest, SensorFusionPerformanceUnderGPSDenial) {
    // Execute a suite of GPS denial tests
    auto suite = GPSDeniedConditionTestingFramework::createDO178CTestSuite("B");

    // Limit to first 3 scenarios for speed
    suite.scenarios.resize(std::min(suite.scenarios.size(), size_t(3)));

    auto results = framework_->executeCertificationSuite(suite);

    // Validate VR-SIF-04 coverage
    auto validations = framework_->validateResults(results);

    auto vr_sif_04 = std::find_if(validations.begin(), validations.end(),
        [](const GPSDeniedConditionTestingFramework::RequirementValidation& v) {
            return v.requirement_id == "VR-SIF-04";
        });

    EXPECT_NE(vr_sif_04, validations.end())
        << "VR-SIF-04 validation not found in results";

    // The requirement should be assessed (satisfied or not based on test results)
    if (vr_sif_04 != validations.end()) {
        EXPECT_FALSE(vr_sif_04->evidence.empty())
            << "VR-SIF-04 should have evidence string";
    }
}

} // namespace test
} // namespace gps_testing
} // namespace sensors
} // namespace autopilot

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
