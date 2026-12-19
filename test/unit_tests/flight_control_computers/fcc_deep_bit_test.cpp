#include <gtest/gtest.h>
#include "fcc_control_law_bit.h"
#include "actuator_deep_bit.h"
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "control_laws.h"
#include "actuator_interface.h"
#include "control_surface_actuator_manager.h"
#include <memory>
#include <cmath>
#include <chrono>
#include <thread>
#include <stdexcept>

namespace ap {
namespace test {

class FCCDeepBITTest : public ::testing::Test {
protected:
    void SetUp() override {
        control_law_manager_ = std::make_shared<ControlLawManager>(aircraft_config_);

        control_law_bit_ = std::make_unique<FCCControlLawBIT>(
            ControlLawBITConfig::getDefaultConfig());
        control_law_bit_->initialize();
        control_law_bit_->setControlLawManager(control_law_manager_);
        control_law_bit_->setAircraftConfiguration(aircraft_config_);
    }

    AircraftConfiguration aircraft_config_;
    std::shared_ptr<ControlLawManager> control_law_manager_;
    std::unique_ptr<FCCControlLawBIT> control_law_bit_;
};

TEST_F(FCCDeepBITTest, ControlLawBITInitialization) {
    EXPECT_TRUE(control_law_bit_->isInitialized());

    const auto& config = control_law_bit_->getConfig();
    EXPECT_TRUE(config.enable_gain_verification);
    EXPECT_TRUE(config.enable_stability_analysis);
    EXPECT_TRUE(config.enable_rate_limit_tests);
}

TEST_F(FCCDeepBITTest, ControlLawGainVerification) {
    auto results = control_law_bit_->verifyGainTables();

    EXPECT_GT(results.size(), 0);

    for (const auto& result : results) {
        EXPECT_FALSE(result.gain_name.empty());
        EXPECT_GE(result.configured_value, 0.0);
    }
}

TEST_F(FCCDeepBITTest, DetectsInstalledGainMismatchWithoutChangingTheController) {
    RecordProperty("requirements", "FR-FCC-01 DR-FCC-06 VR-FCC-04");
    auto expected = aircraft_config_;
    auto& params = expected.control_law_params;
    const auto phase = static_cast<size_t>(ControlLawFlightPhase::CRUISE);
    if (!params.phase_gains_valid) {
        for (auto& schedule : params.phase_gains) {
            schedule.pitch_attitude = params.pitch_attitude;
            schedule.roll_attitude = params.roll_attitude;
            schedule.yaw_damper = params.yaw_damper;
            schedule.heading_hold = params.heading_hold;
            schedule.altitude_hold = params.altitude_hold;
        }
        params.phase_gains_valid = true;
    }
    params.phase_gains[phase].roll_attitude.feed_forward = 0.0;
    control_law_manager_->setAircraftConfiguration(expected);
    control_law_bit_->setAircraftConfiguration(expected);
    control_law_manager_->setFlightPhase(ControlLawFlightPhase::APPROACH);
    control_law_manager_->getPitchControlLaw().setTargetVerticalSpeed(607.0);
    const auto normal = control_law_bit_->executeFullBIT();
    ASSERT_EQ(normal.overall_status, ControlLawBITStatus::PASS);
    EXPECT_EQ(normal.gain_results.size(), 7U * 3U * 5U);
    ASSERT_EQ(normal.linearity_results.size(), 3U);
    for (const auto& result : normal.linearity_results) {
        EXPECT_TRUE(result.meets_linearity_spec);
        EXPECT_GT(std::abs(result.correlation_coefficient), 0.98);
    }
    EXPECT_EQ(control_law_manager_->getFlightPhase(), ControlLawFlightPhase::APPROACH);
    EXPECT_DOUBLE_EQ(control_law_manager_->getPitchControlLaw().getTargetVerticalSpeed(), 607.0);

    auto changed = expected;
    changed.control_law_params.phase_gains[phase].roll_attitude.feed_forward = 0.01;
    changed.control_law_params.phase_gains[phase].pitch_attitude.p_gain *= 1.01;
    control_law_manager_->setAircraftConfiguration(changed);
    const auto fault = control_law_bit_->executeFullBIT();
    EXPECT_EQ(fault.overall_status, ControlLawBITStatus::FAIL);
    EXPECT_EQ(fault.failed_tests, 2U);
    size_t failures = 0;
    for (const auto& result : fault.gain_results) {
        if (result.within_bounds) continue;
        EXPECT_EQ(result.phase, FlightPhase::CRUISE);
        EXPECT_TRUE(result.gain_name == "roll_feed_forward" ||
                    result.gain_name == "pitch_proportional");
        ++failures;
    }
    EXPECT_EQ(failures, 2U);
    control_law_manager_->setAircraftConfiguration(expected);
    EXPECT_EQ(control_law_bit_->executeFullBIT().overall_status, ControlLawBITStatus::PASS);
}

TEST_F(FCCDeepBITTest, AFlatResponseFailsLinearity) {
    RecordProperty("requirements", "FR-FCC-01 DR-FCC-06 VR-FCC-04");
    auto inactive = aircraft_config_;
    auto& params = inactive.control_law_params;
    params.phase_gains_valid = false;
    params.pitch_attitude = PIDGains{0.0, 0.0, 0.0, 0.0, 10.0};
    control_law_manager_->setAircraftConfiguration(inactive);
    control_law_bit_->setAircraftConfiguration(inactive);
    const auto result = control_law_bit_->testLinearity("pitch");
    EXPECT_FALSE(result.meets_linearity_spec);
    EXPECT_DOUBLE_EQ(result.linearity_error_percent, 100.0);
}

TEST_F(FCCDeepBITTest, ControlLawStabilityAnalysis) {
    auto metrics = control_law_bit_->analyzeStability("pitch", FlightPhase::CRUISE);

    EXPECT_GE(metrics.phase_margin_deg, 0.0);
    EXPECT_GE(metrics.settling_time_sec, 0.0);
    EXPECT_GE(metrics.overshoot_percent, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawRateLimiting) {
    auto result = control_law_bit_->testRateLimiting("pitch");

    EXPECT_EQ(result.axis, "pitch");
    EXPECT_GT(result.configured_limit, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawAntiWindup) {
    auto result = control_law_bit_->testAntiWindup("pitch");

    EXPECT_EQ(result.axis, "pitch");
    EXPECT_GE(result.saturation_time_sec, 0.0);
    EXPECT_GE(result.recovery_time_sec, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawCrossCoupling) {
    auto result = control_law_bit_->testCrossCoupling("pitch", "roll");

    EXPECT_EQ(result.primary_axis, "pitch");
    EXPECT_EQ(result.coupled_axis, "roll");
    EXPECT_GE(result.coupling_ratio, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawModeTransition) {
    auto result = control_law_bit_->testModeTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE);

    EXPECT_EQ(result.from_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result.to_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_GE(result.transition_time_ms, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawLinearity) {
    auto result = control_law_bit_->testLinearity("pitch");

    EXPECT_EQ(result.axis, "pitch");
    EXPECT_GE(result.linearity_error_percent, 0.0);
    EXPECT_FALSE(result.input_values.empty());
    EXPECT_EQ(result.input_values.size(), result.output_values.size());
}

TEST_F(FCCDeepBITTest, ControlLawEnvelopeProtectionIntegration) {
    auto result = control_law_bit_->testEnvelopeProtectionIntegration();

    EXPECT_EQ(result.test_category, "EnvelopeProtection");
    EXPECT_EQ(result.requirement_trace, "FR-FEP-05");
}

TEST_F(FCCDeepBITTest, ControlLawPowerOnBIT) {
    auto report = control_law_bit_->executePowerOnBIT();

    EXPECT_GT(report.total_tests, 0);
    EXPECT_GE(report.passed_tests, 0);
    EXPECT_GE(report.execution_time_ms, 0.0);
    EXPECT_FALSE(report.report_id.empty());
}

TEST_F(FCCDeepBITTest, ControlLawContinuousBIT) {
    auto report = control_law_bit_->executeContinuousBIT();

    EXPECT_GT(report.total_tests, 0);
    EXPECT_GE(report.passed_tests, 0);
    EXPECT_GE(report.execution_time_ms, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawFullBIT) {
    auto report = control_law_bit_->executeFullBIT();

    EXPECT_GT(report.total_tests, 0);
    EXPECT_GE(report.passed_tests, 0);
    EXPECT_GE(report.failed_tests, 0);
    EXPECT_GE(report.warning_tests, 0);
    EXPECT_GE(report.execution_time_ms, 0.0);
    EXPECT_FALSE(report.report_id.empty());
    EXPECT_FALSE(report.certification_summary.empty());

    const auto& last_report = control_law_bit_->getLastReport();
    EXPECT_EQ(last_report.report_id, report.report_id);
}

TEST_F(FCCDeepBITTest, ControlLawCertificationReport) {
    auto report = control_law_bit_->executePowerOnBIT();
    auto cert_report = control_law_bit_->generateCertificationReport(report);

    EXPECT_FALSE(cert_report.empty());
    EXPECT_NE(cert_report.find("Certification Report"), std::string::npos);
    EXPECT_NE(cert_report.find("DR-FCC-06"), std::string::npos);
}

TEST_F(FCCDeepBITTest, ControlLawExpectedGains) {
    auto gains = control_law_bit_->getExpectedGains("pitch", FlightPhase::CRUISE);

    EXPECT_GT(gains.proportional, 0.0);
    EXPECT_GE(gains.integral, 0.0);
    EXPECT_GE(gains.derivative, 0.0);
}

TEST_F(FCCDeepBITTest, ControlLawBITCallback) {
    bool callback_invoked = false;
    ControlLawBITReport callback_report;

    control_law_bit_->setBITCompleteCallback([&](const ControlLawBITReport& report) {
        callback_invoked = true;
        callback_report = report;
    });

    control_law_bit_->executePowerOnBIT();

    EXPECT_TRUE(callback_invoked);
    EXPECT_GT(callback_report.total_tests, 0);
}

class ActuatorDeepBITTest : public ::testing::Test {
protected:
    void SetUp() override {
        RecordProperty("requirements", "DR-FCC-06");
        actuator_bit_ = std::make_unique<ActuatorDeepBIT>(
            ActuatorBITConfig::getDefaultConfig());
        actuator_bit_->initialize();

        actuator_manager_ = ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration();
        ASSERT_NE(actuator_manager_, nullptr);
        ASSERT_EQ(actuator_manager_->initialize(), StatusCode::OK);
        actuator_bit_->setActuatorManager(actuator_manager_);
    }

    std::unique_ptr<ActuatorDeepBIT> actuator_bit_;
    std::shared_ptr<ControlSurfaceActuatorManager> actuator_manager_;
};

class ActuatorBITTestDevice final : public ActuatorInterface {
public:
    explicit ActuatorBITTestDevice(std::string id) {
        config_.actuator_id = std::move(id);
        config_.min_position = -10.0;
        config_.max_position = 10.0;
        config_.max_rate = 5.0;
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        initialized_ = true;
        status_.timestamp = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        ++commands_sent_;
        if (!enabled_) return StatusCode::ERROR_NOT_INITIALIZED;
        status_.actual_position = command.position;
        status_.timestamp = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
        status_.timestamp = std::chrono::steady_clock::now();
        status = status_;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        ++self_tests_run_;
        if (throw_on_self_test_) throw std::runtime_error("self test driver error");
        if (self_test_status_ != StatusCode::OK) {
            status_.health = ActuatorHealth::FAILED;
            status_.fault_code = 1;
        }
        return self_test_status_;
    }

    StatusCode setEnabled(bool enable) override {
        if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
        enabled_ = enable;
        return StatusCode::OK;
    }

    bool isEnabled() const override { return enabled_; }

    const ActuatorConfig& getConfig() const override { return config_; }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)> callback) override {
        callback_ = std::move(callback);
    }

    std::map<std::string, double> getTimingMetrics() const override {
        return {{"feedback_latency_ms", 0.0}};
    }

    int self_tests_run_ = 0;
    int commands_sent_ = 0;
    StatusCode self_test_status_ = StatusCode::OK;
    bool throw_on_self_test_ = false;

private:
    ActuatorConfig config_;
    ActuatorStatus status_;
    std::function<void(const ActuatorStatus&)> callback_;
    bool initialized_ = false;
    bool enabled_ = false;
};

std::shared_ptr<ControlSurfaceActuatorManager> makeBITTestManager(
    const std::shared_ptr<ActuatorBITTestDevice>& actuator,
    ControlSurfaceType surface = ControlSurfaceType::ELEVATOR_LEFT) {
    auto manager = std::make_shared<ControlSurfaceActuatorManager>();
    if (manager->addActuator(surface, actuator) != StatusCode::OK ||
        manager->initialize() != StatusCode::OK) {
        return nullptr;
    }
    return manager;
}

TEST_F(ActuatorDeepBITTest, ActuatorBITInitialization) {
    EXPECT_TRUE(actuator_bit_->isInitialized());

    const auto& config = actuator_bit_->getConfig();
    EXPECT_TRUE(config.enable_position_accuracy);
    EXPECT_TRUE(config.enable_slew_rate);
    EXPECT_TRUE(config.enable_comm_latency);
}

TEST_F(ActuatorDeepBITTest, ActuatorBITDALAConfig) {
    auto config = ActuatorBITConfig::getDAL_A_Config();

    EXPECT_LT(config.position_tolerance_deg, 1.0);
    EXPECT_LT(config.max_comm_latency_ms, 5.0);
    EXPECT_LT(config.max_switchover_time_ms, 100.0);
    EXPECT_GT(config.comm_test_packets, 100);
}

TEST_F(ActuatorDeepBITTest, ActuatorBITPOSTConfig) {
    auto config = ActuatorBITConfig::getPOSTConfig();

    EXPECT_TRUE(config.enable_position_accuracy);
    EXPECT_TRUE(config.enable_slew_rate);
    EXPECT_FALSE(config.enable_redundancy_switchover);
    EXPECT_FALSE(config.enable_failure_mode);
}

TEST_F(ActuatorDeepBITTest, ActuatorBITWithNoActuators) {
    RecordProperty("requirements", "DR-FCC-06 IR-FCC-02");
    actuator_bit_->setActuatorManagers({});
    auto report = actuator_bit_->executeFullBIT();

    EXPECT_EQ(report.actuators_tested, 0);
    EXPECT_EQ(report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(report.total_tests, 1U);
    EXPECT_EQ(report.failed_tests, 1U);
    EXPECT_GE(report.execution_time_ms, 0.0);
}

TEST_F(ActuatorDeepBITTest, StartupBITTestsCurrentManagerDevicesWithoutCommands) {
    auto actuator = std::make_shared<ActuatorBITTestDevice>("startup-device");
    auto manager = makeBITTestManager(actuator);
    ASSERT_NE(manager, nullptr);
    actuator_bit_->setActuatorManager(manager);

    const auto report = actuator_bit_->executePowerOnBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(report.actuators_tested, 1U);
    EXPECT_EQ(report.actuator_status_summary.at("startup-device"), ActuatorBITStatus::PASS);
    EXPECT_FALSE(report.meets_dal_requirements);
    EXPECT_EQ(actuator->self_tests_run_, 1);
    EXPECT_EQ(actuator->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, EmptyOrMissingManagerFailsWithAnInventoryResult) {
    auto empty_manager = std::make_shared<ControlSurfaceActuatorManager>();
    actuator_bit_->setActuatorManager(empty_manager);
    const auto empty_report = actuator_bit_->executeContinuousBIT();
    EXPECT_EQ(empty_report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(empty_report.actuators_tested, 0U);
    EXPECT_EQ(empty_report.total_tests, 1U);
    EXPECT_EQ(empty_report.failed_tests, 1U);

    actuator_bit_->setActuatorManagers({nullptr});
    const auto missing_report = actuator_bit_->executeContinuousBIT();
    EXPECT_EQ(missing_report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(missing_report.actuators_tested, 0U);
    EXPECT_EQ(missing_report.total_tests, 1U);
    EXPECT_EQ(missing_report.failed_tests, 1U);
}

TEST_F(ActuatorDeepBITTest, ManagerSelfTestPreservesNotInitializedStatus) {
    ControlSurfaceActuatorManager uninitialized_manager;
    auto actuator = std::make_shared<ActuatorBITTestDevice>("not-initialized-device");
    ASSERT_EQ(uninitialized_manager.addActuator(
                  ControlSurfaceType::ELEVATOR_LEFT, actuator),
              StatusCode::OK);

    EXPECT_EQ(uninitialized_manager.performSelfTest(), StatusCode::NOT_INITIALIZED);
    const auto results = uninitialized_manager.performSelfTests();
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results.front().actuator_id, "not-initialized-device");
    ASSERT_TRUE(results.front().self_test_status.has_value());
    EXPECT_EQ(*results.front().self_test_status, StatusCode::ERROR_NOT_INITIALIZED);
}

TEST_F(ActuatorDeepBITTest, FailedSelfTestDegradesOnlyWhenInstalledRedundancyIsHealthy) {
    auto failed_actuator = std::make_shared<ActuatorBITTestDevice>("shared-device");
    failed_actuator->self_test_status_ = StatusCode::FAILURE;
    auto healthy_actuator = std::make_shared<ActuatorBITTestDevice>("shared-device");
    auto failed_manager = makeBITTestManager(failed_actuator);
    auto healthy_manager = makeBITTestManager(healthy_actuator);
    ASSERT_NE(failed_manager, nullptr);
    ASSERT_NE(healthy_manager, nullptr);
    actuator_bit_->setActuatorManagers({failed_manager, healthy_manager});

    const auto report = actuator_bit_->executePowerOnBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::DEGRADED);
    EXPECT_EQ(report.actuators_tested, 2U);
    EXPECT_EQ(report.actuators_passed, 1U);
    EXPECT_EQ(report.actuators_failed, 1U);
    EXPECT_EQ(report.failed_tests, 0U);
    EXPECT_EQ(report.warning_tests, 1U);
    EXPECT_EQ(report.actuator_status_summary.at("FCC0/shared-device"),
              ActuatorBITStatus::DEGRADED);
    EXPECT_EQ(report.actuator_status_summary.at("FCC1/shared-device"),
              ActuatorBITStatus::PASS);
    EXPECT_EQ(failed_actuator->self_tests_run_, 1);
    EXPECT_EQ(healthy_actuator->self_tests_run_, 1);
    EXPECT_EQ(failed_actuator->commands_sent_, 0);
    EXPECT_EQ(healthy_actuator->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, SelfTestDriverExceptionFailsWithoutEscaping) {
    auto actuator = std::make_shared<ActuatorBITTestDevice>("throwing-device");
    actuator->throw_on_self_test_ = true;
    auto manager = makeBITTestManager(actuator);
    ASSERT_NE(manager, nullptr);
    actuator_bit_->setActuatorManager(manager);

    const auto report = actuator_bit_->executeFullBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(report.actuators_tested, 1U);
    EXPECT_EQ(report.actuators_failed, 1U);
    EXPECT_EQ(report.failed_tests, 1U);
    EXPECT_EQ(actuator->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, RepeatedManagerReferenceIsCountedAndTestedOnce) {
    auto actuator = std::make_shared<ActuatorBITTestDevice>("single-device");
    auto manager = makeBITTestManager(actuator);
    ASSERT_NE(manager, nullptr);
    actuator_bit_->setActuatorManagers({manager, manager});

    const auto ids = actuator_bit_->getRegisteredActuatorIds();
    const auto report = actuator_bit_->executeFullBIT();

    ASSERT_EQ(ids.size(), 1U);
    EXPECT_EQ(ids.front(), "single-device");
    EXPECT_EQ(report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(report.actuators_tested, 1U);
    EXPECT_EQ(actuator->self_tests_run_, 1);
}

TEST_F(ActuatorDeepBITTest, BenchIdentifierCollisionCannotExerciseInstalledActuator) {
    auto installed = std::make_shared<ActuatorBITTestDevice>("shared-id");
    auto bench = std::make_shared<ActuatorBITTestDevice>("shared-id");
    auto manager = makeBITTestManager(installed);
    ASSERT_NE(manager, nullptr);
    actuator_bit_->setActuatorManager(manager);
    actuator_bit_->addActuatorInterface(bench, ControlSurfaceType::ELEVATOR_LEFT);

    const auto report = actuator_bit_->executePowerOnBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(report.actuators_tested, 1U);
    EXPECT_EQ(report.actuators_failed, 1U);
    EXPECT_EQ(installed->self_tests_run_, 1);
    EXPECT_EQ(installed->commands_sent_, 0);
    EXPECT_EQ(bench->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, BenchFeedbackCannotMaskFailedInstalledSurface) {
    auto installed = std::make_shared<ActuatorBITTestDevice>("installed-device");
    auto bench = std::make_shared<ActuatorBITTestDevice>("bench-device");
    auto manager = makeBITTestManager(installed);
    ASSERT_NE(manager, nullptr);
    ASSERT_EQ(manager->setActuatorEnabled("installed-device", false), StatusCode::OK);
    ASSERT_EQ(bench->initialize(bench->getConfig()), StatusCode::OK);
    ASSERT_EQ(bench->setEnabled(true), StatusCode::OK);
    actuator_bit_->setActuatorManager(manager);
    actuator_bit_->addActuatorInterface(bench, ControlSurfaceType::ELEVATOR_LEFT);

    const auto report = actuator_bit_->executeContinuousBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(report.actuator_status_summary.at("installed-device"), ActuatorBITStatus::FAIL);
    EXPECT_EQ(report.actuator_status_summary.at("bench-device"), ActuatorBITStatus::PASS);
    EXPECT_EQ(installed->commands_sent_, 0);
    EXPECT_EQ(bench->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, ReplacingManagerReplacesReportedInventoryAndMonitoringIsPassive) {
    auto first_actuator = std::make_shared<ActuatorBITTestDevice>("first-device");
    auto second_actuator = std::make_shared<ActuatorBITTestDevice>("second-device");
    auto first_manager = makeBITTestManager(first_actuator);
    auto second_manager = makeBITTestManager(second_actuator);
    ASSERT_NE(first_manager, nullptr);
    ASSERT_NE(second_manager, nullptr);

    actuator_bit_->setActuatorManager(first_manager);
    const auto first_report = actuator_bit_->executeContinuousBIT();
    ASSERT_EQ(first_report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(first_actuator->self_tests_run_, 0);
    EXPECT_EQ(first_actuator->commands_sent_, 0);

    actuator_bit_->setActuatorManager(second_manager);
    const auto ids = actuator_bit_->getRegisteredActuatorIds();
    const auto second_report = actuator_bit_->executeContinuousBIT();

    ASSERT_EQ(ids.size(), 1U);
    EXPECT_EQ(ids.front(), "second-device");
    EXPECT_EQ(second_report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(second_report.actuators_tested, 1U);
    EXPECT_EQ(second_report.actuator_status_summary.count("first-device"), 0U);
    EXPECT_EQ(second_actuator->self_tests_run_, 0);
    EXPECT_EQ(second_actuator->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, ExplicitBenchRegistrationStillUsesConfiguredBenchChecks) {
    ActuatorBITConfig config;
    config.enable_position_accuracy = false;
    config.enable_slew_rate = false;
    config.enable_force_limits = false;
    config.enable_feedback_sensors = false;
    config.enable_comm_latency = false;
    config.enable_redundancy_switchover = false;
    config.enable_failure_mode = false;
    config.enable_environmental_limits = true;
    ActuatorDeepBIT bench_bit(config);
    ASSERT_EQ(bench_bit.initialize(), StatusCode::OK);
    auto actuator = std::make_shared<ActuatorBITTestDevice>("bench-device");
    ActuatorConfig actuator_config = actuator->getConfig();
    ASSERT_EQ(actuator->initialize(actuator_config), StatusCode::OK);
    ASSERT_EQ(actuator->setEnabled(true), StatusCode::OK);
    bench_bit.addActuatorInterface(actuator, ControlSurfaceType::ELEVATOR_LEFT);

    const auto report = bench_bit.executeFullBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(report.actuators_tested, 1U);
    EXPECT_EQ(report.actuator_status_summary.at("bench-device"), ActuatorBITStatus::PASS);
    EXPECT_EQ(actuator->commands_sent_, 0);
}

TEST_F(ActuatorDeepBITTest, ObservesDeliveryPathsWithoutMovingSurfaces) {
    RecordProperty("requirements", "FR-FCC-03 DR-FCC-06 IR-FCC-02 SR-FCC-05 VR-FCC-04");
    std::shared_ptr<ControlSurfaceActuatorManager> second =
        ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration();
    ASSERT_NE(second, nullptr);
    ASSERT_EQ(second->initialize(), StatusCode::OK);
    actuator_bit_->setActuatorManagers({actuator_manager_, second});
    const auto normal = actuator_bit_->executeContinuousBIT();
    EXPECT_EQ(normal.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(normal.actuators_tested, 10U);
    EXPECT_EQ(normal.actuators_passed, 10U);
    EXPECT_EQ(normal.actuator_status_summary.size(), 10U);
    ASSERT_EQ(actuator_manager_->setActuatorEnabled("SIM_ELEVATOR_LEFT_PRIMARY", false),
              StatusCode::OK);
    const auto degraded = actuator_bit_->executeContinuousBIT();
    EXPECT_EQ(degraded.overall_status, ActuatorBITStatus::DEGRADED);
    EXPECT_EQ(degraded.actuators_failed, 1U);
    EXPECT_EQ(degraded.warning_tests, 1U);
    ASSERT_EQ(second->setActuatorEnabled("SIM_ELEVATOR_LEFT_PRIMARY", false), StatusCode::OK);
    const auto lost = actuator_bit_->executeContinuousBIT();
    EXPECT_EQ(lost.overall_status, ActuatorBITStatus::FAIL);
    EXPECT_EQ(lost.actuators_failed, 2U);
    EXPECT_EQ(lost.actuators_passed, 8U);
    EXPECT_EQ(lost.failed_tests, 2U);
    EXPECT_FALSE(lost.meets_dal_requirements);
    EXPECT_TRUE(actuator_manager_->getCurrentCommands().empty());
    EXPECT_TRUE(second->getCurrentCommands().empty());
}

TEST_F(ActuatorDeepBITTest, ActuatorBITPowerOnBIT) {
    auto report = actuator_bit_->executePowerOnBIT();

    EXPECT_GE(report.execution_time_ms, 0.0);
    EXPECT_FALSE(report.report_id.empty());
}

TEST_F(ActuatorDeepBITTest, ActuatorBITContinuousBIT) {
    auto report = actuator_bit_->executeContinuousBIT();

    EXPECT_GE(report.execution_time_ms, 0.0);
}

TEST_F(ActuatorDeepBITTest, ActuatorCertificationReport) {
    auto report = actuator_bit_->executePowerOnBIT();
    auto cert_report = actuator_bit_->generateCertificationReport(report);

    EXPECT_FALSE(cert_report.empty());
    EXPECT_NE(cert_report.find("Certification Report"), std::string::npos);
    EXPECT_NE(cert_report.find("DR-FCC-06"), std::string::npos);
}

TEST_F(ActuatorDeepBITTest, ActuatorBITCallback) {
    bool callback_invoked = false;
    ActuatorBITReport callback_report;

    actuator_bit_->setBITCompleteCallback([&](const ActuatorBITReport& report) {
        callback_invoked = true;
        callback_report = report;
    });

    actuator_bit_->executePowerOnBIT();

    EXPECT_TRUE(callback_invoked);
    EXPECT_FALSE(callback_report.report_id.empty());
}

TEST_F(ActuatorDeepBITTest, ActuatorBITGetLastReport) {
    auto report = actuator_bit_->executePowerOnBIT();
    const auto& last_report = actuator_bit_->getLastReport();

    EXPECT_EQ(last_report.report_id, report.report_id);
    EXPECT_EQ(last_report.overall_status, report.overall_status);
}

TEST_F(ActuatorDeepBITTest, ActuatorBITRegisteredActuators) {
    auto ids = actuator_bit_->getRegisteredActuatorIds();

    EXPECT_EQ(ids.size(), actuator_manager_->getConfiguredActuatorCount());
    EXPECT_FALSE(ids.empty());
}

class FCCIntegratedBITTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

TEST_F(FCCIntegratedBITTest, FCCControlLawBITAvailable) {
    auto* control_law_bit = fcc_->getControlLawBIT();
    EXPECT_NE(control_law_bit, nullptr);
    EXPECT_TRUE(control_law_bit->isInitialized());
}

TEST_F(FCCIntegratedBITTest, FCCActuatorBITAvailable) {
    auto* actuator_bit = fcc_->getActuatorDeepBIT();
    EXPECT_NE(actuator_bit, nullptr);
    EXPECT_TRUE(actuator_bit->isInitialized());
}

TEST_F(FCCIntegratedBITTest, FCCExecuteControlLawDeepBIT) {
    RecordProperty("requirements", "FR-FCC-01 DR-FCC-06");
    auto report = fcc_->executeControlLawDeepBIT();

    EXPECT_EQ(report.overall_status, ControlLawBITStatus::PASS);
    EXPECT_EQ(report.total_tests, report.passed_tests);
    EXPECT_GT(report.total_tests, 0);
    EXPECT_FALSE(report.report_id.empty());
}

TEST_F(FCCIntegratedBITTest, FCCExecuteActuatorDeepBIT) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 DR-FCC-06");
    auto report = fcc_->executeActuatorDeepBIT();

    EXPECT_EQ(report.overall_status, ActuatorBITStatus::PASS);
    EXPECT_EQ(report.actuators_tested, 10U);
    EXPECT_EQ(report.actuators_passed, report.actuators_tested);
    EXPECT_FALSE(report.report_id.empty());
}

TEST_F(FCCIntegratedBITTest, FCCGetLastBITReports) {
    fcc_->executeControlLawDeepBIT();
    fcc_->executeActuatorDeepBIT();

    const auto& cl_report = fcc_->getLastControlLawBITReport();
    const auto& act_report = fcc_->getLastActuatorBITReport();

    EXPECT_FALSE(cl_report.report_id.empty());
    EXPECT_FALSE(act_report.report_id.empty());
}

TEST_F(FCCIntegratedBITTest, FCCGenerateBITComplianceReport) {
    fcc_->executeControlLawDeepBIT();
    fcc_->executeActuatorDeepBIT();

    auto report = fcc_->generateBITComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-FCC-06"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE REPORT"), std::string::npos);
    EXPECT_NE(report.find("CONTROL LAW"), std::string::npos);
    EXPECT_NE(report.find("ACTUATOR"), std::string::npos);
}

TEST_F(FCCIntegratedBITTest, FCCBuiltInTestsIncludeDeepBIT) {
    RecordProperty("requirements", "DR-FCC-06");
    EXPECT_TRUE(fcc_->runBuiltInTest());
}

class ControlLawBITConfigTest : public ::testing::Test {};

TEST_F(ControlLawBITConfigTest, DefaultConfig) {
    auto config = ControlLawBITConfig::getDefaultConfig();

    EXPECT_TRUE(config.enable_gain_verification);
    EXPECT_TRUE(config.enable_stability_analysis);
    EXPECT_TRUE(config.enable_rate_limit_tests);
    EXPECT_TRUE(config.enable_anti_windup_tests);
    EXPECT_TRUE(config.enable_cross_coupling_tests);
    EXPECT_TRUE(config.enable_mode_transition_tests);
    EXPECT_TRUE(config.enable_linearity_tests);
    EXPECT_TRUE(config.enable_envelope_integration_tests);
}

TEST_F(ControlLawBITConfigTest, DALA_Config) {
    auto config = ControlLawBITConfig::getDAL_A_Config();

    EXPECT_GE(config.stability_phase_margin_min_deg, 45.0);
    EXPECT_GE(config.stability_gain_margin_min_db, 6.0);
    EXPECT_LE(config.max_overshoot_percent, 10.0);
    EXPECT_LE(config.max_transition_transient_deg, 5.0);
    EXPECT_GE(config.test_points_per_axis, 10);
    EXPECT_GE(config.stability_test_samples, 500);
}

TEST_F(ControlLawBITConfigTest, TestPhasesIncludeAllPhases) {
    auto config = ControlLawBITConfig::getDefaultConfig();

    EXPECT_GE(config.test_phases.size(), 7);

    bool has_takeoff = false, has_cruise = false, has_landing = false;
    for (const auto& phase : config.test_phases) {
        if (phase == FlightPhase::TAKEOFF_ROLL) has_takeoff = true;
        if (phase == FlightPhase::CRUISE) has_cruise = true;
        if (phase == FlightPhase::LANDING) has_landing = true;
    }
    EXPECT_TRUE(has_takeoff);
    EXPECT_TRUE(has_cruise);
    EXPECT_TRUE(has_landing);
}

TEST_F(ControlLawBITConfigTest, TestModesIncludeMainModes) {
    auto config = ControlLawBITConfig::getDefaultConfig();

    EXPECT_GE(config.test_modes.size(), 4);
}

class StabilityMetricsTest : public ::testing::Test {};

TEST_F(StabilityMetricsTest, DefaultValues) {
    StabilityMetrics metrics;

    EXPECT_EQ(metrics.phase_margin_deg, 0.0);
    EXPECT_EQ(metrics.gain_margin_db, 0.0);
    EXPECT_EQ(metrics.bandwidth_hz, 0.0);
    EXPECT_EQ(metrics.damping_ratio, 0.0);
    EXPECT_EQ(metrics.settling_time_sec, 0.0);
    EXPECT_EQ(metrics.overshoot_percent, 0.0);
    EXPECT_FALSE(metrics.meets_requirements);
}

class ActuatorBITResultStructuresTest : public ::testing::Test {};

TEST_F(ActuatorBITResultStructuresTest, PositionAccuracyResultDefaults) {
    PositionAccuracyResult result;

    EXPECT_TRUE(result.actuator_id.empty());
    EXPECT_EQ(result.max_error_deg, 0.0);
    EXPECT_EQ(result.mean_error_deg, 0.0);
    EXPECT_EQ(result.rms_error_deg, 0.0);
    EXPECT_FALSE(result.meets_position_spec);
    EXPECT_EQ(result.status, ActuatorBITStatus::NOT_EXECUTED);
}

TEST_F(ActuatorBITResultStructuresTest, SlewRateResultDefaults) {
    SlewRateResult result;

    EXPECT_TRUE(result.actuator_id.empty());
    EXPECT_EQ(result.commanded_rate_deg_sec, 0.0);
    EXPECT_EQ(result.achieved_rate_deg_sec, 0.0);
    EXPECT_FALSE(result.meets_rate_spec);
    EXPECT_EQ(result.status, ActuatorBITStatus::NOT_EXECUTED);
}

TEST_F(ActuatorBITResultStructuresTest, RedundancySwitchoverResultDefaults) {
    RedundancySwitchoverResult result;

    EXPECT_TRUE(result.primary_actuator_id.empty());
    EXPECT_TRUE(result.redundant_actuator_id.empty());
    EXPECT_EQ(result.switchover_time_ms, 0.0);
    EXPECT_EQ(result.position_discontinuity_deg, 0.0);
    EXPECT_FALSE(result.redundancy_functional);
    EXPECT_EQ(result.status, ActuatorBITStatus::NOT_EXECUTED);
}

TEST_F(ActuatorBITResultStructuresTest, FailureModeResultDefaults) {
    FailureModeResult result;

    EXPECT_TRUE(result.actuator_id.empty());
    EXPECT_TRUE(result.failure_type.empty());
    EXPECT_FALSE(result.failure_detected);
    EXPECT_EQ(result.detection_time_ms, 0.0);
    EXPECT_FALSE(result.correct_response);
    EXPECT_EQ(result.status, ActuatorBITStatus::NOT_EXECUTED);
}

} // namespace test
} // namespace ap
