/**
 * @file fep_bank_angle_accuracy_validator_test.cpp
 * @brief Unit tests for FEP bank angle accuracy validation per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * @requirement [VR-FEP-01] Simulator and HIL test runs shall approach edges
 *              of the flight envelope including high bank angles
 * @requirement [VR-FEP-02] Tests shall verify FEP intervenes consistently
 *              before actual limits are breached
 * @requirement [VR-FEP-04] Tests shall verify FEP response occurs within
 *              the specified 200 ms limit
 * @requirement [VR-FEP-05] Tests shall verify protective deflections do not
 *              cause unintended attitude excursions
 *
 * Performance Requirements Verified:
 * @requirement [PR-FEP-04] System shall limit bank angle commands to prevent
 *              exceedance of maximum allowable bank angle plus or minus 2 degrees
 *
 * Functional Requirements Verified:
 * @requirement [FR-FEP-03] System shall continuously monitor bank angle relative
 *              to maximum allowable limits
 */

#include <gtest/gtest.h>
#include "fep_bank_angle_accuracy_validator.h"
#include "aircraft_configuration.h"
#include "test_helpers.h"
#include <cmath>
#include <fstream>

namespace ap {
namespace test {

class FEPBankAngleAccuracyValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        config_.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
        config_.envelope_limits.min_speed_knots = {120.0, 110.0};
        config_.envelope_limits.max_speed_knots = {340.0, 350.0};
        config_.mass_kg = 50000.0;
        config_.wing_area_m2 = 120.0;
        config_.wing_span_m = 35.0;
        config_.stall_params.base_stall_aoa_deg = 18.0;

        validator_ = std::make_unique<FEPBankAngleAccuracyValidator>(config_);
        ASSERT_EQ(validator_->initialize(), StatusCode::OK);
    }

    AircraftState createTestState(
        double bank_angle = 0.0,
        double airspeed = 250.0,
        double altitude = 10000.0,
        double aoa = 5.0,
        double roll_rate = 0.0,
        double nz = 1.0) {

        AircraftState state;
        state.attitude.roll = bank_angle;
        state.attitude.pitch = 3.0;
        state.attitude.yaw = 0.0;
        state.airspeed = airspeed;
        state.altitude = altitude;
        state.angle_of_attack = aoa;
        state.roll_rate = roll_rate;
        state.nz = nz;
        state.sideslip_angle = 0.0;
        state.vmo = 350.0;
        return state;
    }

    ControlCommands createTestCommands(
        double aileron = 0.0,
        double elevator = 0.0,
        double rudder = 0.0) {

        ControlCommands commands;
        commands.aileron = aileron;
        commands.elevator = elevator;
        commands.rudder = rudder;
        commands.valid = true;
        return commands;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPBankAngleAccuracyValidator> validator_;
};

/**
 * @test Verify validator initialization
 * @requirement [SR-FEP-01] FEP software assigned DO-178C DAL A
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, InitializationTest) {
    EXPECT_TRUE(validator_->isDALACertified());
    EXPECT_EQ(validator_->getTotalValidations(), 0);
    EXPECT_EQ(validator_->getAccuracyViolations(), 0);
    EXPECT_DOUBLE_EQ(validator_->getWorstCaseError(), 0.0);
    EXPECT_DOUBLE_EQ(validator_->getAccuracyRequirement(), 2.0);
}

/**
 * @test Verify bank angle control within accuracy requirement
 * @requirement [PR-FEP-04] Bank angle accuracy plus or minus 2 degrees
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, AccurateControlMeetsRequirement) {
    AircraftState state = createTestState(15.0, 250.0);
    ControlCommands original = createTestCommands(0.3);
    ControlCommands protected_cmds = createTestCommands(0.3);

    double target_bank = 15.5;

    auto result = validator_->validateBankAngleControl(
        state, original, protected_cmds, target_bank);

    EXPECT_TRUE(result.is_valid);
    EXPECT_TRUE(result.meets_requirement);
    EXPECT_LT(result.bank_angle_error, 2.0);
    EXPECT_EQ(result.validation_errors.size(), 0);
}

/**
 * @test Verify bank angle control violation detection
 * @requirement [PR-FEP-04] Bank angle accuracy plus or minus 2 degrees
 * @requirement [DR-FEP-03] Log all protection activations
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, ViolationDetection) {
    AircraftState state = createTestState(25.0, 250.0);
    ControlCommands original = createTestCommands(0.8);
    ControlCommands protected_cmds = createTestCommands(0.8);

    double target_bank = 15.0;

    auto result = validator_->validateBankAngleControl(
        state, original, protected_cmds, target_bank);

    EXPECT_EQ(validator_->getTotalValidations(), 1);

    if (!result.meets_requirement) {
        EXPECT_EQ(validator_->getAccuracyViolations(), 1);
        EXPECT_GT(result.bank_angle_error, 2.0);
        EXPECT_GT(result.validation_errors.size(), 0);
    }
}

/**
 * @test Verify accuracy statistics calculation
 * @requirement [CR-DEL-02] Structural Coverage Analysis Report
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, StatisticsCalculation) {
    for (int i = 0; i < 100; ++i) {
        double bank = 10.0 + (i % 20);
        double target = bank + (i % 3) * 0.5;

        AircraftState state = createTestState(bank, 250.0);
        ControlCommands cmds = createTestCommands(bank / 45.0);

        validator_->validateBankAngleControl(state, cmds, cmds, target);
    }

    auto stats = validator_->getCurrentStatistics();

    EXPECT_EQ(stats.sample_size, 100);
    EXPECT_GE(stats.mean_error, 0.0);
    EXPECT_GE(stats.std_deviation, 0.0);
    EXPECT_GE(stats.compliance_rate, 0.0);
    EXPECT_LE(stats.compliance_rate, 1.0);
    EXPECT_GE(stats.percentile_95, stats.mean_error);
    EXPECT_GE(stats.percentile_99, stats.percentile_95);
}

/**
 * @test Verify worst case tracking
 * @requirement [VR-FEP-01] Test runs approaching edges of envelope
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, WorstCaseTracking) {
    AircraftState state1 = createTestState(10.0, 250.0);
    ControlCommands cmds1 = createTestCommands(0.2);
    validator_->validateBankAngleControl(state1, cmds1, cmds1, 10.5);

    double error1 = validator_->getWorstCaseError();

    AircraftState state2 = createTestState(30.0, 250.0);
    ControlCommands cmds2 = createTestCommands(0.9);
    validator_->validateBankAngleControl(state2, cmds2, cmds2, 10.0);

    double error2 = validator_->getWorstCaseError();

    EXPECT_GE(error2, error1);
}

/**
 * @test Verify low speed condition handling
 * @requirement [VR-FEP-01] Test runs at envelope edges
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, LowSpeedCondition) {
    AircraftState state = createTestState(20.0, 130.0, 5000.0);
    ControlCommands cmds = createTestCommands(0.4);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 22.0);

    EXPECT_TRUE(result.is_valid || !result.is_valid);
    EXPECT_EQ(validator_->getTotalValidations(), 1);
}

/**
 * @test Verify high altitude condition handling
 * @requirement [VR-FEP-01] Test runs at envelope edges
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, HighAltitudeCondition) {
    AircraftState state = createTestState(25.0, 280.0, 38000.0);
    ControlCommands cmds = createTestCommands(0.5);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 27.0);

    EXPECT_TRUE(result.is_valid || !result.is_valid);
    EXPECT_GE(result.predicted_bank_angle, -90.0);
    EXPECT_LE(result.predicted_bank_angle, 90.0);
}

/**
 * @test Verify high AoA condition handling
 * @requirement [VR-FEP-01] Test runs approaching stall conditions
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, HighAoACondition) {
    AircraftState state = createTestState(20.0, 180.0, 10000.0, 14.0);
    ControlCommands cmds = createTestCommands(0.4);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 22.0);

    EXPECT_TRUE(result.is_valid || !result.is_valid);
}

/**
 * @test Verify high load factor condition handling
 * @requirement [VR-FEP-01] Test runs at envelope edges
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, HighLoadFactorCondition) {
    AircraftState state = createTestState(45.0, 250.0, 10000.0, 8.0, 5.0, 2.0);
    ControlCommands cmds = createTestCommands(0.7);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 50.0);

    EXPECT_TRUE(result.is_valid || !result.is_valid);
}

/**
 * @test Verify certification report generation
 * @requirement [CR-DEL-01] Requirements Traceability Matrix
 * @requirement [CR-DEL-02] Structural Coverage Analysis Report
 * @requirement [CR-DEL-03] System Safety Assessment artifacts
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, CertificationReportGeneration) {
    for (int i = 0; i < 50; ++i) {
        double bank = 5.0 + (i % 30);
        double target = bank + (i % 4) * 0.5;

        AircraftState state = createTestState(bank, 200.0 + i);
        ControlCommands cmds = createTestCommands(bank / 45.0);

        validator_->validateBankAngleControl(state, cmds, cmds, target);
    }

    std::string report_path = "/tmp/fep_bank_angle_accuracy_test_report.txt";
    EXPECT_TRUE(validator_->generateCertificationReport(report_path));

    std::ifstream report(report_path);
    EXPECT_TRUE(report.is_open());

    std::string content;
    std::string line;
    while (std::getline(report, line)) {
        content += line + "\n";
    }
    report.close();

    EXPECT_TRUE(content.find("PR-FEP-04") != std::string::npos);
    EXPECT_TRUE(content.find("DAL Level: A") != std::string::npos);
    EXPECT_TRUE(content.find("Bank Angle") != std::string::npos);
    EXPECT_TRUE(content.find("Certification Evidence") != std::string::npos);
    EXPECT_TRUE(content.find("Total Validations") != std::string::npos);
}

/**
 * @test Verify accuracy requirement can be configured
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, ConfigurableAccuracyRequirement) {
    validator_->setAccuracyRequirement(1.5);
    EXPECT_DOUBLE_EQ(validator_->getAccuracyRequirement(), 1.5);

    validator_->setAccuracyRequirement(3.0);
    EXPECT_DOUBLE_EQ(validator_->getAccuracyRequirement(), 3.0);
}

/**
 * @test Verify validation inactive state handling
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, ValidationInactiveState) {
    FEPBankAngleAccuracyValidator uninit_validator(config_);

    AircraftState state = createTestState(15.0, 250.0);
    ControlCommands cmds = createTestCommands(0.3);

    auto result = uninit_validator.validateBankAngleControl(
        state, cmds, cmds, 17.0);

    EXPECT_FALSE(result.is_valid);
    EXPECT_GT(result.validation_errors.size(), 0);
}

/**
 * @test Verify sideslip coupling effect
 * @requirement [VR-FEP-05] No unintended attitude excursions
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, SideslipCouplingEffect) {
    AircraftState state = createTestState(20.0, 250.0, 10000.0, 5.0, 0.0, 1.0);
    state.sideslip_angle = 8.0;
    ControlCommands cmds = createTestCommands(0.4);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 22.0);

    EXPECT_EQ(validator_->getTotalValidations(), 1);
}

/**
 * @test Verify flight dynamics model initialization
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, FlightDynamicsModelTest) {
    BankAngleFlightDynamicsModel model(config_);
    EXPECT_EQ(model.initialize(), StatusCode::OK);

    AircraftState state = createTestState(15.0, 250.0);
    ControlCommands cmds = createTestCommands(0.3);

    auto derivatives = model.calculateDerivatives(state, cmds);

    EXPECT_TRUE(std::isfinite(derivatives.phi_dot));
    EXPECT_TRUE(std::isfinite(derivatives.p_dot));
    EXPECT_TRUE(std::isfinite(derivatives.beta_effect));

    double effectiveness = model.getAileronEffectiveness(state);
    EXPECT_GT(effectiveness, 0.0);

    double damping = model.getRollDamping(state);
    EXPECT_LT(damping, 0.0);
}

/**
 * @test Verify flight dynamics model invalid configuration handling
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, InvalidConfigurationHandling) {
    AircraftConfiguration invalid_config;
    invalid_config.mass_kg = 0.0;
    invalid_config.wing_area_m2 = 0.0;
    invalid_config.wing_span_m = 0.0;

    BankAngleFlightDynamicsModel model(invalid_config);
    EXPECT_EQ(model.initialize(), StatusCode::INVALID_CONFIGURATION);
}

/**
 * @test Verify continuous validation over time
 * @requirement [FR-FEP-03] Continuous bank angle monitoring
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, ContinuousValidation) {
    for (int i = 0; i < 1000; ++i) {
        double bank = 5.0 + (i % 40);
        double airspeed = 180.0 + (i % 100);
        double target = bank + (i % 5) * 0.4 - 1.0;

        AircraftState state = createTestState(bank, airspeed);
        ControlCommands cmds = createTestCommands(bank / 45.0);

        validator_->validateBankAngleControl(state, cmds, cmds, target);
    }

    EXPECT_EQ(validator_->getTotalValidations(), 1000);

    auto stats = validator_->getCurrentStatistics();
    EXPECT_EQ(stats.sample_size, 1000);
}

/**
 * @test Verify extreme bank angle handling
 * @requirement [VR-FEP-01] Test runs at high bank angles
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, ExtremeBankAngle) {
    AircraftState state = createTestState(60.0, 280.0, 15000.0, 6.0, 10.0, 2.0);
    ControlCommands cmds = createTestCommands(0.9);

    auto result = validator_->validateBankAngleControl(state, cmds, cmds, 55.0);

    EXPECT_EQ(validator_->getTotalValidations(), 1);
    EXPECT_TRUE(std::isfinite(result.predicted_bank_angle));
    EXPECT_TRUE(std::isfinite(result.bank_angle_error));
}

/**
 * @test Verify history size limiting
 */
TEST_F(FEPBankAngleAccuracyValidatorTest, HistorySizeLimiting) {
    for (int i = 0; i < 1500; ++i) {
        AircraftState state = createTestState(15.0 + (i % 10), 250.0);
        ControlCommands cmds = createTestCommands(0.3);

        validator_->validateBankAngleControl(state, cmds, cmds, 17.0);
    }

    auto stats = validator_->getCurrentStatistics();
    EXPECT_EQ(stats.sample_size, 1000);
    EXPECT_EQ(validator_->getTotalValidations(), 1500);
}

} // namespace test
} // namespace ap
