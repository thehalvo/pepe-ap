#include "flight_envelope_protection.h"
#include "fep_recovery_validation.h"
#include "warning_system.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

namespace ap {
namespace test {
namespace {

class FEPRecoveryTimeoutTest : public ::testing::Test {
protected:
    void SetUp() override {
        warning_system_ = createWarningSystem();
        ASSERT_EQ(warning_system_->initialize(), StatusCode::OK);
        fep_ = std::make_shared<StandardFEP>(
            config_, warning_system_.get(), [this] { return now_; });
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        fep_->setDynamicMarginsEnabled(false);
        fep_->setLimit(LimitType::MIN_SPEED, 120.0, 110.0);
        fep_->setLimit(LimitType::MAX_SPEED, 340.0, 350.0);
        fep_->setLimit(LimitType::MAX_AOA, 14.0, 16.0);
        fep_->setLimit(LimitType::MIN_AOA, -10.0, -15.0);
        fep_->setLimit(LimitType::MAX_BANK_ANGLE, 45.0, 60.0);
        fep_->setLimit(LimitType::MAX_PITCH_UP, 25.0, 30.0);
        fep_->setLimit(LimitType::MAX_PITCH_DOWN, -25.0, -30.0);
        fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 2.3, 2.5);
        fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -0.5, -1.0);
    }

    AircraftState normalState() const {
        AircraftState state;
        state.timestamp = now_;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = 4.0;
        state.attitude.pitch = 2.0;
        state.nz = 1.0;
        return state;
    }

    AircraftState unsafeState() const {
        AircraftState state = normalState();
        state.attitude.roll = 65.0;
        return state;
    }

    ControlCommands step(const AircraftState& state) {
        ControlCommands commands;
        commands.aileron = 0.8;
        commands.throttle = 0.5;
        commands.valid = true;
        return stepWithCommands(state, commands);
    }

    ControlCommands stepWithCommands(const AircraftState& state,
                                     const ControlCommands& commands) {
        EXPECT_EQ(fep_->update(state), StatusCode::OK);
        return fep_->protectCommands(commands);
    }

    TimePoint now_ = TimePoint{} + std::chrono::seconds(100);
    AircraftConfiguration config_;
    std::shared_ptr<WarningSystem> warning_system_;
    std::shared_ptr<StandardFEP> fep_;
};

TEST_F(FEPRecoveryTimeoutTest, DeadlineStartsAtDetectionAndWarningsRemainActive) {
    bool callback_received = false;
    warning_system_->registerWarningCallback([&](const ActiveWarning& warning) {
        if (warning.config.id == "FEP_RECOVERY_TIMEOUT") {
            callback_received = fep_->wasRecoveryTimeoutTriggered();
        }
    });
    ASSERT_EQ(fep_->update(unsafeState()), StatusCode::OK);
    now_ += std::chrono::milliseconds(4900);
    EXPECT_NEAR(fep_->getRecoveryElapsedTime(), 4.9, 1.0e-9);
    step(unsafeState());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_LE(fep_->getOptimalRecoveryTrajectory().total_time_sec, 0.1 + 1.0e-9);

    now_ += std::chrono::milliseconds(100);
    const ControlCommands output = step(unsafeState());
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 1u);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    EXPECT_TRUE(callback_received);
    EXPECT_LT(output.aileron, 0.0);

    now_ += std::chrono::seconds(2);
    EXPECT_LT(step(unsafeState()).aileron, 0.0);
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 1u);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    EXPECT_NEAR(fep_->getRecoveryElapsedTime(), 7.0, 1.0e-9);
}

TEST_F(FEPRecoveryTimeoutTest, DeadlineActionOverridesWorseningInputUntilRecovery) {
    AircraftState state = normalState();
    state.attitude.roll = 50.0;
    ControlCommands pilot_commands;
    pilot_commands.aileron = 0.8;
    pilot_commands.valid = true;

    stepWithCommands(state, pilot_commands);
    EXPECT_FALSE(fep_->isRecoveryDeadlineActionActive());

    now_ += std::chrono::seconds(5);
    state.timestamp = now_;
    const ControlCommands recovery_commands = stepWithCommands(state, pilot_commands);
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_TRUE(fep_->isRecoveryDeadlineActionActive());
    EXPECT_LT(recovery_commands.aileron, 0.0);
    EXPECT_TRUE(recovery_commands.valid);

    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(fep_->isRecoveryDeadlineActionActive());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
}

TEST_F(FEPRecoveryTimeoutTest, DeadlineActionDampsUnstableRatesAfterEnvelopeClears) {
    step(unsafeState());

    now_ += std::chrono::seconds(5);
    AircraftState unstable = normalState();
    unstable.roll_rate = 8.0;
    const ControlCommands recovery_commands = step(unstable);
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_TRUE(fep_->isRecoveryDeadlineActionActive());
    EXPECT_LT(recovery_commands.aileron, 0.0);
    EXPECT_TRUE(recovery_commands.valid);

    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(fep_->isRecoveryDeadlineActionActive());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, ValidRecoveryClearsWarningButRetainsMissedDeadline) {
    step(unsafeState());
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    ASSERT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));

    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(fep_->isRecoveryTrajectoryActive());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_DOUBLE_EQ(fep_->getRecoveryElapsedTime(), 0.0);

    now_ += std::chrono::milliseconds(20);
    step(unsafeState());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 2u);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, SafeStateAtDeadlineCountsAsTimelyRecovery) {
    step(unsafeState());
    now_ += std::chrono::seconds(5);
    step(normalState());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 0u);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, LateFirstSafeSampleCountsAsMissedDeadline) {
    step(unsafeState());
    now_ += std::chrono::milliseconds(5001);
    step(normalState());
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 1u);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, InvalidStateDoesNotIndicateRecovery) {
    step(unsafeState());
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    AircraftState invalid = normalState();
    invalid.attitude.pitch = std::numeric_limits<double>::quiet_NaN();
    now_ += std::chrono::milliseconds(20);
    step(invalid);
    EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, StaleSafeSampleDoesNotClearWarning) {
    const AircraftState unsafe = unsafeState();
    step(unsafe);
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    AircraftState stale = normalState();
    stale.timestamp = unsafe.timestamp;
    now_ += std::chrono::milliseconds(20);
    step(stale);
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, RapidAttitudeMotionDoesNotIndicateRecovery) {
    step(unsafeState());
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    now_ += std::chrono::milliseconds(20);
    AircraftState state = normalState();
    state.roll_rate = 20.0;
    step(state);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    state.roll_rate = 0.0;
    state.pitch_rate = 3.0;
    now_ += std::chrono::milliseconds(20);
    state.timestamp = now_;
    step(state);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, MissingCriticalSensorsDoNotIndicateRecovery) {
    step(unsafeState());
    now_ += std::chrono::seconds(5);
    step(unsafeState());
    now_ += std::chrono::milliseconds(20);
    AircraftState state = normalState();
    state.sensor_status.airspeed_primary_valid = false;
    state.sensor_status.airspeed_secondary_valid = false;
    state.sensor_status.airspeed_standby_valid = false;
    state.sensor_status.any_airspeed_valid = false;
    step(state);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
    now_ += std::chrono::milliseconds(20);
    step(normalState());
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_RECOVERY_TIMEOUT"));
}

TEST_F(FEPRecoveryTimeoutTest, ValidationRequiresObservedTimedRecovery) {
    validation::FEPRecoveryValidation validator;
    ASSERT_TRUE(validator.initialize(config_, fep_));
    AircraftState unsafe = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, unsafe));
    ControlCommands commands;
    commands.valid = true;
    ASSERT_EQ(fep_->update(unsafe), StatusCode::OK);
    validator.updateValidation(unsafe, commands, fep_->protectCommands(commands));
    auto result = validator.completeValidation();
    EXPECT_FALSE(result.validation_passed);
    EXPECT_FALSE(result.timing_requirements_met);
    EXPECT_TRUE(std::isnan(result.total_recovery_time_sec));

    now_ += std::chrono::seconds(1);
    unsafe = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, unsafe));
    ASSERT_EQ(fep_->update(unsafe), StatusCode::OK);
    validator.updateValidation(unsafe, commands, fep_->protectCommands(commands));
    now_ += std::chrono::milliseconds(4900);
    AircraftState safe = normalState();
    ASSERT_EQ(fep_->update(safe), StatusCode::OK);
    validator.updateValidation(safe, commands, fep_->protectCommands(commands));
    result = validator.completeValidation();
    EXPECT_TRUE(result.timing_requirements_met);
    EXPECT_NEAR(result.total_recovery_time_sec, 4.9, 1.0e-9);
}

TEST_F(FEPRecoveryTimeoutTest, ValidationRejectsLateAndRepeatedSamples) {
    validation::FEPRecoveryValidation validator;
    ASSERT_TRUE(validator.initialize(config_, fep_));
    ControlCommands commands;
    commands.valid = true;
    AircraftState unsafe = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, unsafe));
    ASSERT_EQ(fep_->update(unsafe), StatusCode::OK);
    validator.updateValidation(unsafe, commands, fep_->protectCommands(commands));
    now_ += std::chrono::milliseconds(5100);
    AircraftState safe = normalState();
    ASSERT_EQ(fep_->update(safe), StatusCode::OK);
    validator.updateValidation(safe, commands, fep_->protectCommands(commands));
    auto result = validator.completeValidation();
    EXPECT_FALSE(result.timing_requirements_met);
    EXPECT_NEAR(result.total_recovery_time_sec, 5.1, 1.0e-9);

    now_ += std::chrono::seconds(1);
    unsafe = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, unsafe));
    ASSERT_EQ(fep_->update(unsafe), StatusCode::OK);
    validator.updateValidation(unsafe, commands, fep_->protectCommands(commands));
    validator.updateValidation(unsafe, commands, fep_->protectCommands(commands));
    now_ += std::chrono::seconds(1);
    safe = normalState();
    ASSERT_EQ(fep_->update(safe), StatusCode::OK);
    validator.updateValidation(safe, commands, fep_->protectCommands(commands));
    result = validator.completeValidation();
    EXPECT_FALSE(result.timing_requirements_met);
    EXPECT_EQ(result.data_validity_percent, 0.0);
}

TEST_F(FEPRecoveryTimeoutTest, ValidationDetectsAdditionalLimitExceedance) {
    validation::FEPRecoveryValidation validator;
    ASSERT_TRUE(validator.initialize(config_, fep_));
    ControlCommands commands;
    commands.valid = true;
    AircraftState state = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, state));
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    validator.updateValidation(state, commands, fep_->protectCommands(commands));
    now_ += std::chrono::seconds(1);
    state = unsafeState();
    state.attitude.pitch = 35.0;
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    validator.updateValidation(state, commands, fep_->protectCommands(commands));
    now_ += std::chrono::seconds(1);
    state = normalState();
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    validator.updateValidation(state, commands, fep_->protectCommands(commands));
    const auto result = validator.completeValidation();
    EXPECT_TRUE(result.timing_requirements_met);
    EXPECT_TRUE(result.secondary_exceedances);
    EXPECT_FALSE(result.validation_passed);
}

TEST_F(FEPRecoveryTimeoutTest, ValidationRejectsInvalidControlOutput) {
    validation::FEPRecoveryValidation validator;
    ASSERT_TRUE(validator.initialize(config_, fep_));
    AircraftState state = unsafeState();
    ASSERT_TRUE(validator.startValidation(validation::RecoveryScenarioType::OVERBANK_RECOVERY, state));
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    ControlCommands pilot;
    pilot.valid = true;
    ControlCommands invalid = fep_->protectCommands(pilot);
    invalid.aileron = std::numeric_limits<double>::quiet_NaN();
    validator.updateValidation(state, pilot, invalid);
    const auto result = validator.completeValidation();
    EXPECT_FALSE(result.validation_passed);
    EXPECT_FALSE(result.timing_requirements_met);
    EXPECT_EQ(result.data_validity_percent, 0.0);
}

} // namespace
} // namespace test
} // namespace ap
