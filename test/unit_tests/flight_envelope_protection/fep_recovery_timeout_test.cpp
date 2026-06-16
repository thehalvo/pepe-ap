/**
 * @file fep_recovery_timeout_test.cpp
 * @brief Unit tests for FEP Recovery Runtime Timeout Enforcement per PR-FEP-06
 *
 * Performance Requirements Verified:
 * - [PR-FEP-06]: System shall recover aircraft to safe flight condition within 5 seconds
 *                of protection activation. If recovery exceeds this timeout, force
 *                termination with appropriate alerts.
 *
 * Design Requirements Verified:
 * - [DR-FEP-03]: System shall log all protection activations with timestamps
 *
 * Safety Requirements Verified:
 * - [SR-FEP-01]: FEP software shall be assigned DO-178C DAL A
 */

#include "flight_envelope_protection.h"
#include "ap_types.h"
#include "logger.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class FEPRecoveryTimeoutTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfiguration();
        fep_ = std::make_unique<StandardFEP>(config_, nullptr);
        ASSERT_EQ(StatusCode::OK, fep_->initialize());
    }

    void TearDown() override {
        fep_.reset();
    }

    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;

        config.envelope_limits.min_speed_knots.soft_limit = 120.0;
        config.envelope_limits.min_speed_knots.hard_limit = 110.0;
        config.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config.envelope_limits.max_speed_knots.hard_limit = 350.0;
        config.envelope_limits.max_aoa_deg.soft_limit = 14.0;
        config.envelope_limits.max_aoa_deg.hard_limit = 16.0;
        config.envelope_limits.max_bank_angle_deg.soft_limit = 45.0;
        config.envelope_limits.max_bank_angle_deg.hard_limit = 60.0;
        config.envelope_limits.max_pitch_up_deg.soft_limit = 25.0;
        config.envelope_limits.max_pitch_up_deg.hard_limit = 30.0;
        config.envelope_limits.max_load_factor_g.soft_limit = 2.3;
        config.envelope_limits.max_load_factor_g.hard_limit = 2.5;

        return config;
    }

    AircraftState createNormalAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.attitude.pitch = 2.5;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 45.0;
        state.angle_of_attack = 2.0;
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.nx = 0.0;
        state.ny = 0.0;
        state.nz = 1.0;
        state.vmo = 350.0;
        state.angle_of_attack_critical = 16.0;
        return state;
    }

    AircraftState createEnvelopeViolationState() {
        AircraftState state = createNormalAircraftState();
        state.airspeed = 108.0;
        state.angle_of_attack = 15.5;
        state.attitude.pitch = 12.0;
        state.vertical_speed = -500.0;
        return state;
    }

    ControlCommands createNeutralCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }

    std::unique_ptr<StandardFEP> fep_;
    AircraftConfiguration config_;
};

/**
 * @test Verify MAX_RECOVERY_TIME_SEC constant is defined as 5.0 seconds per PR-FEP-06
 */
TEST_F(FEPRecoveryTimeoutTest, MaxRecoveryTimeConstantIs5Seconds) {
    EXPECT_DOUBLE_EQ(StandardFEP::MAX_RECOVERY_TIME_SEC, 5.0);
}

/**
 * @test Verify recovery timeout flag is initially false
 */
TEST_F(FEPRecoveryTimeoutTest, RecoveryTimeoutInitiallyFalse) {
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
}

/**
 * @test Verify recovery timeout count is initially zero
 */
TEST_F(FEPRecoveryTimeoutTest, RecoveryTimeoutCountInitiallyZero) {
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 0u);
}

/**
 * @test Verify elapsed recovery time is zero when not in recovery mode
 */
TEST_F(FEPRecoveryTimeoutTest, ElapsedTimeZeroWhenNotInRecovery) {
    AircraftState normal_state = createNormalAircraftState();
    fep_->update(normal_state);

    EXPECT_FALSE(fep_->isRecoveryTrajectoryActive());
    EXPECT_DOUBLE_EQ(fep_->getRecoveryElapsedTime(), 0.0);
}

/**
 * @test Verify recovery mode activates when envelope limits are violated
 */
TEST_F(FEPRecoveryTimeoutTest, RecoveryActivatesOnEnvelopeViolation) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
}

/**
 * @test Verify elapsed time increases while in recovery mode
 */
TEST_F(FEPRecoveryTimeoutTest, ElapsedTimeIncreasesInRecoveryMode) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());

    double elapsed1 = fep_->getRecoveryElapsedTime();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    double elapsed2 = fep_->getRecoveryElapsedTime();

    EXPECT_GT(elapsed2, elapsed1);
    EXPECT_GT(elapsed2, 0.0);
}

/**
 * @test Verify recovery within timeout does not trigger timeout flag
 */
TEST_F(FEPRecoveryTimeoutTest, RecoveryWithinTimeoutNoFlag) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    fep_->protectCommands(cmds);

    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
}

/**
 * @test Verify successful recovery completion clears timeout flag
 */
TEST_F(FEPRecoveryTimeoutTest, SuccessfulRecoveryCompletionClearsFlag) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());

    AircraftState normal_state = createNormalAircraftState();
    fep_->update(normal_state);
    fep_->protectCommands(cmds);

    EXPECT_FALSE(fep_->isRecoveryTrajectoryActive());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());
}

/**
 * @test Verify recovery timeout is enforced after 5 seconds per PR-FEP-06
 *
 * This test simulates a prolonged recovery state by repeatedly calling
 * protectCommands with an envelope violation state, sleeping between
 * calls to allow real time to pass. After the 5 second timeout, the
 * recovery should be forcibly terminated.
 */
TEST_F(FEPRecoveryTimeoutTest, RecoveryTimeoutEnforcedAfter5Seconds) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();

    auto start = std::chrono::steady_clock::now();

    fep_->protectCommands(cmds);
    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 0u);

    while (fep_->isRecoveryTrajectoryActive()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        fep_->update(violation_state);
        fep_->protectCommands(cmds);

        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();

        if (elapsed > 6.0) {
            break;
        }
    }

    EXPECT_FALSE(fep_->isRecoveryTrajectoryActive());
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 1u);
}

/**
 * @test Verify multiple recovery timeout events are counted
 */
TEST_F(FEPRecoveryTimeoutTest, MultipleTimeoutEventsAreCounted) {
    ControlCommands cmds = createNeutralCommands();

    for (int cycle = 0; cycle < 2; ++cycle) {
        AircraftState violation_state = createEnvelopeViolationState();
        fep_->update(violation_state);

        auto start = std::chrono::steady_clock::now();
        fep_->protectCommands(cmds);

        while (fep_->isRecoveryTrajectoryActive()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            fep_->update(violation_state);
            fep_->protectCommands(cmds);

            auto elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            if (elapsed > 6.0) {
                break;
            }
        }

        AircraftState normal_state = createNormalAircraftState();
        fep_->update(normal_state);
        fep_->protectCommands(cmds);
    }

    EXPECT_EQ(fep_->getRecoveryTimeoutCount(), 2u);
}

/**
 * @test Verify recovery elapsed time reflects actual duration
 */
TEST_F(FEPRecoveryTimeoutTest, ElapsedTimeReflectsActualDuration) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    double elapsed = fep_->getRecoveryElapsedTime();
    EXPECT_GE(elapsed, 0.4);
    EXPECT_LE(elapsed, 0.7);
}

/**
 * @test Verify timeout enforcement does not prevent subsequent recoveries
 */
TEST_F(FEPRecoveryTimeoutTest, TimeoutDoesNotPreventSubsequentRecoveries) {
    ControlCommands cmds = createNeutralCommands();

    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    auto start = std::chrono::steady_clock::now();
    fep_->protectCommands(cmds);

    while (fep_->isRecoveryTrajectoryActive()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        fep_->update(violation_state);
        fep_->protectCommands(cmds);

        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed > 6.0) {
            break;
        }
    }

    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());

    AircraftState normal_state = createNormalAircraftState();
    fep_->update(normal_state);
    fep_->protectCommands(cmds);

    fep_->update(violation_state);
    fep_->protectCommands(cmds);

    EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
}

/**
 * @test Verify timeout boundary condition at exactly 5 seconds
 */
TEST_F(FEPRecoveryTimeoutTest, TimeoutBoundaryConditionAt5Seconds) {
    AircraftState violation_state = createEnvelopeViolationState();
    fep_->update(violation_state);

    ControlCommands cmds = createNeutralCommands();
    fep_->protectCommands(cmds);

    ASSERT_TRUE(fep_->isRecoveryTrajectoryActive());

    std::this_thread::sleep_for(std::chrono::milliseconds(4800));
    fep_->update(violation_state);
    fep_->protectCommands(cmds);

    EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
    EXPECT_FALSE(fep_->wasRecoveryTimeoutTriggered());

    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    fep_->update(violation_state);
    fep_->protectCommands(cmds);

    EXPECT_FALSE(fep_->isRecoveryTrajectoryActive());
    EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
}

} // namespace test
} // namespace ap
