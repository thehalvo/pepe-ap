#include <gtest/gtest.h>
#include "control_surface_actuator_manager.h"
#include "control_surface_mixer.h"
#include "aircraft_configuration.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

using namespace ap;

class ControlSurfaceDeflectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default aircraft configuration
        config_ = AircraftConfiguration();

        // Create mixer
        mixer_ = ControlSurfaceMixerFactory::createConventionalConfiguration(config_);

        ASSERT_NE(mixer_, nullptr);
    }

    void TearDown() override {
        mixer_.reset();
    }

    static ControlSurfaceDeflections settle(ControlSurfaceMixer& mixer,
                                            const ControlCommands& commands,
                                            const AircraftState& state) {
        // Two seconds at 50 Hz allow full travel from neutral for these surfaces.
        ControlSurfaceDeflections frame;
        for (int cycle = 0; cycle < 100; ++cycle) {
            frame = mixer.mix(commands, state, 0.02);
        }
        return frame;
    }

    AircraftConfiguration config_;
    std::unique_ptr<ControlSurfaceMixer> mixer_;
};

/**
 * @brief Test: Verify mixer initialization
 * Requirement: FCC-SURF-1.1
 */
TEST_F(ControlSurfaceDeflectionTest, MixerInitialization) {
    ASSERT_NE(mixer_, nullptr);

    // Mixer should start in neutral position
    ControlCommands commands;
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;  // Nominal cruise speed

    ControlSurfaceDeflections deflections = mixer_->mix(commands, state, 0.02);

    EXPECT_NEAR(deflections.elevator_left, 0.0, 0.1);
    EXPECT_NEAR(deflections.elevator_right, 0.0, 0.1);
    EXPECT_NEAR(deflections.aileron_left, 0.0, 0.1);
    EXPECT_NEAR(deflections.aileron_right, 0.0, 0.1);
    EXPECT_NEAR(deflections.rudder_upper, 0.0, 0.1);

    EXPECT_FALSE(deflections.elevator_saturated);
    EXPECT_FALSE(deflections.aileron_saturated);
    EXPECT_FALSE(deflections.rudder_saturated);
}

/**
 * @brief Test: Verify pitch control to elevator deflection conversion
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, PitchCommandToElevatorDeflection) {
    ControlCommands commands;
    commands.elevator = 0.5;  // 50% pitch up command
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // For conventional config, elevator coefficient is 25.0 degrees
    // So 0.5 command should give ~12.5 degrees
    EXPECT_GT(deflections.elevator_left, 10.0);
    EXPECT_LT(deflections.elevator_left, 15.0);

    // Left and right elevators should move together for pitch
    EXPECT_NEAR(deflections.elevator_left, deflections.elevator_right, 0.1);
}

TEST_F(ControlSurfaceDeflectionTest, LoadFactorLimitUsesTotalNormalLoadFactor) {
    RecordProperty("requirements", "PR-FEP-05 FCC-SURF-2.1");
    mixer_->setRateLimitingEnabled(false);

    ControlCommands commands;
    commands.elevator = 1.0;
    AircraftState state;
    state.airspeed = 150.0;

    state.nz = 1.0;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 25.0);

    state.nz = 2.0;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 25.0);

    state.nz = config_.envelope_limits.max_load_factor_g.soft_limit;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);

    state.nz = config_.envelope_limits.max_load_factor_g.hard_limit;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);

    state.nz = 0.0;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 25.0);

    state.nz = config_.envelope_limits.min_load_factor_g.soft_limit;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);

    state.nz = config_.envelope_limits.min_load_factor_g.hard_limit;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);

    state.nz = 1.0;
    state.load_factor_g = config_.envelope_limits.max_load_factor_g.soft_limit;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);

    state.load_factor_g = 1.0;
    state.normal_acceleration_valid = false;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, 15.0);
}

/**
 * @brief Test: Verify roll control to aileron deflection conversion
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, RollCommandToAileronDeflection) {
    ControlCommands commands;
    commands.elevator = 0.0;
    commands.aileron = 0.5;  // 50% right roll command
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // For conventional config, aileron coefficient is ±20.0 degrees
    // Left aileron should be negative (down), right positive (up)
    EXPECT_LT(deflections.aileron_left, -8.0);
    EXPECT_GT(deflections.aileron_left, -12.0);

    EXPECT_GT(deflections.aileron_right, 8.0);
    EXPECT_LT(deflections.aileron_right, 12.0);

    // Ailerons should be symmetric
    EXPECT_NEAR(std::abs(deflections.aileron_left), std::abs(deflections.aileron_right), 0.1);
}

/**
 * @brief Test: Verify yaw control to rudder deflection conversion
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, YawCommandToRudderDeflection) {
    ControlCommands commands;
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.4;  // 40% right yaw command

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // For conventional config, rudder coefficient is 25.0 degrees
    // So 0.4 command should give ~10 degrees
    EXPECT_GT(deflections.rudder_upper, 8.0);
    EXPECT_LT(deflections.rudder_upper, 12.0);
}

TEST_F(ControlSurfaceDeflectionTest, SafeStateCommandsAreConvertedToNormalizedUnits) {
    SafeStateControlCommands safe_commands;
    safe_commands.elevator_deg = 5.0;
    safe_commands.aileron_deg = 4.0;
    safe_commands.rudder_deg = -5.0;
    safe_commands.throttle_pct = 50.0;

    const ControlCommands commands = mixer_->convertSafeStateCommands(safe_commands);

    ASSERT_TRUE(commands.valid);
    EXPECT_NEAR(commands.elevator, 0.2, 1e-9);
    EXPECT_NEAR(commands.aileron, 0.2, 1e-9);
    EXPECT_NEAR(commands.rudder, -0.2, 1e-9);
    EXPECT_NEAR(commands.throttle, 0.5, 1e-9);

    AircraftState state;
    state.airspeed = 150.0;
    const auto deflections = settle(*mixer_, commands, state);
    EXPECT_NEAR(deflections.elevator_left, 5.0, 0.1);
    EXPECT_NEAR(deflections.aileron_left, -4.0, 0.1);
    EXPECT_NEAR(deflections.rudder_upper, -5.0, 0.1);
}

TEST_F(ControlSurfaceDeflectionTest, SafeStateCommandsRejectInvalidThrottlePercentage) {
    SafeStateControlCommands safe_commands;
    safe_commands.throttle_pct = 101.0;

    const ControlCommands commands = mixer_->convertSafeStateCommands(safe_commands);

    EXPECT_FALSE(commands.valid);
}

TEST_F(ControlSurfaceDeflectionTest, FirstCommandAndReversalRespectEachSurfaceRate) {
    RecordProperty("requirements", "FR-FCC-07 FCC-SURF-2.2 FCC-SURF-3.1");
    AircraftState state;
    state.airspeed = 150.0;
    ControlCommands commands;
    commands.elevator = 1.0;
    commands.aileron = 1.0;
    commands.rudder = -1.0;

    const auto first = mixer_->mix(commands, state, 0.02);
    EXPECT_NEAR(first.elevator_left, 0.3, 1e-9);
    EXPECT_NEAR(first.elevator_right, 0.3, 1e-9);
    EXPECT_NEAR(first.aileron_left, -0.4, 1e-9);
    EXPECT_NEAR(first.aileron_right, 0.4, 1e-9);
    EXPECT_NEAR(first.rudder_upper, -0.3, 1e-9);
    EXPECT_NEAR(first.elevator_left_rate, 15.0, 1e-9);
    EXPECT_NEAR(first.elevator_right_rate, 15.0, 1e-9);
    EXPECT_NEAR(first.aileron_left_rate, -20.0, 1e-9);
    EXPECT_NEAR(first.aileron_right_rate, 20.0, 1e-9);
    EXPECT_NEAR(first.rudder_rate, -15.0, 1e-9);
    EXPECT_FALSE(mixer_->isSaturated());
    EXPECT_EQ(mixer_->getSaturationStatus().size(), 5u);
    EXPECT_NE(mixer_->getCertificationReport().find("Rate Limit Events: 5\n"), std::string::npos);

    commands.elevator = -1.0;
    commands.aileron = -1.0;
    commands.rudder = 1.0;
    const auto reversed = mixer_->mix(commands, state, 0.01);
    EXPECT_NEAR(reversed.elevator_left, 0.15, 1e-9);
    EXPECT_NEAR(reversed.aileron_left, -0.2, 1e-9);
    EXPECT_NEAR(reversed.rudder_upper, -0.15, 1e-9);
    EXPECT_NEAR(reversed.elevator_left_rate, -15.0, 1e-9);
}

TEST_F(ControlSurfaceDeflectionTest, ProfileRatesSurviveActuatorPositionRounding) {
    RecordProperty("requirements", "FR-FCC-07 PR-FCC-07 IR-FCC-02");
    config_.control_surfaces.elevator.max_rate_deg_per_sec = 12.0;
    config_.control_surfaces.aileron.max_rate_deg_per_sec = 14.0;
    config_.control_surfaces.rudder.max_rate_deg_per_sec = 10.0;
    ASSERT_EQ(mixer_->setAircraftConfiguration(config_), StatusCode::OK);
    auto manager = ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration();
    ASSERT_NE(manager, nullptr);
    ASSERT_EQ(manager->initialize(), StatusCode::OK);

    ControlCommands commands;
    commands.elevator = commands.aileron = 1.0;
    commands.rudder = -1.0;
    const auto first = mixer_->mix(commands, {}, 0.02);
    ASSERT_EQ(manager->sendCommands(first), StatusCode::OK);
    auto accepted = manager->getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    EXPECT_DOUBLE_EQ(accepted->elevator_left, 0.2);
    EXPECT_DOUBLE_EQ(accepted->elevator_right_rate, 12.0);
    EXPECT_DOUBLE_EQ(accepted->aileron_left_rate, -14.0);
    EXPECT_DOUBLE_EQ(accepted->aileron_right_rate, 14.0);
    EXPECT_DOUBLE_EQ(accepted->rudder_rate, -10.0);

    // Consecutive elevator targets of 0.24 and 0.48 round to 0.2 and 0.5.
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    auto second = mixer_->mix(commands, {}, 0.02);
    ASSERT_EQ(manager->sendCommands(second), StatusCode::OK);
    accepted = manager->getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    EXPECT_DOUBLE_EQ(accepted->elevator_left, 0.5);
    EXPECT_LE(std::abs(accepted->elevator_left_rate), 12.0);
    EXPECT_LE(std::abs(accepted->aileron_right_rate), 14.0);
    EXPECT_LE(std::abs(accepted->rudder_rate), 10.0);
    const auto feedback = manager->getFeedback(ControlSurfaceType::ELEVATOR_LEFT);
    ASSERT_TRUE(feedback.position_valid);
    EXPECT_GT(feedback.actual_position, 0.0);
    EXPECT_LE(std::abs(feedback.actual_rate), 12.0 + 1e-9);

    ASSERT_TRUE(second.rate_limits);
    second.rate_limits->rudder = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(manager->sendCommands(second), StatusCode::INVALID_PARAMETER);
    second.rate_limits->rudder = 0.0;
    EXPECT_EQ(manager->sendCommands(second), StatusCode::INVALID_PARAMETER);
    second.rate_limits->rudder = 10.0;
    second.aileron_left_rate = std::numeric_limits<double>::infinity();
    EXPECT_EQ(manager->sendCommands(second), StatusCode::INVALID_PARAMETER);
}

TEST_F(ControlSurfaceDeflectionTest, AdditionResetAndInitializationUseConfiguredNeutral) {
    RecordProperty("requirements", "FR-FCC-07 FCC-SURF-1.1 FCC-SURF-3.1");
    ControlSurfaceConfig surface;
    surface.type = ControlSurfaceType::ELEVATOR_LEFT;
    surface.limits.neutral_position = -2.0;
    surface.limits.max_rate_deg_per_sec = 8.0;
    surface.trim_bias = 4.0;
    ASSERT_EQ(mixer_->removeSurface(surface.type), StatusCode::OK);
    ASSERT_EQ(mixer_->addSurface(surface), StatusCode::OK);

    AircraftState state;
    state.nz = 3.0;
    const auto first = mixer_->mix({}, state, 0.02);
    EXPECT_NEAR(first.elevator_left, -1.84, 1e-9);
    EXPECT_NEAR(first.elevator_left_rate, 8.0, 1e-9);
    const auto settled = settle(*mixer_, {}, state);
    EXPECT_NEAR(settled.elevator_left, 2.4, 1e-9);
    EXPECT_DOUBLE_EQ(settled.elevator_left_rate, 0.0);

    mixer_->reset();
    EXPECT_NEAR(mixer_->mix({}, state, 0.02, false).elevator_left, -1.84, 1e-9);
    ASSERT_EQ(mixer_->setTrim(surface.type, -5.0), StatusCode::OK);
    ASSERT_EQ(mixer_->initialize(), StatusCode::OK);
    const auto restarted = mixer_->mix({}, state, 0.02);
    EXPECT_NEAR(restarted.elevator_left, -2.16, 1e-9);
    EXPECT_NEAR(restarted.elevator_left_rate, -8.0, 1e-9);
}

TEST_F(ControlSurfaceDeflectionTest, EnablingRateLimitsUsesLastCommandAfterSurfaceUpdate) {
    RecordProperty("requirements", "FR-FCC-07 FCC-SURF-3.1");
    AircraftState state;
    state.airspeed = 150.0;
    ControlCommands commands;
    commands.elevator = 0.5;
    ControlSurfaceConfig surface;
    surface.type = ControlSurfaceType::ELEVATOR_LEFT;
    surface.pitch_coefficient = 25.0;
    surface.limits.rate_limiting_enabled = false;
    ASSERT_EQ(mixer_->addSurface(surface), StatusCode::OK);
    const auto first = mixer_->mix(commands, state, 0.02);
    EXPECT_DOUBLE_EQ(first.elevator_left, 12.5);
    EXPECT_NEAR(first.elevator_right, 0.3, 1e-9);

    surface.limits.rate_limiting_enabled = true;
    surface.limits.max_rate_deg_per_sec = 10.0;
    ASSERT_EQ(mixer_->addSurface(surface), StatusCode::OK);
    EXPECT_NEAR(mixer_->mix({}, state, 0.02).elevator_left, 12.3, 1e-9);
    mixer_->reset();
    mixer_->setRateLimitingEnabled(false);
    commands.elevator = -2.0;
    EXPECT_DOUBLE_EQ(mixer_->mix(commands, state, 0.02).elevator_left, -25.0);
    mixer_->setRateLimitingEnabled(true);
    EXPECT_NEAR(mixer_->mix({}, state, 0.02).elevator_left, -24.8, 1e-9);
}

TEST_F(ControlSurfaceDeflectionTest, InvalidSurfaceLimitsCannotReplaceThePositionReference) {
    RecordProperty("requirements", "FR-FCC-07 FCC-SURF-3.1");
    ControlSurfaceConfig surface;
    surface.type = ControlSurfaceType::ELEVATOR_LEFT;
    surface.limits.neutral_position = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(mixer_->addSurface(surface), StatusCode::INVALID_PARAMETER);
    surface.limits.neutral_position = 0.0;
    surface.limits.max_rate_deg_per_sec = -1.0;
    EXPECT_EQ(mixer_->addSurface(surface), StatusCode::INVALID_PARAMETER);
    surface.limits.max_rate_deg_per_sec = 15.0;
    surface.pitch_coefficient = std::numeric_limits<double>::infinity();
    EXPECT_EQ(mixer_->addSurface(surface), StatusCode::INVALID_PARAMETER);
    surface.pitch_coefficient = 25.0;
    surface.use_speed_scheduling = true;
    surface.max_effectiveness_speed = surface.min_effectiveness_speed;
    EXPECT_EQ(mixer_->addSurface(surface), StatusCode::INVALID_PARAMETER);
    surface.use_speed_scheduling = false;
    EXPECT_EQ(mixer_->setTrim(surface.type, std::numeric_limits<double>::quiet_NaN()),
              StatusCode::INVALID_PARAMETER);

    ControlCommands commands;
    commands.elevator = 1.0;
    ASSERT_NEAR(mixer_->mix(commands, {}, 0.02).elevator_left, 0.3, 1e-9);
    surface.limits.max_deflection_up = 0.1;
    EXPECT_EQ(mixer_->addSurface(surface), StatusCode::INVALID_PARAMETER);
    EXPECT_NEAR(mixer_->mix(commands, {}, 0.02).elevator_left, 0.6, 1e-9);
}

TEST_F(ControlSurfaceDeflectionTest, RateUsesBoundedElapsedTimeFromTheLatestFrame) {
    RecordProperty("requirements", "FR-FCC-07 FCC-SURF-3.1");
    ControlCommands commands;
    commands.elevator = 1.0;
    const auto first = mixer_->mix(commands, {}, 0.0005);
    EXPECT_NEAR(first.elevator_left, 0.0075, 1e-9);
    auto prior = mixer_->mix(commands, {}, 1.0);
    EXPECT_NEAR(prior.elevator_left - first.elevator_left, 1.5, 1e-9);
    for (double dt : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::infinity()}) {
        const auto current = mixer_->mix(commands, {}, dt);
        const auto elapsed = std::chrono::duration<double>(current.timestamp - prior.timestamp);
        const double expected_step = 15.0 * std::clamp(elapsed.count(), 0.001, 0.1);
        EXPECT_NEAR(current.elevator_left - prior.elevator_left, expected_step, 1e-9);
        EXPECT_NEAR(current.elevator_left_rate, 15.0, 1e-9);
        prior = current;
    }
}

/**
 * @brief Test: Verify rate limiting enforcement
 * Requirement: FCC-SURF-2.2, FCC-SURF-3.1
 */
TEST_F(ControlSurfaceDeflectionTest, RateLimitingEnforcement) {
    AircraftState state;
    state.airspeed = 150.0;

    // Start at neutral
    ControlCommands commands;
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    ControlSurfaceDeflections deflections1 = mixer_->mix(commands, state, 0.02);

    // Command large step change
    commands.elevator = 1.0;  // Full pitch up

    // With dt = 0.02s and max rate = 15 deg/s, max change = 0.3 degrees
    ControlSurfaceDeflections deflections2 = mixer_->mix(commands, state, 0.02);

    // Change should be rate-limited
    double change = deflections2.elevator_left - deflections1.elevator_left;
    EXPECT_LT(std::abs(change), 0.5);  // Should be limited by rate
}

/**
 * @brief Test: Verify position limits enforcement
 * Requirement: FCC-SURF-2.3, FCC-SURF-3.2
 */
TEST_F(ControlSurfaceDeflectionTest, PositionLimitsEnforcement) {
    ControlCommands commands;
    AircraftState state;
    state.airspeed = 150.0;

    // Command beyond physical limits
    commands.elevator = 2.0;  // 200% command (beyond normalized range)
    commands.aileron = -2.0;
    commands.rudder = 1.5;

    const auto deflections = settle(*mixer_, commands, state);

    // Verify deflections are within physical limits
    // Elevator limits: ±25 degrees
    EXPECT_LE(deflections.elevator_left, 25.0);
    EXPECT_GE(deflections.elevator_left, -25.0);
    EXPECT_LE(deflections.elevator_right, 25.0);
    EXPECT_GE(deflections.elevator_right, -25.0);

    // Aileron limits: ±20 degrees
    EXPECT_LE(deflections.aileron_left, 20.0);
    EXPECT_GE(deflections.aileron_left, -20.0);
    EXPECT_LE(deflections.aileron_right, 20.0);
    EXPECT_GE(deflections.aileron_right, -20.0);

    // Rudder limits: ±25 degrees
    EXPECT_LE(deflections.rudder_upper, 25.0);
    EXPECT_GE(deflections.rudder_upper, -25.0);

    // Saturation flags should be set
    EXPECT_TRUE(deflections.elevator_saturated || deflections.aileron_saturated);
}

/**
 * @brief Test: Verify gain scheduling with airspeed
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, GainSchedulingWithAirspeed) {
    ControlCommands commands;
    commands.elevator = 0.5;
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    // Low airspeed
    AircraftState low_speed_state;
    low_speed_state.airspeed = 60.0;

    const auto low_speed_deflections = settle(*mixer_, commands, low_speed_state);

    // High airspeed
    AircraftState high_speed_state;
    high_speed_state.airspeed = 250.0;

    const auto high_speed_deflections = settle(*mixer_, commands, high_speed_state);

    EXPECT_NEAR(high_speed_deflections.elevator_left, 12.5, 1e-9);
    EXPECT_NEAR(low_speed_deflections.elevator_left, 10.25, 1e-9);
}

/**
 * @brief Test: Verify trim bias application
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, TrimBiasApplication) {
    // Set trim bias on elevator
    StatusCode status = mixer_->setTrim(ControlSurfaceType::ELEVATOR_LEFT, 2.0);
    ASSERT_EQ(status, StatusCode::OK);

    status = mixer_->setTrim(ControlSurfaceType::ELEVATOR_RIGHT, 2.0);
    ASSERT_EQ(status, StatusCode::OK);

    ControlCommands commands;
    commands.elevator = 0.0;  // Neutral command
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // With 2 degree trim, neutral command should result in ~2 degree deflection
    EXPECT_NEAR(deflections.elevator_left, 2.0, 0.5);
    EXPECT_NEAR(deflections.elevator_right, 2.0, 0.5);
}

/**
 * @brief Test: Verify combined pitch, roll, and yaw commands
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, CombinedAxisCommands) {
    ControlCommands commands;
    commands.elevator = 0.3;  // 30% pitch up
    commands.aileron = 0.4;   // 40% right roll
    commands.rudder = 0.2;    // 20% right yaw

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // All surfaces should have non-zero deflections
    EXPECT_NE(deflections.elevator_left, 0.0);
    EXPECT_NE(deflections.elevator_right, 0.0);
    EXPECT_NE(deflections.aileron_left, 0.0);
    EXPECT_NE(deflections.aileron_right, 0.0);
    EXPECT_NE(deflections.rudder_upper, 0.0);

    // Elevators should move together
    EXPECT_NEAR(deflections.elevator_left, deflections.elevator_right, 0.1);

    // Ailerons should move oppositely
    EXPECT_GT(std::abs(deflections.aileron_left + deflections.aileron_right), 0.0);
}

/**
 * @brief Test: Verify saturation detection
 * Requirement: FCC-SURF-3.2
 */
TEST_F(ControlSurfaceDeflectionTest, SaturationDetection) {
    ControlCommands commands;
    commands.elevator = 5.0;  // Extremely large command
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;

    const auto deflections = settle(*mixer_, commands, state);

    // Check if saturation is detected
    EXPECT_TRUE(mixer_->isSaturated());
    EXPECT_TRUE(deflections.elevator_saturated);

    // Get detailed saturation status
    auto saturation_status = mixer_->getSaturationStatus();
    EXPECT_TRUE(saturation_status[ControlSurfaceType::ELEVATOR_LEFT] ||
                saturation_status[ControlSurfaceType::ELEVATOR_RIGHT]);
}

/**
 * @brief Test: Verify mixer reset functionality
 * Requirement: FCC-SURF-1.1
 */
TEST_F(ControlSurfaceDeflectionTest, MixerReset) {
    // Command some deflections
    ControlCommands commands;
    commands.elevator = 0.5;
    commands.aileron = 0.5;
    commands.rudder = 0.5;

    AircraftState state;
    state.airspeed = 150.0;

    mixer_->mix(commands, state, 0.02);

    // Reset mixer
    mixer_->reset();

    // After reset, neutral commands should give neutral deflections
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    ControlSurfaceDeflections deflections = mixer_->mix(commands, state, 0.02);

    EXPECT_NEAR(deflections.elevator_left, 0.0, 0.1);
    EXPECT_NEAR(deflections.elevator_right, 0.0, 0.1);
    EXPECT_NEAR(deflections.aileron_left, 0.0, 0.1);
    EXPECT_NEAR(deflections.aileron_right, 0.0, 0.1);
    EXPECT_NEAR(deflections.rudder_upper, 0.0, 0.1);

    EXPECT_FALSE(mixer_->isSaturated());
}

/**
 * @brief Test: Verify elevon mixing for flying wing configuration
 * Requirement: FCC-SURF-2.1
 */
TEST_F(ControlSurfaceDeflectionTest, ElevonMixing) {
    // Create flying wing mixer
    auto flying_wing_mixer = ControlSurfaceMixerFactory::createFlyingWingConfiguration(config_);

    ControlCommands commands;
    commands.elevator = 0.5;  // Pitch up
    commands.aileron = 0.3;   // Right roll
    commands.rudder = 0.0;

    AircraftState state;
    state.airspeed = 150.0;

    const auto first = flying_wing_mixer->mix(commands, state, 0.02);
    EXPECT_NEAR(first.elevon_left, 0.4, 1e-9);
    EXPECT_NEAR(first.elevon_right, 0.4, 1e-9);
    const auto deflections = settle(*flying_wing_mixer, commands, state);

    // Both elevons should deflect, but differently due to mixing
    EXPECT_NE(deflections.elevon_left, 0.0);
    EXPECT_NE(deflections.elevon_right, 0.0);

    // For pitch up + right roll:
    // Left elevon should be more positive (up)
    // Right elevon should be less positive or negative
    EXPECT_GT(deflections.elevon_left, deflections.elevon_right);
}

/**
 * @brief Test: Verify rate limiting compliance with DO-178C specs
 * Requirement: FCC-SURF-1.2
 */
TEST_F(ControlSurfaceDeflectionTest, RateLimitingCompliance) {
    AircraftState state;
    state.airspeed = 150.0;

    // Start at neutral
    ControlCommands commands;
    commands.elevator = 0.0;
    mixer_->mix(commands, state, 0.02);

    // Command full deflection
    commands.elevator = 1.0;

    // Measure time to reach target
    double dt = 0.02;  // 50 Hz update rate
    int iterations = 0;
    const int max_iterations = 500;

    ControlSurfaceDeflections deflections;
    while (iterations < max_iterations) {
        deflections = mixer_->mix(commands, state, dt);

        // Check if we've reached target (with saturation)
        if (deflections.elevator_saturated || std::abs(deflections.elevator_left - 25.0) < 0.5) {
            break;
        }

        iterations++;
    }

    // Verify rate limiting was active
    // With max rate of 15 deg/s, it should take ~1.67 seconds to reach 25 degrees
    double expected_time = 25.0 / 15.0;  // seconds
    double actual_time = iterations * dt;

    // Allow some tolerance
    EXPECT_NEAR(actual_time, expected_time, 0.5);
}

/**
 * @brief Test: Verify certification report generation
 * Requirement: FCC-SURF-3.1
 */
TEST_F(ControlSurfaceDeflectionTest, CertificationReportGeneration) {
    // Generate some activity
    ControlCommands commands;
    commands.elevator = 0.5;
    commands.aileron = 0.5;
    commands.rudder = 0.5;

    AircraftState state;
    state.airspeed = 150.0;

    for (int i = 0; i < 10; i++) {
        mixer_->mix(commands, state, 0.02);
    }

    // Get certification report
    std::string report = mixer_->getCertificationReport();

    // Verify report contains key information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Certification Report"), std::string::npos);
    EXPECT_NE(report.find("Total Mix Calls"), std::string::npos);
    EXPECT_NE(report.find("Configured Surfaces"), std::string::npos);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
