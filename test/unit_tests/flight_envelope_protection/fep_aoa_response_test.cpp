#include <gtest/gtest.h>

#include "fep_aoa_response_model.h"
#include "flight_envelope_protection.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace ap {
namespace {

AircraftState makeState(double aoa, double aoa_rate = 0.0) {
    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = aoa;
    state.aoa_rate_deg_per_sec = aoa_rate;
    return state;
}

TEST(FEPAoAResponseModelTest, IntegratesMeasuredAngleRateOverThePredictionHorizon) {
    AircraftConfiguration config;
    config.aoa_response.pitch_inertia_kg_m2 = 1.0e100;
    config.aoa_response.pitch_damping_per_sec = 0.0;
    config.aoa_response.lift_curve_slope_per_rad = 0.0;
    config.aoa_response.response_delay_sec = 0.0;
    config.aoa_response.prediction_horizon_sec = 0.75;
    FEPAoAResponseModel model(config);

    const auto prediction = model.predict(makeState(5.0, 2.0), 20.0, 0.0);
    ASSERT_TRUE(prediction.valid);
    EXPECT_NEAR(prediction.predicted_aoa_deg, 6.5, 1.0e-8);
    EXPECT_DOUBLE_EQ(prediction.minimum_elevator, -1.0);
}

TEST(FEPAoAResponseModelTest, ElevatorAndAirspeedAffectPredictedResponse) {
    AircraftConfiguration config;
    FEPAoAResponseModel model(config);
    AircraftState slow = makeState(5.0);
    slow.airspeed = 120.0;
    AircraftState fast = slow;
    fast.airspeed = 300.0;

    const auto slow_up = model.predict(slow, 30.0, -1.0);
    const auto fast_up = model.predict(fast, 30.0, -1.0);
    const auto fast_down = model.predict(fast, 30.0, 1.0);
    ASSERT_TRUE(slow_up.valid);
    ASSERT_TRUE(fast_up.valid);
    ASSERT_TRUE(fast_down.valid);
    EXPECT_GT(slow_up.predicted_aoa_deg, slow.angle_of_attack);
    EXPECT_GT(fast_up.predicted_aoa_deg, slow_up.predicted_aoa_deg);
    EXPECT_LT(fast_down.predicted_aoa_deg, fast_up.predicted_aoa_deg);
}

TEST(FEPAoAResponseModelTest, AltitudeAndAircraftMassAffectAngleDamping) {
    AircraftConfiguration config;
    config.aoa_response.pitch_inertia_kg_m2 = 1.0e100;
    config.aoa_response.pitch_moment_aoa_per_rad = 0.0;
    config.aoa_response.pitch_damping_per_sec = 0.0;
    config.aoa_response.response_delay_sec = 0.0;
    FEPAoAResponseModel model(config);
    AircraftState sea_level = makeState(5.0, 2.0);
    sea_level.altitude = 0.0;
    AircraftState high_altitude = sea_level;
    high_altitude.altitude = 35000.0;
    AircraftState heavy = sea_level;
    heavy.weight_kg = config.mass_kg * 1.5;

    const auto sea_response = model.predict(sea_level, 30.0, 0.0);
    const auto high_response = model.predict(high_altitude, 30.0, 0.0);
    const auto heavy_response = model.predict(heavy, 30.0, 0.0);
    ASSERT_TRUE(sea_response.valid);
    ASSERT_TRUE(high_response.valid);
    ASSERT_TRUE(heavy_response.valid);
    EXPECT_GT(high_response.predicted_aoa_deg, sea_response.predicted_aoa_deg);
    EXPECT_GT(heavy_response.predicted_aoa_deg, sea_response.predicted_aoa_deg);
}

TEST(FEPAoAResponseModelTest, ConstantPitchingMomentMatchesAngularMotion) {
    AircraftConfiguration config;
    config.aoa_response.pitch_inertia_kg_m2 = 10000000.0;
    config.aoa_response.pitch_moment_aoa_per_rad = 0.0;
    config.aoa_response.pitch_damping_per_sec = 0.0;
    config.aoa_response.lift_curve_slope_per_rad = 0.0;
    config.aoa_response.response_delay_sec = 0.0;
    FEPAoAResponseModel model(config);
    const AircraftState state = makeState(5.0);
    const auto prediction = model.predict(state, 30.0, -1.0);
    ASSERT_TRUE(prediction.valid);

    const double velocity = state.airspeed * 0.5144444444444445;
    const double pressure = 0.5 * 1.225 * velocity * velocity;
    const double pitch_acceleration = pressure * config.wing_area_m2 *
        config.mean_aerodynamic_chord_m *
        (-config.aoa_response.pitch_moment_elevator) /
        config.aoa_response.pitch_inertia_kg_m2 * 57.29577951308232;
    const double expected_aoa = state.angle_of_attack + 0.5 * pitch_acceleration;
    EXPECT_NEAR(prediction.predicted_aoa_deg, expected_aoa, 0.02);
}

TEST(FEPAoAResponseModelTest, CommandFloorKeepsAFeasiblePredictionBelowTarget) {
    AircraftConfiguration config;
    config.aoa_response.pitch_inertia_kg_m2 = 10000000.0;
    config.aoa_response.pitch_moment_aoa_per_rad = 0.0;
    config.aoa_response.pitch_damping_per_sec = 0.0;
    config.aoa_response.lift_curve_slope_per_rad = 0.0;
    config.aoa_response.response_delay_sec = 0.0;
    FEPAoAResponseModel model(config);
    const AircraftState state = makeState(5.0);
    const double target = 5.2;
    const auto initial = model.predict(state, target, -1.0);
    ASSERT_TRUE(initial.valid);
    ASSERT_GT(initial.minimum_elevator, -1.0);
    ASSERT_LT(initial.minimum_elevator, 1.0);
    const auto limited = model.predict(state, target, initial.minimum_elevator);
    ASSERT_TRUE(limited.valid);
    EXPECT_LE(limited.predicted_aoa_deg, target + 1.0e-9);
    EXPECT_NEAR(limited.predicted_aoa_deg, target, 1.0e-9);
}

TEST(FEPAoAResponseModelTest, RisingAngleRequiresMoreProtectionThanRecoveringAngle) {
    AircraftConfiguration config;
    FEPAoAResponseModel model(config);
    const auto rising = model.predict(makeState(13.0, 5.0), 14.5, -1.0);
    const auto recovering = model.predict(makeState(13.0, -5.0), 14.5, -1.0);
    ASSERT_TRUE(rising.valid);
    ASSERT_TRUE(recovering.valid);
    EXPECT_GT(rising.minimum_elevator, recovering.minimum_elevator);
    EXPECT_LE(rising.minimum_elevator, 1.0);
    EXPECT_GE(recovering.minimum_elevator, -1.0);
}

TEST(FEPAoAResponseModelTest, InvalidInputsCannotProduceAPrediction) {
    AircraftConfiguration config;
    FEPAoAResponseModel model(config);
    AircraftState state = makeState(10.0);
    state.aoa_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    state = makeState(10.0);
    state.sensor_status.any_airspeed_valid = false;
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    state = makeState(10.0);
    state.sensor_status.all_aoa_invalid = true;
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    state = makeState(10.0);
    state.airspeed = 0.0;
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    state = makeState(10.0);
    state.altitude = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    state = makeState(10.0);
    state.weight_kg = -1.0;
    EXPECT_FALSE(model.predict(state, 14.5, 0.0).valid);
    EXPECT_FALSE(model.predict(makeState(10.0), 14.5,
        std::numeric_limits<double>::infinity()).valid);
}

TEST(FEPAoAResponseModelTest, InvalidModelConfigurationIsRejected) {
    AircraftConfiguration config;
    config.aoa_response.pitch_moment_elevator = 0.05;
    EXPECT_FALSE(FEPAoAResponseModel(config).isConfigurationValid());
    StandardFEP fep(config);
    EXPECT_EQ(fep.initialize(), StatusCode::INVALID_CONFIGURATION);

    config.aoa_response.pitch_moment_elevator = -0.05;
    config.aoa_response.response_delay_sec = config.aoa_response.prediction_horizon_sec;
    EXPECT_FALSE(FEPAoAResponseModel(config).isConfigurationValid());
    config.aoa_response.response_delay_sec = 0.06;
    config.mass_kg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(FEPAoAResponseModel(config).isConfigurationValid());

    config.mass_kg = 50000.0;
    config.envelope_limits.aoa_control_accuracy_deg = 0.51;
    EXPECT_FALSE(FEPAoAResponseModel(config).isConfigurationValid());
}

class FEPAoAResponseIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.envelope_limits.max_aoa_deg = {12.0, 15.0};
        fep_ = std::make_unique<StandardFEP>(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        fep_->setDynamicMarginsEnabled(false);
        fep_->setLimit(LimitType::MIN_SPEED, 50.0, 40.0);
        fep_->setLimit(LimitType::MAX_SPEED, 400.0, 420.0);
        fep_->setLimit(LimitType::MAX_AOA, 12.0, 15.0);
        fep_->setLimit(LimitType::MIN_AOA, -40.0, -45.0);
        fep_->setLimit(LimitType::MAX_BANK_ANGLE, 80.0, 90.0);
        fep_->setLimit(LimitType::MAX_PITCH_UP, 80.0, 90.0);
        fep_->setLimit(LimitType::MAX_PITCH_DOWN, -80.0, -90.0);
        fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 10.0, 20.0);
        fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -10.0, -20.0);
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardFEP> fep_;
};

TEST_F(FEPAoAResponseIntegrationTest, RapidRiseOverridesNeutralCommandBeforeTheLimit) {
    const AircraftState state = makeState(13.0, 5.0);
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    ControlCommands commands;
    commands.valid = true;
    const auto output = fep_->protectCommands(commands);
    EXPECT_GT(output.elevator, 0.0);
    EXPECT_LE(output.elevator, 1.0);
}

TEST_F(FEPAoAResponseIntegrationTest, UnavailableRateUsesConservativeAngleLimit) {
    AircraftState state = makeState(14.0);
    state.aoa_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    ControlCommands commands;
    commands.elevator = -0.5;
    commands.valid = true;
    const auto output = fep_->protectCommands(commands);
    EXPECT_GE(output.elevator, 0.0);
    EXPECT_LE(output.elevator, 1.0);
}

TEST_F(FEPAoAResponseIntegrationTest, ExceedanceOverridesConflictingPitchProtection) {
    AircraftState state = makeState(16.0);
    state.attitude.pitch = -90.0;
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    ControlCommands commands;
    commands.elevator = -1.0;
    commands.valid = true;
    const auto output = fep_->protectCommands(commands);
    EXPECT_GE(output.elevator, 0.3);
    EXPECT_LE(output.elevator, 1.0);
}

TEST_F(FEPAoAResponseIntegrationTest, SafeAngleDoesNotChangePitchCommand) {
    ASSERT_EQ(fep_->update(makeState(5.0)), StatusCode::OK);
    ControlCommands commands;
    commands.elevator = -0.4;
    commands.valid = true;
    EXPECT_DOUBLE_EQ(fep_->protectCommands(commands).elevator, commands.elevator);
}

TEST_F(FEPAoAResponseIntegrationTest, ClosedLoopResponseReducesTheAngleExcursion) {
    AircraftConfiguration config = config_;
    config.aoa_response.pitch_moment_elevator = -0.5;
    StandardFEP fep(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    fep.setDynamicMarginsEnabled(false);
    fep.setLimit(LimitType::MIN_SPEED, 50.0, 40.0);
    fep.setLimit(LimitType::MAX_SPEED, 400.0, 420.0);
    fep.setLimit(LimitType::MAX_AOA, 12.0, 15.0);
    fep.setLimit(LimitType::MIN_AOA, -40.0, -45.0);
    fep.setLimit(LimitType::MAX_BANK_ANGLE, 80.0, 90.0);
    fep.setLimit(LimitType::MAX_PITCH_UP, 80.0, 90.0);
    fep.setLimit(LimitType::MAX_PITCH_DOWN, -80.0, -90.0);
    fep.setLimit(LimitType::MAX_LOAD_FACTOR, 10.0, 20.0);
    fep.setLimit(LimitType::MIN_LOAD_FACTOR, -10.0, -20.0);

    struct Plant {
        double alpha = 14.0;
        double pitch = 14.0;
        double pitch_rate = 6.0;
        double peak = 14.0;
    } protected_plant, unprotected_plant;

    constexpr double dt = 0.02;
    constexpr double gravity = 9.80665;
    constexpr double radians = 0.017453292519943295;
    constexpr double degrees = 57.29577951308232;
    const double velocity = 250.0 * 0.5144444444444445;
    const double pressure = 0.5 * 1.225 * velocity * velocity;
    const double inertia = config.mass_kg *
        std::pow(config.mean_aerodynamic_chord_m * 5.0, 2.0) / 3.0;
    const double lift_at_start = config.mass_kg * gravity;
    const auto angleRate = [&](const Plant& plant) {
        const double lift = lift_at_start + pressure * config.wing_area_m2 *
            config.aoa_response.lift_curve_slope_per_rad * (plant.alpha - 14.0) * radians;
        const double flight_path = (plant.pitch - plant.alpha) * radians;
        return plant.pitch_rate -
            (lift / config.mass_kg - gravity * std::cos(flight_path)) / velocity * degrees;
    };
    const auto step = [&](Plant& plant, double elevator) {
        const double alpha_rate = angleRate(plant);
        const double moment_coefficient = config.aoa_response.pitch_moment_aoa_per_rad *
            (plant.alpha - config.aoa_response.trim_aoa_deg) * radians +
            config.aoa_response.pitch_moment_elevator * elevator;
        const double pitch_acceleration = pressure * config.wing_area_m2 *
            config.mean_aerodynamic_chord_m * moment_coefficient / inertia * degrees -
            config.aoa_response.pitch_damping_per_sec * plant.pitch_rate;
        plant.alpha += alpha_rate * dt;
        plant.pitch += plant.pitch_rate * dt;
        plant.pitch_rate += pitch_acceleration * dt;
        plant.peak = std::max(plant.peak, plant.alpha);
    };

    ControlCommands request;
    request.elevator = -1.0;
    request.valid = true;
    double first_command = 0.0;
    for (int cycle = 0; cycle < 150; ++cycle) {
        AircraftState state = makeState(protected_plant.alpha, angleRate(protected_plant));
        state.attitude.pitch = protected_plant.pitch;
        state.pitch_rate = protected_plant.pitch_rate;
        ASSERT_EQ(fep.update(state), StatusCode::OK);
        const ControlCommands output = fep.protectCommands(request);
        if (cycle == 0) {
            first_command = output.elevator;
        }
        ASSERT_GE(output.elevator, -1.0);
        ASSERT_LE(output.elevator, 1.0);
        step(protected_plant, output.elevator);
        step(unprotected_plant, request.elevator);
    }

    EXPECT_GT(first_command, 0.0);
    EXPECT_LE(protected_plant.peak, 15.5);
    EXPECT_LT(protected_plant.peak + 0.1, unprotected_plant.peak);
    EXPECT_LT(protected_plant.alpha, protected_plant.peak);
}

} // namespace
} // namespace ap
