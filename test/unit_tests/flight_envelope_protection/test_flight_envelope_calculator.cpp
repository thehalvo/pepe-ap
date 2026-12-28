#include <gtest/gtest.h>
#include "flight_envelope_calculator.h"
#include "aircraft_configuration.h"
#include "stall_configuration_schedule.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

using namespace ap;

class FlightEnvelopeCalculatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a test aircraft configuration
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        config_.mass_kg = 65000.0;  // 65 tonnes
        config_.wing_area_m2 = 125.0;
        config_.stall_params.base_stall_aoa_deg = 14.5;
        
        // Create calculator
        calculator_ = std::make_unique<FlightEnvelopeCalculator>(config_);
        calculator_->initialize();
        
        // Set up a typical aircraft state
        state_.airspeed = 250.0;  // 250 knots
        state_.altitude = 10000.0;  // 10,000 ft
        state_.angle_of_attack = 5.0;  // 5 degrees
        state_.attitude.roll = 0.0;
        state_.weight_kg = 65000.0;
        state_.center_of_gravity_pct = 25.0;  // 25% MAC
        state_.flap_position_deg = 0.0;  // Clean
        state_.mach_number = 0.4;  // Typical for 250 kts at 10,000 ft
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeCalculator> calculator_;
    AircraftState state_;
};

TEST_F(FlightEnvelopeCalculatorTest, InitializeSucceeds) {
    auto calc = FlightEnvelopeCalculator(config_);
    EXPECT_EQ(StatusCode::SUCCESS, calc.initialize());
}

TEST_F(FlightEnvelopeCalculatorTest, AircraftConfigurationContainsTypicalEnvelopeDefaults) {
    const auto& envelope = config_.flight_envelope_params;
    EXPECT_DOUBLE_EQ(0.82, envelope.mmo);
    EXPECT_DOUBLE_EQ(28000.0, envelope.mach_crossover_altitude_ft);
    EXPECT_DOUBLE_EQ(280.0, envelope.vle);
    EXPECT_DOUBLE_EQ(250.0, envelope.vlo_extend);
    EXPECT_DOUBLE_EQ(235.0, envelope.vlo_retract);
    ASSERT_EQ(8U, envelope.flap_configurations.size());
    EXPECT_DOUBLE_EQ(350.0, envelope.flap_configurations.front().max_speed_knots);
    EXPECT_DOUBLE_EQ(190.0, envelope.flap_configurations[6].max_speed_knots);
    EXPECT_DOUBLE_EQ(175.0, envelope.flap_configurations.back().max_speed_knots);
    EXPECT_TRUE(validateFlightEnvelopeParameters(envelope));
}

TEST_F(FlightEnvelopeCalculatorTest, BasicLimitCalculation) {
    auto limits = calculator_->calculateLimits(state_);
    
    // Check that limits are reasonable
    EXPECT_GT(limits.min_speed, 100.0);
    EXPECT_LT(limits.min_speed, 200.0);
    EXPECT_GT(limits.max_speed, 300.0);
    EXPECT_LT(limits.max_speed, 400.0);
    
    // Min speed should be less than max speed
    EXPECT_LT(limits.min_speed, limits.max_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, VmoMmoCalculation) {
    // Test VMO limiting at low altitude
    Knots vmo_limit_low = calculator_->calculateVmoMmoLimit(10000.0, 0.4);
    EXPECT_EQ(350.0, vmo_limit_low);  // Should be VMO limited
    
    // Test MMO limiting at high altitude
    Knots vmo_limit_high = calculator_->calculateVmoMmoLimit(35000.0, 0.82);
    EXPECT_LT(vmo_limit_high, 350.0);  // Should be MMO limited
}

TEST_F(FlightEnvelopeCalculatorTest, StallSpeedCalculation) {
    // Clean configuration stall speed
    Knots vs_clean = calculator_->calculateStallSpeed(65000.0, 0.0, 0.0, 25.0);
    EXPECT_GT(vs_clean, 100.0);
    EXPECT_LT(vs_clean, 150.0);
    
    // Flaps extended should reduce stall speed
    Knots vs_flaps = calculator_->calculateStallSpeed(65000.0, 30.0, 0.0, 25.0);
    EXPECT_LT(vs_flaps, vs_clean);
    
    // Bank angle should increase stall speed
    Knots vs_bank = calculator_->calculateStallSpeed(65000.0, 0.0, 30.0, 25.0);
    EXPECT_GT(vs_bank, vs_clean);
    
    // Lower weight should reduce stall speed
    Knots vs_light = calculator_->calculateStallSpeed(50000.0, 0.0, 0.0, 25.0);
    EXPECT_LT(vs_light, vs_clean);
}

TEST_F(FlightEnvelopeCalculatorTest, FlapConfigurationLimits) {
    // Test flap speed limits
    state_.flap_position_deg = 0.0;
    auto limits_clean = calculator_->calculateLimits(state_);
    
    state_.flap_position_deg = 15.0;
    auto limits_flaps15 = calculator_->calculateLimits(state_);
    
    state_.flap_position_deg = 30.0;
    auto limits_flaps30 = calculator_->calculateLimits(state_);
    
    // VFE should decrease with increasing flap extension
    EXPECT_GT(limits_clean.vfe, limits_flaps15.vfe);
    EXPECT_GT(limits_flaps15.vfe, limits_flaps30.vfe);
    
    // Max speed should be limited by flap configuration
    EXPECT_LE(limits_flaps30.max_speed, limits_flaps30.vfe);
}

TEST_F(FlightEnvelopeCalculatorTest, LoadFactorLimits) {
    // Test at various speeds
    auto g_limits_slow = calculator_->calculateLoadFactorLimits(150.0, 65000.0, 10000.0);
    auto g_limits_normal = calculator_->calculateLoadFactorLimits(250.0, 65000.0, 10000.0);
    auto g_limits_fast = calculator_->calculateLoadFactorLimits(350.0, 65000.0, 10000.0);
    
    // At higher speeds, more g is available
    EXPECT_GT(g_limits_fast.second, g_limits_slow.second);
    
    // Check reasonable values
    EXPECT_GT(g_limits_normal.second, 2.0);  // Should handle at least 2g
    EXPECT_LT(g_limits_normal.first, -0.5);  // Some negative g capability
}

TEST_F(FlightEnvelopeCalculatorTest, ManeuveringSpeedCalculation) {
    Knots va = calculator_->calculateManeuveringSpeed(65000.0);
    
    // Va should be between stall speed and cruise speed
    Knots vs = calculator_->calculateStallSpeed(65000.0, 0.0, 0.0, 25.0);
    EXPECT_GT(va, vs);
    EXPECT_LT(va, 300.0);
    
    // Lower weight should reduce Va
    Knots va_light = calculator_->calculateManeuveringSpeed(50000.0);
    EXPECT_LT(va_light, va);
}

TEST_F(FlightEnvelopeCalculatorTest, CenterOfGravityEffects) {
    // Test forward CG
    state_.center_of_gravity_pct = 15.0;  // Forward CG
    auto limits_fwd = calculator_->calculateLimits(state_);
    
    // Test aft CG
    state_.center_of_gravity_pct = 35.0;  // Aft CG
    auto limits_aft = calculator_->calculateLimits(state_);
    
    // The configured operating limit remains the same while physical stall
    // thresholds respond to CG.
    EXPECT_DOUBLE_EQ(10.0, limits_fwd.max_aoa);
    EXPECT_DOUBLE_EQ(10.0, limits_aft.max_aoa);
    EXPECT_LT(limits_aft.stick_shaker_aoa, limits_fwd.stick_shaker_aoa);
    EXPECT_LT(limits_aft.stick_pusher_aoa, limits_fwd.stick_pusher_aoa);

    // Forward CG should reduce pitch up authority
    EXPECT_LT(limits_fwd.max_pitch_up, limits_aft.max_pitch_up);
}

TEST_F(FlightEnvelopeCalculatorTest, GearExtendedLimits) {
    // Test with gear extended
    state_.gear_extended = true;
    auto limits_gear = calculator_->calculateLimits(state_);
    
    // Max speed should be limited by VLE
    EXPECT_LE(limits_gear.max_speed, limits_gear.vle);
    EXPECT_EQ(280.0, limits_gear.vle);  // Check expected VLE value

    state_.gear_extended = false;
    state_.gear_in_transit = true;
    auto limits_transit = calculator_->calculateLimits(state_);
    EXPECT_EQ(235.0, limits_transit.max_speed);
    EXPECT_LT(limits_transit.max_speed, limits_transit.vle);
}

TEST_F(FlightEnvelopeCalculatorTest, ConfiguredEnvelopeParametersSetDynamicLimits) {
    AircraftConfiguration custom_config = config_;
    custom_config.envelope_limits.max_operating_speed = 330.0;
    custom_config.flight_envelope_params.mmo = 0.78;
    custom_config.flight_envelope_params.mach_crossover_altitude_ft = 18000.0;
    custom_config.flight_envelope_params.vle = 270.0;
    custom_config.flight_envelope_params.vlo_extend = 240.0;
    custom_config.flight_envelope_params.vlo_retract = 230.0;
    custom_config.flight_envelope_params.max_bank_angle_with_flaps_deg = 22.0;
    custom_config.flight_envelope_params.flap_configurations = {
        {0.0, 340.0, 200.0, 1.0, 1.0, "CLEAN"},
        {10.0, 250.0, 160.0, 1.3, 1.2, "FLAPS 10"}
    };

    FlightEnvelopeCalculator custom_calculator(custom_config);
    ASSERT_EQ(StatusCode::SUCCESS, custom_calculator.initialize());

    state_.flap_position_deg = 10.0;
    auto limits = custom_calculator.calculateLimits(state_);
    EXPECT_EQ(0.78, limits.mmo);
    EXPECT_EQ(250.0, limits.vfe);
    EXPECT_EQ(22.0, limits.max_bank_angle);

    state_.flap_position_deg = 0.0;
    state_.gear_extended = true;
    limits = custom_calculator.calculateLimits(state_);
    EXPECT_EQ(270.0, limits.vle);
    EXPECT_EQ(270.0, limits.max_speed);

    state_.gear_extended = false;
    state_.gear_in_transit = true;
    limits = custom_calculator.calculateLimits(state_);
    EXPECT_EQ(230.0, limits.max_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, DynamicSpeedLimitsRetainConfiguredHardBounds) {
    AircraftConfiguration bounded_config = config_;
    bounded_config.envelope_limits.min_speed_knots = {190.0, 180.0};
    bounded_config.envelope_limits.max_speed_knots = {195.0, 200.0};

    FlightEnvelopeCalculator bounded_calculator(bounded_config);
    ASSERT_EQ(StatusCode::SUCCESS, bounded_calculator.initialize());

    const auto limits = bounded_calculator.calculateLimits(state_);
    EXPECT_GE(limits.min_speed, 180.0);
    EXPECT_LE(limits.max_speed, 200.0);
}

TEST_F(FlightEnvelopeCalculatorTest, TemperatureAdjustmentsRespectTighterAircraftLimits) {
    RecordProperty("requirements", "DR-FEP-01 SR-FEP-05");
    config_.envelope_limits.max_bank_angle_deg = {12.0, 16.0};
    config_.envelope_limits.max_pitch_up_deg = {9.0, 12.0};
    config_.envelope_limits.max_pitch_down_deg = {6.0, 8.0};
    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);
    state_.flap_position_deg = 0.0;
    state_.temperature_c = 35.0;
    state_.altitude = 4000.0;
    const auto limits = calculator.calculateLimits(state_);
    ASSERT_LT(limits.temperature_adjustment.control_effectiveness_factor, 1.0);
    EXPECT_LE(limits.max_bank_angle, 16.0);
    EXPECT_LE(limits.max_pitch_up, 12.0);
    EXPECT_GE(limits.max_pitch_down, -8.0);
}

TEST_F(FlightEnvelopeCalculatorTest, ConfiguredFlapAndGearScheduleDrivesSharedAoALimits) {
    AircraftConfiguration scheduled_config = config_;
    auto& gear_down_flap_fifteen =
        scheduled_config.stall_params.configuration_schedule[3];
    gear_down_flap_fifteen.stall_aoa_deg = 11.2;
    gear_down_flap_fifteen.stall_speed_factor = 1.2;
    gear_down_flap_fifteen.warning_margin_deg = 2.5;
    gear_down_flap_fifteen.protection_margin_deg = 1.5;

    FlightEnvelopeCalculator scheduled_calculator(scheduled_config);
    ASSERT_EQ(StatusCode::SUCCESS, scheduled_calculator.initialize());

    state_.flap_position_deg = 15.0;
    state_.gear_extended = true;
    state_.normal_acceleration_valid = true;
    state_.nz = 1.0;
    state_.load_factor_g = 1.0;
    const auto limits = scheduled_calculator.calculateLimits(state_);
    const auto scheduled = getStallConfigurationData(
        state_.flap_position_deg,
        state_.gear_extended,
        scheduled_config.stall_params);

    EXPECT_DOUBLE_EQ(11.2, scheduled.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(11.2, limits.critical_stall_aoa);
    EXPECT_DOUBLE_EQ(8.7, limits.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(9.7, limits.stick_pusher_aoa);
    const auto untouched_flap_twenty = getStallConfigurationData(
        20.0, true, scheduled_config.stall_params);
    EXPECT_DOUBLE_EQ(12.0, untouched_flap_twenty.stall_aoa_deg);
    const double flap_lift_stall_speed = scheduled_calculator.calculateStallSpeed(
        state_.weight_kg,
        state_.flap_position_deg,
        state_.attitude.roll,
        state_.center_of_gravity_pct);
    const double clean_physical_stall_speed = scheduled_calculator.calculateStallSpeed(
        state_.weight_kg,
        0.0,
        state_.attitude.roll,
        state_.center_of_gravity_pct);
    const double physical_flap_factor =
        flap_lift_stall_speed / clean_physical_stall_speed;
    const auto temperature_adjustment = scheduled_calculator.calculateTemperatureAdjustment(
        state_.altitude, state_.temperature_c);
    const double temperature_factor = temperature_adjustment.temperature_data_valid
        ? temperature_adjustment.stall_speed_factor
        : 1.0;
    const double calibrated_clean_speed =
        scheduled_config.stall_params.base_stall_speed_kts *
        std::sqrt(state_.weight_kg / scheduled_config.mtow_kg) * temperature_factor;
    const double configured_stall_speed = calibrated_clean_speed *
        std::max(physical_flap_factor, gear_down_flap_fifteen.stall_speed_factor);
    EXPECT_DOUBLE_EQ(configured_stall_speed, limits.vstall_current);
    EXPECT_GE(limits.min_speed, flap_lift_stall_speed * temperature_factor *
                                    FlightEnvelopeCalculator::STALL_MARGIN_FACTOR);
}

TEST_F(FlightEnvelopeCalculatorTest, FlapLiftCoefficientRemainsActiveInCalibratedSpeed) {
    AircraftConfiguration lowLift_config = config_;
    lowLift_config.stall_params.configuration_schedule[2].stall_speed_factor = 0.7;
    lowLift_config.flight_envelope_params.flap_configurations[3].lift_coefficient_mult = 1.1;

    AircraftConfiguration highLift_config = lowLift_config;
    highLift_config.flight_envelope_params.flap_configurations[3].lift_coefficient_mult = 1.8;

    FlightEnvelopeCalculator lowLift_calculator(lowLift_config);
    FlightEnvelopeCalculator highLift_calculator(highLift_config);
    ASSERT_EQ(StatusCode::SUCCESS, lowLift_calculator.initialize());
    ASSERT_EQ(StatusCode::SUCCESS, highLift_calculator.initialize());

    state_.flap_position_deg = 15.0;
    const double lowLift_stall_speed =
        lowLift_calculator.calculateLimits(state_).vstall_current;
    const double highLift_stall_speed =
        highLift_calculator.calculateLimits(state_).vstall_current;

    EXPECT_GT(lowLift_stall_speed, highLift_stall_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, CurrentStallSpeedUsesSignedSharedLoadFactor) {
    state_.altitude = 0.0;
    state_.temperature_c = 15.0;
    state_.weight_kg = config_.mtow_kg;
    state_.normal_acceleration_valid = true;
    state_.nz = 3.0;
    state_.load_factor_g = 3.0;
    const double positive_load_speed = calculator_->calculateLimits(state_).vstall_current;

    state_.nz = -3.0;
    state_.load_factor_g = -3.0;
    const double negative_load_speed = calculator_->calculateLimits(state_).vstall_current;

    EXPECT_GT(positive_load_speed, negative_load_speed);
    EXPECT_NEAR(config_.stall_params.base_stall_speed_kts,
                negative_load_speed, 1.0e-9);

    state_.nz = 1.0;
    state_.load_factor_g = 1.0;
    state_.weight_kg = 0.0;
    state_.weight = 0.0;
    const double unweighted_stall_speed = calculator_->calculateLimits(state_).vstall_current;
    EXPECT_NEAR(config_.stall_params.base_stall_speed_kts,
                unweighted_stall_speed, 1.0e-9);
}

TEST_F(FlightEnvelopeCalculatorTest, MeasuredLoadDoesNotRescalePhysicalOperatingFloor) {
    AircraftConfiguration low_calibration_config = config_;
    low_calibration_config.stall_params.base_stall_speed_kts = 60.0;
    FlightEnvelopeCalculator low_calibration_calculator(low_calibration_config);
    ASSERT_EQ(StatusCode::SUCCESS, low_calibration_calculator.initialize());

    state_.weight_kg = low_calibration_config.mtow_kg;
    state_.nz = 4.0;
    state_.load_factor_g = 4.0;
    const auto limits = low_calibration_calculator.calculateLimits(state_);
    const auto temperature_adjustment = low_calibration_calculator.calculateTemperatureAdjustment(
        state_.altitude, state_.temperature_c);
    const double temperature_factor = temperature_adjustment.temperature_data_valid
        ? temperature_adjustment.stall_speed_factor
        : 1.0;
    const double physical_stall_speed = low_calibration_calculator.calculateStallSpeed(
        state_.weight_kg,
        state_.flap_position_deg,
        state_.attitude.roll,
        state_.center_of_gravity_pct) * temperature_factor;

    EXPECT_GT(limits.vstall_current, 60.0);
    EXPECT_DOUBLE_EQ(std::max(limits.vstall_current, physical_stall_speed) *
                         FlightEnvelopeCalculator::STALL_MARGIN_FACTOR,
                     limits.min_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, InterpolatesConfiguredFlapThresholdsFromCleanBaseline) {
    const StallConfigurationData clean = getStallConfigurationData(
        0.0, false, config_.stall_params);
    const StallConfigurationData intermediate = getStallConfigurationData(
        10.0, false, config_.stall_params);

    EXPECT_DOUBLE_EQ(config_.stall_params.base_stall_aoa_deg, clean.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(13.25, intermediate.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(0.875, intermediate.stall_speed_factor);
}

TEST_F(FlightEnvelopeCalculatorTest, RejectsInvalidConfiguredSafetyThresholds) {
    EnvelopeLimits invalid_envelope = config_.envelope_limits;
    invalid_envelope.max_speed_knots.soft_limit =
        invalid_envelope.max_speed_knots.hard_limit + 1.0;
    EXPECT_FALSE(validateEnvelopeLimits(invalid_envelope));
    invalid_envelope = config_.envelope_limits;
    invalid_envelope.min_speed_knots.soft_limit = invalid_envelope.max_speed_knots.soft_limit;
    EXPECT_FALSE(validateEnvelopeLimits(invalid_envelope));
    invalid_envelope = config_.envelope_limits;
    invalid_envelope.min_aoa_deg.soft_limit = invalid_envelope.max_aoa_deg.soft_limit;
    EXPECT_FALSE(validateEnvelopeLimits(invalid_envelope));
    invalid_envelope = config_.envelope_limits;
    invalid_envelope.min_load_factor_g.soft_limit = 1.0;
    EXPECT_FALSE(validateEnvelopeLimits(invalid_envelope));

    StallProtectionParameters invalid_stall = config_.stall_params;
    invalid_stall.configuration_schedule[4].warning_margin_deg =
        std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(validateStallProtectionParameters(invalid_stall));
}

TEST_F(FlightEnvelopeCalculatorTest, LoadsConfiguredEnvelopeAndStallSchedules) {
    const auto unique_stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
        ("ap_envelope_configuration_" + std::to_string(unique_stamp) + ".json");
    const std::string configuration = R"json({
        "aircraft_type": "CUSTOM",
        "name": "Envelope Test Aircraft",
        "aircraft_id": "ENV_TEST",
        "control_law_params": {
            "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0},
            "roll_attitude": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0},
            "yaw_damper": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0}
        },
        "envelope_limits": {
            "min_speed_knots": {"soft_limit": 125.0, "hard_limit": 115.0},
            "max_speed_knots": {"soft_limit": 300.0, "hard_limit": 320.0},
            "max_aoa_deg": {"soft_limit": 7.0, "hard_limit": 9.0}
        },
        "stall_protection": {
            "base_stall_aoa_deg": 14.2,
            "warning_margin_deg": 3.8,
            "protection_margin_deg": 2.5,
            "configuration_schedule": [
                {"flap_position_deg": 15.0, "gear_extended": true,
                 "stall_aoa_deg": 11.8, "stall_speed_factor": 0.88,
                 "warning_margin_deg": 2.8, "protection_margin_deg": 1.8,
                 "force_gradient_mult": 1.2}
            ]
        }
    })json";

    bool wrote_configuration = false;
    {
        std::ofstream output(path);
        if (output.is_open()) {
            output << configuration;
            wrote_configuration = output.good();
        }
    }
    ASSERT_TRUE(wrote_configuration);

    auto& manager = AircraftConfigurationManager::getInstance();
    ASSERT_TRUE(manager.loadConfiguration(AircraftType::GENERIC_NARROW_BODY));
    const bool loaded = manager.loadConfigurationFromFile(path.string());
    std::filesystem::remove(path);
    ASSERT_TRUE(loaded) << manager.getLastError();

    const auto& loaded_config = manager.getConfiguration();
    EXPECT_DOUBLE_EQ(115.0, loaded_config.envelope_limits.min_speed_knots.hard_limit);
    EXPECT_DOUBLE_EQ(9.0, loaded_config.envelope_limits.max_aoa_deg.hard_limit);
    ASSERT_EQ(1U, loaded_config.stall_params.configuration_schedule.size());
    EXPECT_DOUBLE_EQ(11.8,
                     loaded_config.stall_params.configuration_schedule[0].stall_aoa_deg);

    const auto next_path = std::filesystem::temp_directory_path() /
        ("ap_custom_aircraft_without_schedule_" + std::to_string(unique_stamp) + ".json");
    {
        std::ofstream output(next_path);
        ASSERT_TRUE(output.is_open());
        output << R"json({
            "aircraft_type": "CUSTOM",
            "name": "Second Envelope Test Aircraft",
            "aircraft_id": "ENV_TEST_2",
            "control_law_params": {
                "pitch_attitude": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0},
                "roll_attitude": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0},
                "yaw_damper": {"p_gain": 1.0, "i_gain": 0.0, "d_gain": 0.0}
            },
            "stall_protection": {"base_stall_aoa_deg": 16.0}
        })json";
        ASSERT_TRUE(output.good());
    }
    const bool loaded_without_schedule = manager.loadConfigurationFromFile(next_path.string());
    std::filesystem::remove(next_path);
    ASSERT_TRUE(loaded_without_schedule) << manager.getLastError();
    const auto& next_config = manager.getConfiguration();
    ASSERT_EQ(defaultStallConfigurationSchedule().size(),
              next_config.stall_params.configuration_schedule.size());
    const auto next_row = getStallConfigurationData(15.0, true, next_config.stall_params);
    EXPECT_DOUBLE_EQ(14.2, next_row.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(3.0, next_row.warning_margin_deg);
    EXPECT_DOUBLE_EQ(2.5, next_row.protection_margin_deg);
    ASSERT_TRUE(manager.loadConfiguration(AircraftType::GENERIC_NARROW_BODY));
}

TEST_F(FlightEnvelopeCalculatorTest, RejectsInvalidFlapScheduleWithoutReplacingValidSchedule) {
    const auto original = calculator_->getFlapConfiguration(15.0);
    const std::vector<FlapConfiguration> invalid_schedule = {
        {5.0, 300.0, 190.0, 1.0, 1.0, "FLAPS 5"}
    };

    EXPECT_EQ(StatusCode::INVALID_CONFIGURATION,
              calculator_->setFlapConfigurations(invalid_schedule));
    const auto retained = calculator_->getFlapConfiguration(15.0);
    EXPECT_EQ(original.name, retained.name);
    EXPECT_EQ(original.max_speed_knots, retained.max_speed_knots);
}

TEST_F(FlightEnvelopeCalculatorTest, RejectsInvalidAircraftEnvelopeParameters) {
    FlightEnvelopeParameters invalid = config_.flight_envelope_params;
    invalid.mmo = 0.0;
    std::string error;

    EXPECT_FALSE(validateFlightEnvelopeParameters(invalid, &error));
    EXPECT_FALSE(error.empty());

    invalid = config_.flight_envelope_params;
    invalid.vlo_extend = invalid.vle + 1.0;
    EXPECT_FALSE(validateFlightEnvelopeParameters(invalid));
}

TEST_F(FlightEnvelopeCalculatorTest, DynamicEnvelopeAtVariousAltitudes) {
    // Sea level
    state_.altitude = 0.0;
    state_.mach_number = 0.3;
    auto limits_sl = calculator_->calculateLimits(state_);
    
    // Mid altitude
    state_.altitude = 20000.0;
    state_.mach_number = 0.6;
    auto limits_mid = calculator_->calculateLimits(state_);
    
    // High altitude
    state_.altitude = 35000.0;
    state_.mach_number = 0.78;
    auto limits_high = calculator_->calculateLimits(state_);
    
    // VMO/MMO limit should decrease with altitude above crossover
    EXPECT_LE(limits_high.current_vmo_mmo, limits_sl.current_vmo_mmo);
}

TEST_F(FlightEnvelopeCalculatorTest, CornerSpeedCalculation) {
    Knots corner_speed = calculator_->calculateCornerSpeed(65000.0, 10000.0);
    
    // Corner speed should be reasonable
    EXPECT_GT(corner_speed, 200.0);
    EXPECT_LT(corner_speed, 400.0);
    
    // Should be greater than stall speed
    Knots vs = calculator_->calculateStallSpeed(65000.0, 0.0, 0.0, 25.0);
    EXPECT_GT(corner_speed, vs);
}

TEST_F(FlightEnvelopeCalculatorTest, BankAngleLimitsWithConfiguration) {
    // Clean configuration
    state_.flap_position_deg = 0.0;
    auto limits_clean = calculator_->calculateLimits(state_);
    
    // With flaps
    state_.flap_position_deg = 15.0;
    auto limits_flaps = calculator_->calculateLimits(state_);
    
    // Bank angle limit should be reduced with flaps
    EXPECT_GT(limits_clean.max_bank_angle, limits_flaps.max_bank_angle);
    EXPECT_EQ(25.0, limits_flaps.max_bank_angle);  // Expected reduced limit
}

TEST_F(FlightEnvelopeCalculatorTest, SafetyMargins) {
    auto limits = calculator_->calculateLimits(state_);

    EXPECT_DOUBLE_EQ(10.0, limits.max_aoa);
    EXPECT_DOUBLE_EQ(14.5, config_.stall_params.base_stall_aoa_deg);
    EXPECT_DOUBLE_EQ(11.5, limits.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(12.5, limits.stick_pusher_aoa);
    EXPECT_LT(limits.stick_shaker_aoa, limits.stick_pusher_aoa);
    EXPECT_LT(limits.stick_pusher_aoa, config_.stall_params.base_stall_aoa_deg);
    
    // Check minimum speed has proper margin above stall
    const auto temperature_adjustment = calculator_->calculateTemperatureAdjustment(
        state_.altitude, state_.temperature_c);
    const double temperature_factor = temperature_adjustment.temperature_data_valid
        ? temperature_adjustment.stall_speed_factor
        : 1.0;
    const double physical_stall_speed = calculator_->calculateStallSpeed(
        state_.weight_kg,
        state_.flap_position_deg,
        state_.attitude.roll,
        state_.center_of_gravity_pct) * temperature_factor;
    const double conservative_stall_speed =
        std::max(limits.vstall_current, physical_stall_speed);
    const double margin = limits.min_speed / conservative_stall_speed;
    EXPECT_NEAR(FlightEnvelopeCalculator::STALL_MARGIN_FACTOR, margin, 0.05);
}

TEST_F(FlightEnvelopeCalculatorTest, MoreRestrictivePhysicalStallCapsOperatingAoA) {
    RecordProperty("requirements", "FR-FEP-02 DR-FEP-01");
    AircraftConfiguration restrictive_config = config_;
    restrictive_config.stall_params.base_stall_aoa_deg = 11.5;
    state_.center_of_gravity_pct = 45.0;

    FlightEnvelopeCalculator restrictive_calculator(restrictive_config);
    ASSERT_EQ(StatusCode::SUCCESS, restrictive_calculator.initialize());

    const auto limits = restrictive_calculator.calculateLimits(state_);

    EXPECT_DOUBLE_EQ(9.5, limits.max_aoa);
    EXPECT_DOUBLE_EQ(6.5, limits.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(7.5, limits.stick_pusher_aoa);
}

TEST_F(FlightEnvelopeCalculatorTest, NarrowBodyLandingUsesLowerOfOperatingAndStallAoA) {
    RecordProperty("requirements", "FR-FEP-02 IR-FEP-05 SR-SP-03");
    const auto config = AircraftConfigurationManager::getInstance().getConfiguration();
    FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());

    EXPECT_DOUBLE_EQ(10.0, calculator.calculateLimits(state_).max_aoa);
    state_.gear_extended = true;
    state_.flap_position_deg = 30.0;
    const auto landing = calculator.calculateLimits(state_);
    EXPECT_DOUBLE_EQ(10.0, landing.max_aoa);
    EXPECT_DOUBLE_EQ(11.1, landing.critical_stall_aoa);
    EXPECT_DOUBLE_EQ(7.6, landing.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(8.1, landing.stick_pusher_aoa);

    state_.flap_position_deg = 40.0;
    const auto full_flaps = calculator.calculateLimits(state_);
    EXPECT_DOUBLE_EQ(10.05, full_flaps.critical_stall_aoa);
    EXPECT_DOUBLE_EQ(10.0, full_flaps.max_aoa);
    state_.center_of_gravity_pct = 30.0;
    EXPECT_DOUBLE_EQ(9.55, calculator.calculateLimits(state_).max_aoa);
}

TEST_F(FlightEnvelopeCalculatorTest, ConfigurationDependentStallAoAUsesSharedSchedule) {
    RecordProperty("requirements", "FR-FEP-02 IR-FEP-05 SR-SP-03");
    AircraftConfiguration configuration = config_;
    configuration.stall_params.base_stall_aoa_deg = 16.0;
    configuration.stall_params.warning_margin_deg = 4.0;
    configuration.stall_params.protection_margin_deg = 2.5;
    configuration.envelope_limits.max_aoa_deg.hard_limit = 25.0;
    FlightEnvelopeCalculator calculator(configuration);

    const auto calculate = [&calculator](double flap_position, bool gear_extended, bool gear_down) {
        AircraftState state;
        state.weight_kg = 65000.0;
        state.flap_position_deg = flap_position;
        state.gear_extended = gear_extended;
        state.gear_down = gear_down;
        return calculator.calculateLimits(state);
    };

    const auto clean = calculate(0.0, false, false);
    EXPECT_DOUBLE_EQ(16.0, clean.max_aoa);
    EXPECT_DOUBLE_EQ(12.0, clean.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(13.5, clean.stick_pusher_aoa);

    const auto flaps_15_gear_up = calculate(15.0, false, false);
    EXPECT_DOUBLE_EQ(14.5, flaps_15_gear_up.max_aoa);
    EXPECT_DOUBLE_EQ(10.5, flaps_15_gear_up.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(11.5, flaps_15_gear_up.stick_pusher_aoa);

    const auto flaps_15_gear_down = calculate(15.0, false, true);
    EXPECT_DOUBLE_EQ(14.2, flaps_15_gear_down.max_aoa);
    EXPECT_DOUBLE_EQ(10.2, flaps_15_gear_down.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(11.2, flaps_15_gear_down.stick_pusher_aoa);

    const auto flaps_30_gear_extended = calculate(30.0, true, false);
    EXPECT_DOUBLE_EQ(12.6, flaps_30_gear_extended.max_aoa);
    EXPECT_DOUBLE_EQ(8.1, flaps_30_gear_extended.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(9.1, flaps_30_gear_extended.stick_pusher_aoa);

    const auto flaps_30_gear_down = calculate(30.0, false, true);
    EXPECT_DOUBLE_EQ(flaps_30_gear_extended.max_aoa, flaps_30_gear_down.max_aoa);
    EXPECT_DOUBLE_EQ(flaps_30_gear_extended.stick_shaker_aoa,
                     flaps_30_gear_down.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(flaps_30_gear_extended.stick_pusher_aoa,
                     flaps_30_gear_down.stick_pusher_aoa);

    const auto flaps_27_5_gear_down = calculate(27.5, false, true);
    EXPECT_DOUBLE_EQ(12.8, flaps_27_5_gear_down.max_aoa);
    EXPECT_DOUBLE_EQ(8.05, flaps_27_5_gear_down.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(9.3, flaps_27_5_gear_down.stick_pusher_aoa);

    const auto flaps_30_gear_up = calculate(30.0, false, false);
    EXPECT_DOUBLE_EQ(12.6, flaps_30_gear_up.max_aoa);
    EXPECT_DOUBLE_EQ(8.1, flaps_30_gear_up.stick_shaker_aoa);
    EXPECT_DOUBLE_EQ(9.1, flaps_30_gear_up.stick_pusher_aoa);
}

TEST_F(FlightEnvelopeCalculatorTest, CriticalStallAoAIsSharedAcrossOperatingAndPhysicalLimits) {
    RecordProperty("requirements", "FR-FEP-02 FR-SP-01 SR-SP-03 DR-FEP-01 DR-SP-01");
    AircraftConfiguration configuration = config_;
    configuration.envelope_limits.max_aoa_deg.hard_limit = 25.0;
    FlightEnvelopeCalculator calculator(configuration);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());

    AircraftState state;
    state.flap_position_deg = 15.0;
    state.gear_down = true;
    state.center_of_gravity_pct = 35.0;
    state.mach_number = 0.6;
    state.load_factor_g = 1.44;

    auto limits = calculator.calculateLimits(state);
    EXPECT_NEAR(10.3, limits.critical_stall_aoa, 1.0e-12);
    EXPECT_DOUBLE_EQ(limits.critical_stall_aoa, limits.max_aoa);
    EXPECT_NEAR(7.3, limits.stick_shaker_aoa, 1.0e-12);
    EXPECT_NEAR(7.8, limits.stick_pusher_aoa, 1.0e-12);

    configuration.envelope_limits.max_aoa_deg.hard_limit = 9.5;
    FlightEnvelopeCalculator restricted_calculator(configuration);
    ASSERT_EQ(StatusCode::SUCCESS, restricted_calculator.initialize());
    limits = restricted_calculator.calculateLimits(state);
    EXPECT_NEAR(10.3, limits.critical_stall_aoa, 1.0e-12);
    EXPECT_DOUBLE_EQ(9.5, limits.max_aoa);
}

TEST_F(FlightEnvelopeCalculatorTest, CriticalAoAUsesOneLoadForTheTurn) {
    RecordProperty("requirements", "PR-FEP-02 PR-FEP-05 SR-SP-03");
    AircraftState state;
    const double clean = calculator_->calculateLimits(state).critical_stall_aoa;
    state.attitude.roll = 60.0;
    const double at_two_g = clean - 2.0 * (std::sqrt(2.0) - 1.0);
    EXPECT_NEAR(calculator_->calculateLimits(state).critical_stall_aoa, at_two_g, 1.0e-12);
    state.nz = 2.0;
    state.load_factor_g = 3.0;
    EXPECT_NEAR(calculator_->calculateLimits(state).critical_stall_aoa, at_two_g, 1.0e-12);
    state.nz = 2.25;
    EXPECT_NEAR(calculator_->calculateLimits(state).critical_stall_aoa, clean - 1.0, 1.0e-12);
    state.normal_acceleration_valid = false;
    EXPECT_NEAR(calculator_->calculateLimits(state).critical_stall_aoa, at_two_g, 1.0e-12);
    state.attitude.roll = 90.0;
    EXPECT_TRUE(std::isfinite(calculator_->calculateLimits(state).critical_stall_aoa));
}

TEST_F(FlightEnvelopeCalculatorTest, LimitValidation) {
    // Test with extreme values to trigger validation
    state_.weight_kg = 1000.0;  // Unrealistically light
    auto limits = calculator_->calculateLimits(state_);
    
    // Should still return valid limits (validation should catch this)
    EXPECT_GT(limits.min_speed, 0.0);
    EXPECT_GT(limits.max_speed, limits.min_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, InvalidCalculatedLimitsKeepConfiguredGearSpeedCeiling) {
    state_.weight_kg = 1000.0;
    state_.gear_extended = true;

    const auto limits = calculator_->calculateLimits(state_);

    EXPECT_EQ(config_.envelope_limits.min_speed_knots.hard_limit, limits.min_speed);
    EXPECT_EQ(config_.flight_envelope_params.vle, limits.max_speed);
    EXPECT_LE(limits.max_speed, limits.vle);
}

// Test custom flap configurations
TEST_F(FlightEnvelopeCalculatorTest, CustomFlapConfigurations) {
    std::vector<FlapConfiguration> custom_flaps = {
        {0.0,  340.0, 200.0, 1.0,  1.0,  "UP"},
        {10.0, 250.0, 160.0, 1.3,  1.2,  "10"},
        {20.0, 210.0, 140.0, 1.5,  1.4,  "20"},
        {35.0, 180.0, 130.0, 1.8,  1.7,  "FULL"}
    };
    
    ASSERT_EQ(StatusCode::SUCCESS, calculator_->setFlapConfigurations(custom_flaps));
    
    state_.flap_position_deg = 10.0;
    auto limits = calculator_->calculateLimits(state_);
    
    EXPECT_EQ(250.0, limits.vfe);  // Should match custom configuration
}

// Performance test for timing requirements
TEST_F(FlightEnvelopeCalculatorTest, PerformanceTiming) {
    const int iterations = 1000;
    auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < iterations; ++i) {
        auto limits = calculator_->calculateLimits(state_);
    }

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    double avg_time_ms = duration.count() / 1000.0 / iterations;

    // Should be fast enough for real-time operation
    EXPECT_LT(avg_time_ms, 1.0);  // Less than 1ms per calculation
}

// Temperature effects on envelope limits per FR-FEP-01/FR-FEP-05

TEST_F(FlightEnvelopeCalculatorTest, ISATemperatureCalculation) {
    // Sea level ISA temperature should be 15 C
    double isa_sl = calculator_->calculateTemperatureAdjustment(0.0, 15.0).isa_deviation_c;
    EXPECT_NEAR(0.0, isa_sl, 0.1);

    // 10,000 ft ISA temperature should be approximately 15 - 0.002 * 10000 * 0.3048 = 15 - 6.1 = 8.9 C
    // With temperature at 15 C, deviation should be +6.1 C
    auto adj_10k = calculator_->calculateTemperatureAdjustment(10000.0, 15.0);
    EXPECT_GT(adj_10k.isa_deviation_c, 5.0);

    // At 35,000 ft ISA temperature is approximately -54 C (tropopause region)
    auto adj_35k = calculator_->calculateTemperatureAdjustment(35000.0, -20.0);
    EXPECT_TRUE(adj_35k.temperature_data_valid);
}

TEST_F(FlightEnvelopeCalculatorTest, TemperatureAdjustmentValidation) {
    // Valid temperature range
    auto valid = calculator_->calculateTemperatureAdjustment(10000.0, 25.0);
    EXPECT_TRUE(valid.temperature_data_valid);

    // Invalid temperature (too cold)
    auto too_cold = calculator_->calculateTemperatureAdjustment(10000.0, -150.0);
    EXPECT_FALSE(too_cold.temperature_data_valid);

    // Invalid temperature (too hot)
    auto too_hot = calculator_->calculateTemperatureAdjustment(10000.0, 80.0);
    EXPECT_FALSE(too_hot.temperature_data_valid);
}

TEST_F(FlightEnvelopeCalculatorTest, HotDayStallSpeedIncrease) {
    state_.altitude = 10000.0;
    double weight = 65000.0;
    double cg = 25.0;

    // Calculate ISA temperature at 10,000 ft
    double isa_temp = 15.0 - 0.00198 * 10000.0;  // Approximately 8.9 C

    // Stall speed at ISA
    state_.temperature_c = isa_temp;
    auto limits_isa = calculator_->calculateLimits(state_);

    // Hot day (ISA+20)
    state_.temperature_c = isa_temp + 20.0;
    auto limits_hot = calculator_->calculateLimits(state_);

    // Hot day should have higher stall speed due to lower air density
    EXPECT_GT(limits_hot.vstall_current, limits_isa.vstall_current);

    // Minimum speed should also increase on hot day
    EXPECT_GT(limits_hot.min_speed, limits_isa.min_speed);
}

TEST_F(FlightEnvelopeCalculatorTest, ColdDayStallSpeedDecrease) {
    state_.altitude = 10000.0;

    // Calculate ISA temperature at 10,000 ft
    double isa_temp = 15.0 - 0.00198 * 10000.0;  // Approximately 8.9 C

    // Stall speed at ISA
    state_.temperature_c = isa_temp;
    auto limits_isa = calculator_->calculateLimits(state_);

    // Cold day (ISA-20)
    state_.temperature_c = isa_temp - 20.0;
    auto limits_cold = calculator_->calculateLimits(state_);

    // Cold day should have lower stall speed due to higher air density
    EXPECT_LT(limits_cold.vstall_current, limits_isa.vstall_current);
}

TEST_F(FlightEnvelopeCalculatorTest, ControlEffectivenessHotDay) {
    state_.altitude = 35000.0;

    // Calculate ISA temperature at 35,000 ft (approximately -54 C)
    double isa_temp = -54.0;

    // ISA conditions
    state_.temperature_c = isa_temp;
    auto limits_isa = calculator_->calculateLimits(state_);

    // Hot stratosphere (ISA+10)
    state_.temperature_c = isa_temp + 10.0;
    auto limits_hot = calculator_->calculateLimits(state_);

    // Control effectiveness should decrease in hot/thin air
    EXPECT_LT(limits_hot.temperature_adjustment.control_effectiveness_factor,
              limits_isa.temperature_adjustment.control_effectiveness_factor);

    // Bank angle limit may be reduced due to degraded control effectiveness
    EXPECT_LE(limits_hot.max_bank_angle, limits_isa.max_bank_angle);
}

TEST_F(FlightEnvelopeCalculatorTest, StallSpeedFactorCalculation) {
    // At sea level ISA
    auto adj_isa = calculator_->calculateTemperatureAdjustment(0.0, 15.0);
    EXPECT_NEAR(1.0, adj_isa.stall_speed_factor, 0.01);

    // Hot day at sea level (+25 C deviation)
    auto adj_hot = calculator_->calculateTemperatureAdjustment(0.0, 40.0);
    EXPECT_GT(adj_hot.stall_speed_factor, 1.0);  // Higher stall speed on hot day

    // Cold day at sea level (-20 C deviation)
    auto adj_cold = calculator_->calculateTemperatureAdjustment(0.0, -5.0);
    EXPECT_LT(adj_cold.stall_speed_factor, 1.0);  // Lower stall speed on cold day
}

TEST_F(FlightEnvelopeCalculatorTest, DensityRatioWithTemperature) {
    // At sea level ISA, density ratio should be 1.0
    double rho_isa = calculator_->calculateTemperatureAdjustment(0.0, 15.0).density_ratio_isa;
    double rho_actual = calculator_->calculateTemperatureAdjustment(0.0, 15.0).density_ratio_actual;
    EXPECT_NEAR(1.0, rho_isa, 0.05);
    EXPECT_NEAR(rho_isa, rho_actual, 0.01);

    // Hot day should have lower density
    double rho_hot = calculator_->calculateTemperatureAdjustment(0.0, 40.0).density_ratio_actual;
    EXPECT_LT(rho_hot, rho_actual);

    // Cold day should have higher density
    double rho_cold = calculator_->calculateTemperatureAdjustment(0.0, -10.0).density_ratio_actual;
    EXPECT_GT(rho_cold, rho_actual);
}

TEST_F(FlightEnvelopeCalculatorTest, TemperatureAdjustmentDataPopulated) {
    state_.temperature_c = 25.0;
    state_.altitude = 10000.0;

    auto limits = calculator_->calculateLimits(state_);

    // Temperature adjustment data should be populated
    EXPECT_TRUE(limits.temperature_adjustment.temperature_data_valid);
    EXPECT_NE(0.0, limits.temperature_adjustment.isa_deviation_c);
    EXPECT_GT(limits.temperature_adjustment.density_ratio_actual, 0.0);
    EXPECT_GT(limits.temperature_adjustment.stall_speed_factor, 0.0);
    EXPECT_GT(limits.temperature_adjustment.control_effectiveness_factor, 0.5);
}

TEST_F(FlightEnvelopeCalculatorTest, StallSpeedWithTemperatureMethod) {
    double weight = 65000.0;
    double flap = 0.0;
    double bank = 0.0;
    double cg = 25.0;
    Feet altitude = 10000.0;

    // Get ISA temperature
    double isa_temp = 15.0 - 0.00198 * altitude;

    // ISA stall speed
    Knots vs_isa = calculator_->calculateStallSpeedWithTemperature(
        weight, flap, bank, cg, altitude, isa_temp);

    // Hot day stall speed
    Knots vs_hot = calculator_->calculateStallSpeedWithTemperature(
        weight, flap, bank, cg, altitude, isa_temp + 20.0);

    // Hot day should increase stall speed
    EXPECT_GT(vs_hot, vs_isa);

    // The increase should be proportional to sqrt(T_hot/T_isa)
    double expected_ratio = std::sqrt((isa_temp + 273.15 + 20.0) / (isa_temp + 273.15));
    double actual_ratio = vs_hot / vs_isa;
    EXPECT_NEAR(expected_ratio, actual_ratio, 0.05);
}

TEST_F(FlightEnvelopeCalculatorTest, ControlEffectivenessFactorRange) {
    // Control effectiveness should be clamped to reasonable range (0.7 to 1.3)

    // Extreme hot (should not go below 0.7)
    double factor_extreme_hot = calculator_->calculateControlEffectivenessFactor(0.0, 60.0);
    EXPECT_GE(factor_extreme_hot, 0.7);

    // Extreme cold (should not go above 1.3)
    double factor_extreme_cold = calculator_->calculateControlEffectivenessFactor(0.0, -50.0);
    EXPECT_LE(factor_extreme_cold, 1.3);

    // ISA conditions should be approximately 1.0
    double factor_isa = calculator_->calculateControlEffectivenessFactor(0.0, 15.0);
    EXPECT_NEAR(1.0, factor_isa, 0.05);
}

TEST_F(FlightEnvelopeCalculatorTest, HighAltitudeTemperatureEffects) {
    state_.altitude = 40000.0;
    state_.mach_number = 0.8;

    // At FL400, ISA temp is in the tropopause (~-56.5 C)
    state_.temperature_c = -56.5;
    auto limits_isa = calculator_->calculateLimits(state_);

    // Warm stratosphere
    state_.temperature_c = -40.0;
    auto limits_warm = calculator_->calculateLimits(state_);

    // Warm stratosphere should still trigger valid temperature adjustment
    EXPECT_TRUE(limits_warm.temperature_adjustment.temperature_data_valid);

    // Higher temperature = lower density = higher stall speed
    EXPECT_GT(limits_warm.vstall_current, limits_isa.vstall_current);
}
