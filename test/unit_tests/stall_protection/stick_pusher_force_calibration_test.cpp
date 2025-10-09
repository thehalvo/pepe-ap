#include <gtest/gtest.h>
#include "stick_pusher_force_calibration.h"
#include "aircraft_configuration.h"
#include <cmath>

using namespace ap;

class StickPusherForceCalibrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_.mtow_lbs = 180000.0;
        config_.mzfw_lbs = 150000.0;
        config_.mlw_lbs = 165000.0;
        config_.mac_feet = 25.0;
        config_.num_engines = 2;

        // Set stall parameters
        config_.stall_params.base_stall_aoa_deg = 14.0;
        config_.stall_params.warning_margin_deg = 3.0;
        config_.stall_params.protection_margin_deg = 2.0;
        config_.stall_params.pusher_margin_deg = 1.0;

        // Create calibration system
        calibration_ = createForceCalibration(config_);
        ASSERT_NE(calibration_, nullptr);

        // Initialize
        ASSERT_EQ(calibration_->initialize(), StatusCode::OK);

        // Set up default flight conditions
        default_conditions_.altitude_ft = 10000.0;
        default_conditions_.temperature_c = -10.0;
        default_conditions_.weight_lbs = 160000.0;
        default_conditions_.cg_position_mac = 0.25;
        default_conditions_.bank_angle_deg = 0.0;
        default_conditions_.load_factor_g = 1.0;
        default_conditions_.engine_failure = false;
        default_conditions_.crosswind_component_kt = 0.0;
        default_conditions_.ice_accretion_factor = 0.0;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StickPusherForceCalibration> calibration_;
    FlightConditionParameters default_conditions_;
};

// Test basic force calculation for different configurations
TEST_F(StickPusherForceCalibrationTest, BasicForceCalculation) {
    // Test clean configuration
    auto force_cal = calibration_->calculateCalibratedForce(
        1.5,  // 1.5 degrees margin
        default_conditions_,
        0.0,  // Clean
        false,  // Gear up
        ForceSchedulePhase::CRUISE
    );

    EXPECT_GT(force_cal.base_force, 0.0);
    EXPECT_LE(force_cal.base_force, 1.0);
    EXPECT_GT(force_cal.force_gradient, 0.0);
    EXPECT_GT(force_cal.initial_force_ratio, 0.0);
    EXPECT_LT(force_cal.initial_force_ratio, 1.0);
    EXPECT_GT(force_cal.ramp_time_sec, 0.0);
}

// Test configuration-specific forces
TEST_F(StickPusherForceCalibrationTest, ConfigurationSpecificForces) {
    // Landing configuration should have higher forces
    auto landing_cal = calibration_->calculateCalibratedForce(
        1.5,
        default_conditions_,
        30.0,  // Landing flaps
        true,   // Gear down
        ForceSchedulePhase::LANDING
    );

    // Clean configuration
    auto clean_cal = calibration_->calculateCalibratedForce(
        1.5,
        default_conditions_,
        0.0,   // Clean
        false,  // Gear up
        ForceSchedulePhase::CRUISE
    );

    // Landing should have higher base force due to configuration
    EXPECT_GT(landing_cal.base_force, clean_cal.base_force);
    // Landing should have faster response
    EXPECT_LT(landing_cal.ramp_time_sec, clean_cal.ramp_time_sec);
}

// Test altitude adjustment
TEST_F(StickPusherForceCalibrationTest, AltitudeAdjustment) {
    // Sea level
    auto sea_level_factor = calibration_->getAltitudeAdjustmentFactor(0.0, 15.0);

    // High altitude
    auto high_alt_factor = calibration_->getAltitudeAdjustmentFactor(35000.0, -45.0);

    // High altitude should require more force due to reduced effectiveness
    EXPECT_GT(high_alt_factor, sea_level_factor);
    EXPECT_NEAR(sea_level_factor, 1.0, 0.1);
    EXPECT_GT(high_alt_factor, 1.2);
}

// Test weight and CG adjustment
TEST_F(StickPusherForceCalibrationTest, WeightCGAdjustment) {
    // Forward CG
    auto fwd_cg_factor = calibration_->getWeightCGAdjustmentFactor(
        config_.mtow_lbs, 0.15  // 15% MAC
    );

    // Aft CG
    auto aft_cg_factor = calibration_->getWeightCGAdjustmentFactor(
        config_.mtow_lbs, 0.35  // 35% MAC
    );

    // Forward CG requires more force
    EXPECT_GT(fwd_cg_factor, aft_cg_factor);
    EXPECT_GT(fwd_cg_factor, 1.1);
    EXPECT_LT(aft_cg_factor, 1.0);
}

// Test asymmetric conditions
TEST_F(StickPusherForceCalibrationTest, AsymmetricConditions) {
    // Engine failure
    auto engine_fail_factor = calibration_->getAsymmetricAdjustmentFactor(
        true, 0.0, 0.0
    );

    // Strong crosswind
    auto crosswind_factor = calibration_->getAsymmetricAdjustmentFactor(
        false, 25.0, 0.0
    );

    // Banked turn
    auto bank_factor = calibration_->getAsymmetricAdjustmentFactor(
        false, 0.0, 30.0
    );

    // All should increase force requirements
    EXPECT_GT(engine_fail_factor, 1.0);
    EXPECT_GT(crosswind_factor, 1.0);
    EXPECT_GT(bank_factor, 1.0);
}

// Test flight phase schedules
TEST_F(StickPusherForceCalibrationTest, FlightPhaseSchedules) {
    auto takeoff_schedule = calibration_->getPhaseSchedule(ForceSchedulePhase::TAKEOFF);
    auto cruise_schedule = calibration_->getPhaseSchedule(ForceSchedulePhase::CRUISE);
    auto approach_schedule = calibration_->getPhaseSchedule(ForceSchedulePhase::APPROACH);

    // Takeoff should have reduced forces
    EXPECT_LT(takeoff_schedule.base_force, cruise_schedule.base_force);

    // Approach should have enhanced forces
    EXPECT_GT(approach_schedule.base_force, cruise_schedule.base_force);

    // Approach should have quicker response
    EXPECT_LT(approach_schedule.ramp_time_sec, cruise_schedule.ramp_time_sec);
}

// Test ice contamination adjustments
TEST_F(StickPusherForceCalibrationTest, IceContaminationAdjustments) {
    ForceCalibrationPoint base_cal{0.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0};

    // Light ice
    auto light_ice_cal = calibration_->applyIceAdjustments(base_cal, 0.2);

    // Severe ice
    auto severe_ice_cal = calibration_->applyIceAdjustments(base_cal, 0.8);

    // Ice should increase forces
    EXPECT_GT(light_ice_cal.base_force, base_cal.base_force);
    EXPECT_GT(severe_ice_cal.base_force, light_ice_cal.base_force);

    // Ice should decrease response time
    EXPECT_LT(light_ice_cal.ramp_time_sec, base_cal.ramp_time_sec);
    EXPECT_LT(severe_ice_cal.ramp_time_sec, light_ice_cal.ramp_time_sec);

    // Ice should add buffet
    EXPECT_GT(light_ice_cal.modulation_amplitude, 0.0);
    EXPECT_GT(severe_ice_cal.modulation_amplitude, light_ice_cal.modulation_amplitude);
}

// Test safety limit validation
TEST_F(StickPusherForceCalibrationTest, SafetyLimitValidation) {
    // Valid calibration
    ForceCalibrationPoint valid_cal{0.5, 0.1, 0.3, 1.0, 0.1, 10.0, 1.0};
    EXPECT_TRUE(calibration_->validateCalibration(valid_cal));

    // Force too high
    ForceCalibrationPoint high_force_cal{1.5, 0.1, 0.3, 1.0, 0.1, 10.0, 1.0};
    EXPECT_FALSE(calibration_->validateCalibration(high_force_cal));

    // Force too low
    ForceCalibrationPoint low_force_cal{0.1, 0.1, 0.3, 1.0, 0.1, 10.0, 1.0};
    EXPECT_FALSE(calibration_->validateCalibration(low_force_cal));

    // Ramp time too fast
    ForceCalibrationPoint fast_ramp_cal{0.5, 0.1, 0.3, 0.1, 0.1, 10.0, 1.0};
    EXPECT_FALSE(calibration_->validateCalibration(fast_ramp_cal));
}

// Test minimum effective force
TEST_F(StickPusherForceCalibrationTest, MinimumEffectiveForce) {
    // Normal conditions
    auto normal_min = calibration_->getMinimumEffectiveForce(default_conditions_);

    // Critical conditions - engine failure
    FlightConditionParameters critical_conditions = default_conditions_;
    critical_conditions.engine_failure = true;
    critical_conditions.ice_accretion_factor = 0.5;
    auto critical_min = calibration_->getMinimumEffectiveForce(critical_conditions);

    // Critical conditions should have higher minimum
    EXPECT_GT(critical_min, normal_min);
    EXPECT_GE(normal_min, 0.2);  // At least 20% force
}

// Test extreme conditions
TEST_F(StickPusherForceCalibrationTest, ExtremeConditions) {
    // Set up extreme conditions
    FlightConditionParameters extreme_conditions;
    extreme_conditions.altitude_ft = 41000.0;  // Service ceiling
    extreme_conditions.temperature_c = -56.0;  // ISA at altitude
    extreme_conditions.weight_lbs = config_.mtow_lbs;  // Max weight
    extreme_conditions.cg_position_mac = 0.10;  // Very forward CG
    extreme_conditions.bank_angle_deg = 45.0;  // Steep turn
    extreme_conditions.load_factor_g = 1.41;   // Load factor in 45° turn
    extreme_conditions.engine_failure = true;
    extreme_conditions.crosswind_component_kt = 30.0;
    extreme_conditions.ice_accretion_factor = 0.7;

    auto extreme_cal = calibration_->calculateCalibratedForce(
        0.5,  // Very close to stall
        extreme_conditions,
        0.0,
        false,
        ForceSchedulePhase::CRUISE
    );

    // Should be at or near maximum force
    EXPECT_GT(extreme_cal.base_force, 0.8);
    EXPECT_LE(extreme_cal.base_force, 1.0);  // Safety limited

    // Should have very quick response
    EXPECT_LT(extreme_cal.ramp_time_sec, 1.0);

    // Should have significant initial force
    EXPECT_GT(extreme_cal.initial_force_ratio, 0.5);
}

// Test approach phase optimization
TEST_F(StickPusherForceCalibrationTest, ApproachPhaseOptimization) {
    FlightConditionParameters approach_conditions = default_conditions_;
    approach_conditions.altitude_ft = 2000.0;
    approach_conditions.weight_lbs = 165000.0;  // Landing weight

    // Approach configuration
    auto approach_cal = calibration_->calculateCalibratedForce(
        2.0,  // 2 degree margin
        approach_conditions,
        20.0,  // Approach flaps
        true,  // Gear down
        ForceSchedulePhase::APPROACH
    );

    // Same conditions but cruise phase
    auto cruise_cal = calibration_->calculateCalibratedForce(
        2.0,
        approach_conditions,
        20.0,
        true,
        ForceSchedulePhase::CRUISE
    );

    // Approach should have enhanced characteristics
    EXPECT_GT(approach_cal.base_force, cruise_cal.base_force);
    EXPECT_LT(approach_cal.ramp_time_sec, cruise_cal.ramp_time_sec);
}

// Test go-around phase
TEST_F(StickPusherForceCalibrationTest, GoAroundPhase) {
    FlightConditionParameters ga_conditions = default_conditions_;
    ga_conditions.altitude_ft = 200.0;
    ga_conditions.weight_lbs = 165000.0;

    auto go_around_cal = calibration_->getPhaseSchedule(ForceSchedulePhase::GO_AROUND);

    // Go-around should balance climb performance with protection
    EXPECT_LT(go_around_cal.base_force, 1.0);  // Not maximum
    EXPECT_GT(go_around_cal.base_force, 0.7);  // But still significant
}

// Test force gradient with AoA margin
TEST_F(StickPusherForceCalibrationTest, ForceGradientWithAoAMargin) {
    // Near stall
    auto near_stall_cal = calibration_->calculateCalibratedForce(
        0.5,  // 0.5 degree margin
        default_conditions_,
        0.0,
        false,
        ForceSchedulePhase::CRUISE
    );

    // Further from stall
    auto safer_cal = calibration_->calculateCalibratedForce(
        2.0,  // 2 degree margin
        default_conditions_,
        0.0,
        false,
        ForceSchedulePhase::CRUISE
    );

    // Force should increase dramatically near stall
    EXPECT_GT(near_stall_cal.base_force, safer_cal.base_force * 1.5);
}

// Test load factor adjustments
TEST_F(StickPusherForceCalibrationTest, LoadFactorAdjustments) {
    FlightConditionParameters maneuvering_conditions = default_conditions_;
    maneuvering_conditions.load_factor_g = 2.0;  // 2g pull

    auto maneuvering_cal = calibration_->calculateCalibratedForce(
        1.5,
        maneuvering_conditions,
        0.0,
        false,
        ForceSchedulePhase::CRUISE
    );

    auto normal_cal = calibration_->calculateCalibratedForce(
        1.5,
        default_conditions_,
        0.0,
        false,
        ForceSchedulePhase::CRUISE
    );

    // Higher load factor should increase force
    EXPECT_GT(maneuvering_cal.base_force, normal_cal.base_force);
    // And decrease response time
    EXPECT_LT(maneuvering_cal.ramp_time_sec, normal_cal.ramp_time_sec);
}

// Integration test - full scenario
TEST_F(StickPusherForceCalibrationTest, IntegrationScenario) {
    // Simulate approach to landing with degrading conditions

    // Initial approach - everything normal
    FlightConditionParameters conditions;
    conditions.altitude_ft = 3000.0;
    conditions.temperature_c = 10.0;
    conditions.weight_lbs = 165000.0;
    conditions.cg_position_mac = 0.28;
    conditions.bank_angle_deg = 0.0;
    conditions.load_factor_g = 1.0;
    conditions.engine_failure = false;
    conditions.crosswind_component_kt = 5.0;
    conditions.ice_accretion_factor = 0.0;

    auto initial_cal = calibration_->calculateCalibratedForce(
        3.0,  // Good margin
        conditions,
        15.0,  // Approach flaps
        true,
        ForceSchedulePhase::APPROACH
    );

    // Conditions deteriorate - ice accumulation
    conditions.ice_accretion_factor = 0.3;
    conditions.crosswind_component_kt = 15.0;

    auto icing_cal = calibration_->calculateCalibratedForce(
        2.5,  // Margin decreasing
        conditions,
        15.0,
        true,
        ForceSchedulePhase::APPROACH
    );

    // Engine failure during approach
    conditions.engine_failure = true;
    conditions.bank_angle_deg = 5.0;  // Slight bank due to asymmetry

    auto emergency_cal = calibration_->calculateCalibratedForce(
        2.0,  // Getting critical
        conditions,
        15.0,
        true,
        ForceSchedulePhase::APPROACH
    );

    // Forces should progressively increase
    EXPECT_LT(initial_cal.base_force, icing_cal.base_force);
    EXPECT_LT(icing_cal.base_force, emergency_cal.base_force);

    // Response times should decrease
    EXPECT_GT(initial_cal.ramp_time_sec, icing_cal.ramp_time_sec);
    EXPECT_GT(icing_cal.ramp_time_sec, emergency_cal.ramp_time_sec);

    // Buffet should appear with ice
    EXPECT_EQ(initial_cal.modulation_amplitude, 0.0);
    EXPECT_GT(icing_cal.modulation_amplitude, 0.0);
    EXPECT_GT(emergency_cal.modulation_amplitude, icing_cal.modulation_amplitude);
}

// Performance test - ensure calculations are fast enough
TEST_F(StickPusherForceCalibrationTest, PerformanceTest) {
    auto start = std::chrono::high_resolution_clock::now();

    // Run 1000 calculations
    for (int i = 0; i < 1000; ++i) {
        calibration_->calculateCalibratedForce(
            1.5,
            default_conditions_,
            15.0,
            true,
            ForceSchedulePhase::APPROACH
        );
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Should complete 1000 calculations in less than 10ms
    EXPECT_LT(duration.count(), 10);
}