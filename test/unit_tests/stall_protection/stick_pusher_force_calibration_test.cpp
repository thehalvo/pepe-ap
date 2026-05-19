#include <gtest/gtest.h>
#include "stick_pusher_force_calibration.h"
#include "aircraft_configuration.h"
#include <cmath>
#include <filesystem>
#include <fstream>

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

        // Phase detection parameters
        default_conditions_.airspeed_kts = 250.0;
        default_conditions_.vertical_speed_fpm = 0.0;
        default_conditions_.thrust_setting_pct = 50.0;
        default_conditions_.vref_kts = 0.0;
        default_conditions_.stall_speed_kts = 120.0;
        default_conditions_.radar_altitude_ft = 0.0;
        default_conditions_.pitch_angle_deg = 0.0;
        default_conditions_.on_ground = false;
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

class StickPusherForceCalibrationFileParsingTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.mtow_lbs = 180000.0;
        config_.mzfw_lbs = 150000.0;
        config_.mlw_lbs = 165000.0;
        config_.mac_feet = 25.0;
        config_.num_engines = 2;

        config_.stall_params.base_stall_aoa_deg = 14.0;
        config_.stall_params.warning_margin_deg = 3.0;
        config_.stall_params.protection_margin_deg = 2.0;
        config_.stall_params.pusher_margin_deg = 1.0;

        test_dir_ = "/tmp/stick_pusher_calibration_test";
        std::filesystem::create_directories(test_dir_);
    }

    void TearDown() override {
        std::filesystem::remove_all(test_dir_);
    }

    std::string createTestCSVFile(const std::string& content) {
        std::string filepath = test_dir_ + "/test_calibration.csv";
        std::ofstream file(filepath);
        file << content;
        file.close();
        return filepath;
    }

    std::string createTestXMLFile(const std::string& content) {
        std::string filepath = test_dir_ + "/test_calibration.xml";
        std::ofstream file(filepath);
        file << content;
        file.close();
        return filepath;
    }

    AircraftConfiguration config_;
    std::string test_dir_;
};

TEST_F(StickPusherForceCalibrationFileParsingTest, LoadCSVCalibrationFile) {
    std::string csv_content = R"(
# Test calibration file
[config_forces]
# flap_position, gear_extended, base_force, force_gradient, initial_force_ratio, ramp_time_sec, modulation_amplitude, modulation_frequency, max_force_limit
0.0, false, 0.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0
15.0, false, 0.55, 0.12, 0.35, 1.3, 0.05, 8.0, 1.0
30.0, true, 0.65, 0.15, 0.4, 1.1, 0.1, 10.0, 1.0

[phase_schedules]
takeoff, 0.7, 0.1, 0.25, 2.0, 0.0, 0.0, 0.8
cruise, 1.0, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0
approach, 1.1, 0.15, 0.35, 1.2, 0.05, 8.0, 1.0

[asymmetric_factors]
engine_failure_mult, 1.3
crosswind_gradient, 0.015
bank_angle_gradient, 0.01

[ice_factors]
force_increase_gradient, 0.5
initial_force_increase, 0.1
modulation_amp_increase, 0.15
ramp_time_reduction, 0.3

[safety_limits]
min_force, 0.2
max_force, 1.0
max_force_gradient, 0.3
max_initial_force, 0.8
min_ramp_time, 0.5
)";

    std::string filepath = createTestCSVFile(csv_content);

    auto calibration = createForceCalibration(config_);
    ASSERT_NE(calibration, nullptr);

    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::OK);

    auto clean_cal = calibration->calculateCalibratedForce(
        1.5, FlightConditionParameters(), 0.0, false, ForceSchedulePhase::CRUISE
    );
    EXPECT_GT(clean_cal.base_force, 0.0);

    auto landing_cal = calibration->calculateCalibratedForce(
        1.5, FlightConditionParameters(), 30.0, true, ForceSchedulePhase::APPROACH
    );
    EXPECT_GT(landing_cal.base_force, clean_cal.base_force);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, LoadXMLCalibrationFile) {
    std::string xml_content = R"(<?xml version="1.0" encoding="UTF-8"?>
<StickPusherCalibration>
  <ConfigurationForces>
    <ConfigForce flap_position="0.0" gear_extended="false">
      <base_force>0.5</base_force>
      <force_gradient>0.1</force_gradient>
      <initial_force_ratio>0.3</initial_force_ratio>
      <ramp_time_sec>1.5</ramp_time_sec>
      <modulation_amplitude>0.0</modulation_amplitude>
      <modulation_frequency>0.0</modulation_frequency>
      <max_force_limit>1.0</max_force_limit>
    </ConfigForce>
    <ConfigForce flap_position="30.0" gear_extended="true">
      <base_force>0.65</base_force>
      <force_gradient>0.15</force_gradient>
      <initial_force_ratio>0.4</initial_force_ratio>
      <ramp_time_sec>1.1</ramp_time_sec>
      <modulation_amplitude>0.1</modulation_amplitude>
      <modulation_frequency>10.0</modulation_frequency>
      <max_force_limit>1.0</max_force_limit>
    </ConfigForce>
  </ConfigurationForces>

  <PhaseSchedules>
    <PhaseSchedule phase="cruise">
      <base_force>1.0</base_force>
      <force_gradient>0.1</force_gradient>
      <initial_force_ratio>0.3</initial_force_ratio>
      <ramp_time_sec>1.5</ramp_time_sec>
      <modulation_amplitude>0.0</modulation_amplitude>
      <modulation_frequency>0.0</modulation_frequency>
      <max_force_limit>1.0</max_force_limit>
    </PhaseSchedule>
    <PhaseSchedule phase="approach">
      <base_force>1.1</base_force>
      <force_gradient>0.15</force_gradient>
      <initial_force_ratio>0.35</initial_force_ratio>
      <ramp_time_sec>1.2</ramp_time_sec>
      <modulation_amplitude>0.05</modulation_amplitude>
      <modulation_frequency>8.0</modulation_frequency>
      <max_force_limit>1.0</max_force_limit>
    </PhaseSchedule>
  </PhaseSchedules>

  <AsymmetricFactors>
    <engine_failure_mult>1.3</engine_failure_mult>
    <crosswind_gradient>0.015</crosswind_gradient>
    <bank_angle_gradient>0.01</bank_angle_gradient>
  </AsymmetricFactors>

  <IceFactors>
    <force_increase_gradient>0.5</force_increase_gradient>
    <initial_force_increase>0.1</initial_force_increase>
    <modulation_amp_increase>0.15</modulation_amp_increase>
    <ramp_time_reduction>0.3</ramp_time_reduction>
  </IceFactors>

  <SafetyLimits>
    <min_force>0.2</min_force>
    <max_force>1.0</max_force>
    <max_force_gradient>0.3</max_force_gradient>
    <max_initial_force>0.8</max_initial_force>
    <min_ramp_time>0.5</min_ramp_time>
  </SafetyLimits>
</StickPusherCalibration>
)";

    std::string filepath = createTestXMLFile(xml_content);

    auto calibration = createForceCalibration(config_);
    ASSERT_NE(calibration, nullptr);

    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::OK);

    auto approach_schedule = calibration->getPhaseSchedule(ForceSchedulePhase::APPROACH);
    EXPECT_NEAR(approach_schedule.base_force, 1.1, 0.01);
    EXPECT_NEAR(approach_schedule.ramp_time_sec, 1.2, 0.01);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, FileNotFoundError) {
    auto calibration = createForceCalibration(config_);
    ASSERT_NE(calibration, nullptr);

    StatusCode result = calibration->loadCalibrationTables("/nonexistent/path/calibration.csv");
    EXPECT_EQ(result, StatusCode::FILE_NOT_FOUND);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, EmptyFileError) {
    std::string filepath = createTestCSVFile("");

    auto calibration = createForceCalibration(config_);
    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::FILE_PARSE_ERROR);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, SaveAndReloadCSV) {
    auto calibration = createForceCalibration(config_);
    ASSERT_NE(calibration, nullptr);
    ASSERT_EQ(calibration->initialize(), StatusCode::OK);

    std::string save_path = test_dir_ + "/saved_calibration.csv";
    StatusCode save_result = calibration->saveCalibrationTables(save_path, "csv");
    EXPECT_EQ(save_result, StatusCode::OK);

    EXPECT_TRUE(std::filesystem::exists(save_path));

    auto calibration2 = createForceCalibration(config_);
    StatusCode load_result = calibration2->loadCalibrationTables(save_path);
    EXPECT_EQ(load_result, StatusCode::OK);

    auto original_schedule = calibration->getPhaseSchedule(ForceSchedulePhase::CRUISE);
    auto loaded_schedule = calibration2->getPhaseSchedule(ForceSchedulePhase::CRUISE);

    EXPECT_NEAR(original_schedule.base_force, loaded_schedule.base_force, 0.001);
    EXPECT_NEAR(original_schedule.ramp_time_sec, loaded_schedule.ramp_time_sec, 0.001);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, SaveAndReloadXML) {
    auto calibration = createForceCalibration(config_);
    ASSERT_NE(calibration, nullptr);
    ASSERT_EQ(calibration->initialize(), StatusCode::OK);

    std::string save_path = test_dir_ + "/saved_calibration.xml";
    StatusCode save_result = calibration->saveCalibrationTables(save_path, "xml");
    EXPECT_EQ(save_result, StatusCode::OK);

    EXPECT_TRUE(std::filesystem::exists(save_path));

    auto calibration2 = createForceCalibration(config_);
    StatusCode load_result = calibration2->loadCalibrationTables(save_path);
    EXPECT_EQ(load_result, StatusCode::OK);

    auto original_schedule = calibration->getPhaseSchedule(ForceSchedulePhase::APPROACH);
    auto loaded_schedule = calibration2->getPhaseSchedule(ForceSchedulePhase::APPROACH);

    EXPECT_NEAR(original_schedule.base_force, loaded_schedule.base_force, 0.001);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, InvalidCalibrationDataRejected) {
    std::string csv_content = R"(
[config_forces]
0.0, false, 2.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0

[safety_limits]
min_force, 0.2
max_force, 1.0
max_force_gradient, 0.3
max_initial_force, 0.8
min_ramp_time, 0.5
)";

    std::string filepath = createTestCSVFile(csv_content);

    auto calibration = createForceCalibration(config_);
    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, DetectFileFormat) {
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.csv"), "csv");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.CSV"), "csv");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.txt"), "csv");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.xml"), "xml");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.XML"), "xml");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("test.json"), "unknown");
    EXPECT_EQ(StickPusherForceCalibration::detectFileFormat("noextension"), "unknown");
}

TEST_F(StickPusherForceCalibrationFileParsingTest, ParsePhaseAbbreviations) {
    std::string csv_content = R"(
[phase_schedules]
to, 0.7, 0.1, 0.25, 2.0, 0.0, 0.0, 0.8
clb, 0.9, 0.12, 0.3, 1.5, 0.0, 0.0, 1.0
crz, 1.0, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0
des, 1.0, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0
app, 1.1, 0.15, 0.35, 1.2, 0.05, 8.0, 1.0
ldg, 1.15, 0.15, 0.4, 1.0, 0.08, 10.0, 1.0
ga, 0.85, 0.12, 0.3, 1.3, 0.0, 0.0, 0.9
)";

    std::string filepath = createTestCSVFile(csv_content);

    auto calibration = createForceCalibration(config_);
    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::OK);

    auto takeoff = calibration->getPhaseSchedule(ForceSchedulePhase::TAKEOFF);
    EXPECT_NEAR(takeoff.base_force, 0.7, 0.01);

    auto go_around = calibration->getPhaseSchedule(ForceSchedulePhase::GO_AROUND);
    EXPECT_NEAR(go_around.base_force, 0.85, 0.01);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, ParseAltitudeTempFactors) {
    std::string csv_content = R"(
[config_forces]
0.0, false, 0.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0

[altitude_temp_factors]
0, 15, 1.0
10000, 0, 1.1
20000, -20, 1.2
30000, -40, 1.35
40000, -56, 1.5
)";

    std::string filepath = createTestCSVFile(csv_content);

    auto calibration = createForceCalibration(config_);
    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::OK);

    double high_alt_factor = calibration->getAltitudeAdjustmentFactor(30000.0, -40.0);
    EXPECT_GT(high_alt_factor, 1.2);
}

TEST_F(StickPusherForceCalibrationFileParsingTest, ParseWeightCGFactors) {
    std::string csv_content = R"(
[config_forces]
0.0, false, 0.5, 0.1, 0.3, 1.5, 0.0, 0.0, 1.0

[weight_cg_factors]
150000, 0.15, 1.2
150000, 0.25, 1.0
150000, 0.35, 0.85
180000, 0.15, 1.3
180000, 0.25, 1.1
180000, 0.35, 0.9
)";

    std::string filepath = createTestCSVFile(csv_content);

    auto calibration = createForceCalibration(config_);
    StatusCode result = calibration->loadCalibrationTables(filepath);
    EXPECT_EQ(result, StatusCode::OK);

    double fwd_cg_factor = calibration->getWeightCGAdjustmentFactor(180000.0, 0.15);
    double aft_cg_factor = calibration->getWeightCGAdjustmentFactor(180000.0, 0.35);
    EXPECT_GT(fwd_cg_factor, aft_cg_factor);
}

class StickPusherPhaseDetectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.mtow_lbs = 180000.0;
        config_.mzfw_lbs = 150000.0;
        config_.mlw_lbs = 165000.0;
        config_.mac_feet = 25.0;
        config_.num_engines = 2;
        config_.stall_params.base_stall_aoa_deg = 14.0;

        calibration_ = createForceCalibration(config_);
        ASSERT_NE(calibration_, nullptr);
        ASSERT_EQ(calibration_->initialize(), StatusCode::OK);

        conditions_ = FlightConditionParameters();
        conditions_.weight_lbs = 160000.0;
        conditions_.stall_speed_kts = 120.0;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StickPusherForceCalibration> calibration_;
    FlightConditionParameters conditions_;
};

TEST_F(StickPusherPhaseDetectionTest, DetectsCruisePhase) {
    conditions_.altitude_ft = 35000.0;
    conditions_.airspeed_kts = 280.0;
    conditions_.vertical_speed_fpm = 0.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 0.0, false);
    EXPECT_EQ(phase, ForceSchedulePhase::CRUISE);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsClimbPhase) {
    conditions_.altitude_ft = 8000.0;
    conditions_.airspeed_kts = 250.0;
    conditions_.vertical_speed_fpm = 1500.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 0.0, false);
    EXPECT_EQ(phase, ForceSchedulePhase::CLIMB);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsDescentPhase) {
    conditions_.altitude_ft = 15000.0;
    conditions_.airspeed_kts = 280.0;
    conditions_.vertical_speed_fpm = -1500.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 0.0, false);
    EXPECT_EQ(phase, ForceSchedulePhase::DESCENT);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsApproachPhaseWithGearAndFlaps) {
    conditions_.altitude_ft = 2500.0;
    conditions_.airspeed_kts = 160.0;
    conditions_.vertical_speed_fpm = -700.0;
    conditions_.vref_kts = 140.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 20.0, true);
    EXPECT_EQ(phase, ForceSchedulePhase::APPROACH);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsLandingPhaseAtLowAltitude) {
    conditions_.altitude_ft = 150.0;
    conditions_.radar_altitude_ft = 150.0;
    conditions_.airspeed_kts = 145.0;
    conditions_.vertical_speed_fpm = -500.0;
    conditions_.vref_kts = 140.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 30.0, true);
    EXPECT_EQ(phase, ForceSchedulePhase::LANDING);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsGoAroundWithHighThrust) {
    conditions_.altitude_ft = 500.0;
    conditions_.radar_altitude_ft = 500.0;
    conditions_.airspeed_kts = 150.0;
    conditions_.vertical_speed_fpm = 1500.0;
    conditions_.thrust_setting_pct = 95.0;
    conditions_.pitch_angle_deg = 12.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 25.0, true);
    EXPECT_EQ(phase, ForceSchedulePhase::GO_AROUND);
}

TEST_F(StickPusherPhaseDetectionTest, DetectsTakeoffWithHighWeight) {
    conditions_.altitude_ft = 800.0;
    conditions_.radar_altitude_ft = 800.0;
    conditions_.weight_lbs = 170000.0;
    conditions_.airspeed_kts = 180.0;
    conditions_.vertical_speed_fpm = 2000.0;
    conditions_.thrust_setting_pct = 90.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 10.0, false);
    EXPECT_EQ(phase, ForceSchedulePhase::TAKEOFF);
}

TEST_F(StickPusherPhaseDetectionTest, ApproachSpeedProfileDetection) {
    conditions_.altitude_ft = 1500.0;
    conditions_.radar_altitude_ft = 1500.0;
    conditions_.airspeed_kts = 145.0;
    conditions_.vertical_speed_fpm = -700.0;
    conditions_.vref_kts = 140.0;
    conditions_.on_ground = false;

    auto phase = calibration_->detectFlightPhase(conditions_, 25.0, true);
    EXPECT_TRUE(phase == ForceSchedulePhase::APPROACH || phase == ForceSchedulePhase::LANDING);
}

TEST_F(StickPusherPhaseDetectionTest, GroundOperationsDetection) {
    conditions_.altitude_ft = 100.0;
    conditions_.airspeed_kts = 20.0;
    conditions_.vertical_speed_fpm = 0.0;
    conditions_.on_ground = true;

    auto phase = calibration_->detectFlightPhase(conditions_, 10.0, false);
    EXPECT_EQ(phase, ForceSchedulePhase::TAKEOFF);
}

TEST_F(StickPusherPhaseDetectionTest, LandingRolloutDetection) {
    conditions_.altitude_ft = 0.0;
    conditions_.airspeed_kts = 80.0;
    conditions_.vertical_speed_fpm = 0.0;
    conditions_.on_ground = true;

    auto phase = calibration_->detectFlightPhase(conditions_, 30.0, true);
    EXPECT_EQ(phase, ForceSchedulePhase::LANDING);
}

TEST_F(StickPusherPhaseDetectionTest, TransitionFromDescentToApproach) {
    conditions_.altitude_ft = 4000.0;
    conditions_.airspeed_kts = 200.0;
    conditions_.vertical_speed_fpm = -800.0;
    conditions_.on_ground = false;

    auto phase_clean = calibration_->detectFlightPhase(conditions_, 0.0, false);
    EXPECT_EQ(phase_clean, ForceSchedulePhase::DESCENT);

    conditions_.altitude_ft = 2500.0;
    auto phase_configured = calibration_->detectFlightPhase(conditions_, 20.0, true);
    EXPECT_EQ(phase_configured, ForceSchedulePhase::APPROACH);
}

TEST_F(StickPusherPhaseDetectionTest, FlapPositionAffectsPhaseDetection) {
    conditions_.altitude_ft = 2000.0;
    conditions_.airspeed_kts = 170.0;
    conditions_.vertical_speed_fpm = -500.0;
    conditions_.on_ground = false;

    auto phase_clean = calibration_->detectFlightPhase(conditions_, 0.0, false);
    auto phase_partial_flaps = calibration_->detectFlightPhase(conditions_, 15.0, false);
    auto phase_full_flaps = calibration_->detectFlightPhase(conditions_, 30.0, true);

    EXPECT_NE(phase_clean, phase_full_flaps);
    EXPECT_EQ(phase_full_flaps, ForceSchedulePhase::APPROACH);
}

TEST_F(StickPusherPhaseDetectionTest, VrefSpeedInfluencesApproachDetection) {
    conditions_.altitude_ft = 2000.0;
    conditions_.vertical_speed_fpm = -600.0;
    conditions_.vref_kts = 140.0;
    conditions_.on_ground = false;

    conditions_.airspeed_kts = 145.0;
    auto phase_on_vref = calibration_->detectFlightPhase(conditions_, 25.0, true);
    EXPECT_EQ(phase_on_vref, ForceSchedulePhase::APPROACH);

    conditions_.airspeed_kts = 250.0;
    auto phase_fast = calibration_->detectFlightPhase(conditions_, 0.0, false);
    EXPECT_NE(phase_fast, ForceSchedulePhase::LANDING);
}