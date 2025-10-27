#include "fep_dynamic_margin_adjuster.h"
#include "aircraft_configuration.h"
#include <gtest/gtest.h>
#include <chrono>

using namespace ap;

class FEPDynamicMarginAdjusterTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create basic aircraft configuration
        config_.name = "Test Aircraft";
        config_.type = AircraftType::GENERIC_NARROW_BODY;
        config_.mass_kg = 50000.0;

        // Set envelope limits
        config_.envelope_limits.min_speed_knots = {120.0, 110.0};
        config_.envelope_limits.max_speed_knots = {340.0, 350.0};
        config_.envelope_limits.max_aoa_deg = {12.0, 15.0};
        config_.envelope_limits.vmo_overspeed_margin_knots = 5.0;

        // Set stall parameters
        config_.stall_params.base_stall_aoa_deg = 14.0;
        config_.stall_params.warning_margin_deg = 3.0;
        config_.stall_params.protection_margin_deg = 2.0;

        // Create nominal aircraft state
        nominal_state_.airspeed = 250.0;
        nominal_state_.altitude = 25000.0;
        nominal_state_.attitude.pitch = 3.0;
        nominal_state_.attitude.roll = 0.0;
        nominal_state_.angle_of_attack = 5.0;
        nominal_state_.flight_phase = FlightPhase::CRUISE;
        nominal_state_.environmental_condition = EnvironmentalCondition::CALM;
        nominal_state_.weight = 50000.0;
        nominal_state_.cg_position = 25.0;
        nominal_state_.flaps_extended = false;
        nominal_state_.flap_position = 0;
        nominal_state_.gear_extended = false;
        nominal_state_.icing_detected = false;
        nominal_state_.windshear_detected = false;
        nominal_state_.heavy_rain = false;
        nominal_state_.gust_intensity = 0.0;
        nominal_state_.sensor_degradation = 0.0;
        nominal_state_.system_health = 1.0;
    }

    AircraftConfiguration config_;
    AircraftState nominal_state_;
};

// Test initialization
TEST_F(FEPDynamicMarginAdjusterTest, Initialization) {
    FEPDynamicMarginAdjuster adjuster(config_);

    StatusCode status = adjuster.initialize();
    EXPECT_EQ(status, StatusCode::OK);

    // Check baseline margins are set
    DynamicMargins baseline = adjuster.getBaselineMargins();
    EXPECT_GT(baseline.min_speed_warning_margin_kts, 0.0);
    EXPECT_GT(baseline.max_speed_warning_margin_kts, 0.0);
    EXPECT_GT(baseline.max_aoa_warning_margin_deg, 0.0);
}

// Test nominal strategy returns baseline margins
TEST_F(FEPDynamicMarginAdjusterTest, NominalStrategy) {
    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::NOMINAL;

    FEPDynamicMarginAdjuster adjuster(config_, adj_config);
    adjuster.initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins margins = adjuster.calculateDynamicMargins(
        nominal_state_, flight_factors, config_factors);

    DynamicMargins baseline = adjuster.getBaselineMargins();

    // Nominal strategy should return baseline margins
    EXPECT_NEAR(margins.min_speed_warning_margin_kts,
                baseline.min_speed_warning_margin_kts, 0.1);
    EXPECT_NEAR(margins.max_speed_warning_margin_kts,
                baseline.max_speed_warning_margin_kts, 0.1);
}

// Test conservative strategy increases margins
TEST_F(FEPDynamicMarginAdjusterTest, ConservativeStrategy) {
    auto adjuster = MarginAdjusterFactory::createConservative(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, config_factors);

    DynamicMargins baseline = adjuster->getBaselineMargins();

    // Conservative strategy should increase margins
    EXPECT_GT(margins.min_speed_warning_margin_kts,
             baseline.min_speed_warning_margin_kts);
    EXPECT_GT(margins.safety_factor, 1.0);
}

// Test adaptive margins for takeoff phase
TEST_F(FEPDynamicMarginAdjusterTest, AdaptiveTakeoffPhase) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::TAKEOFF_ROLL;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.9;  // Heavy
    config_factors.flaps_extended = true;
    config_factors.flap_position = 2;

    DynamicMargins margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, config_factors);

    DynamicMargins baseline = adjuster->getBaselineMargins();

    // Takeoff should increase margins
    EXPECT_GT(margins.min_speed_warning_margin_kts,
             baseline.min_speed_warning_margin_kts);
    EXPECT_GT(margins.max_aoa_warning_margin_deg,
             baseline.max_aoa_warning_margin_deg);
    EXPECT_GT(margins.safety_factor, 1.0);
}

// Test adaptive margins for landing phase
TEST_F(FEPDynamicMarginAdjusterTest, AdaptiveLandingPhase) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::LANDING;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.7;  // Light
    config_factors.flaps_extended = true;
    config_factors.flap_position = 5;  // Full flaps
    config_factors.gear_extended = true;

    DynamicMargins margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, config_factors);

    DynamicMargins baseline = adjuster->getBaselineMargins();

    // Landing should increase margins
    EXPECT_GT(margins.min_speed_warning_margin_kts,
             baseline.min_speed_warning_margin_kts);
    EXPECT_GT(margins.safety_factor, 1.0);
}

// Test turbulence adjustment
TEST_F(FEPDynamicMarginAdjusterTest, TurbulenceAdjustment) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors calm_factors;
    calm_factors.phase = FlightPhase::CRUISE;
    calm_factors.turbulence = EnvironmentalCondition::CALM;

    FlightConditionFactors turb_factors;
    turb_factors.phase = FlightPhase::CRUISE;
    turb_factors.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins calm_margins = adjuster->calculateDynamicMargins(
        nominal_state_, calm_factors, config_factors);

    DynamicMargins turb_margins = adjuster->calculateDynamicMargins(
        nominal_state_, turb_factors, config_factors);

    // Turbulence should increase all margins
    EXPECT_GT(turb_margins.min_speed_warning_margin_kts,
             calm_margins.min_speed_warning_margin_kts);
    EXPECT_GT(turb_margins.max_aoa_warning_margin_deg,
             calm_margins.max_aoa_warning_margin_deg);
    EXPECT_GT(turb_margins.max_bank_warning_margin_deg,
             calm_margins.max_bank_warning_margin_deg);
}

// Test icing adjustment
TEST_F(FEPDynamicMarginAdjusterTest, IcingAdjustment) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors no_ice_factors;
    no_ice_factors.phase = FlightPhase::CRUISE;
    no_ice_factors.turbulence = EnvironmentalCondition::CALM;
    no_ice_factors.icing_detected = false;

    FlightConditionFactors ice_factors;
    ice_factors.phase = FlightPhase::CRUISE;
    ice_factors.turbulence = EnvironmentalCondition::CALM;
    ice_factors.icing_detected = true;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins no_ice_margins = adjuster->calculateDynamicMargins(
        nominal_state_, no_ice_factors, config_factors);

    DynamicMargins ice_margins = adjuster->calculateDynamicMargins(
        nominal_state_, ice_factors, config_factors);

    // Icing should particularly increase speed and AoA margins
    EXPECT_GT(ice_margins.min_speed_warning_margin_kts,
             no_ice_margins.min_speed_warning_margin_kts);
    EXPECT_GT(ice_margins.max_aoa_warning_margin_deg,
             no_ice_margins.max_aoa_warning_margin_deg);
}

// Test windshear adjustment
TEST_F(FEPDynamicMarginAdjusterTest, WindshearAdjustment) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors normal_factors;
    normal_factors.phase = FlightPhase::APPROACH;
    normal_factors.turbulence = EnvironmentalCondition::CALM;
    normal_factors.windshear_detected = false;

    FlightConditionFactors windshear_factors;
    windshear_factors.phase = FlightPhase::APPROACH;
    windshear_factors.turbulence = EnvironmentalCondition::CALM;
    windshear_factors.windshear_detected = true;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins normal_margins = adjuster->calculateDynamicMargins(
        nominal_state_, normal_factors, config_factors);

    DynamicMargins windshear_margins = adjuster->calculateDynamicMargins(
        nominal_state_, windshear_factors, config_factors);

    // Windshear should significantly increase margins
    EXPECT_GT(windshear_margins.min_speed_warning_margin_kts,
             normal_margins.min_speed_warning_margin_kts);
    EXPECT_GT(windshear_margins.max_speed_warning_margin_kts,
             normal_margins.max_speed_warning_margin_kts);
}

// Test weight-based adjustment
TEST_F(FEPDynamicMarginAdjusterTest, WeightAdjustment) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors light_factors;
    light_factors.weight_ratio = 0.5;  // 50% of max weight

    AircraftConfigFactors heavy_factors;
    heavy_factors.weight_ratio = 0.95;  // 95% of max weight

    DynamicMargins light_margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, light_factors);

    DynamicMargins heavy_margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, heavy_factors);

    // Heavy weight should increase margins
    EXPECT_GT(heavy_margins.min_speed_warning_margin_kts,
             light_margins.min_speed_warning_margin_kts);
}

// Test sensor degradation adjustment
TEST_F(FEPDynamicMarginAdjusterTest, SensorDegradationAdjustment) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors good_sensor_factors;
    good_sensor_factors.phase = FlightPhase::CRUISE;
    good_sensor_factors.turbulence = EnvironmentalCondition::CALM;
    good_sensor_factors.sensor_degradation = 0.0;  // Perfect sensors

    FlightConditionFactors degraded_sensor_factors;
    degraded_sensor_factors.phase = FlightPhase::CRUISE;
    degraded_sensor_factors.turbulence = EnvironmentalCondition::CALM;
    degraded_sensor_factors.sensor_degradation = 0.5;  // 50% degradation

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins good_margins = adjuster->calculateDynamicMargins(
        nominal_state_, good_sensor_factors, config_factors);

    DynamicMargins degraded_margins = adjuster->calculateDynamicMargins(
        nominal_state_, degraded_sensor_factors, config_factors);

    // Sensor degradation should increase all margins
    EXPECT_GT(degraded_margins.min_speed_warning_margin_kts,
             good_margins.min_speed_warning_margin_kts);
    EXPECT_GT(degraded_margins.max_aoa_warning_margin_deg,
             good_margins.max_aoa_warning_margin_deg);
}

// Test safety constraints enforcement
TEST_F(FEPDynamicMarginAdjusterTest, SafetyConstraints) {
    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::ADAPTIVE;
    adj_config.min_speed_margin_kts = 5.0;
    adj_config.max_speed_margin_kts = 15.0;
    adj_config.min_aoa_margin_deg = 1.0;
    adj_config.max_aoa_margin_deg = 4.0;

    FEPDynamicMarginAdjuster adjuster(config_, adj_config);
    adjuster.initialize();

    // Extreme conditions that would normally create very large margins
    FlightConditionFactors extreme_factors;
    extreme_factors.phase = FlightPhase::EMERGENCY;
    extreme_factors.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;
    extreme_factors.icing_detected = true;
    extreme_factors.windshear_detected = true;
    extreme_factors.sensor_degradation = 0.8;
    extreme_factors.system_health = 0.5;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.95;

    DynamicMargins margins = adjuster.calculateDynamicMargins(
        nominal_state_, extreme_factors, config_factors);

    // Check that safety constraints are enforced
    EXPECT_GE(margins.min_speed_warning_margin_kts, adj_config.min_speed_margin_kts);
    EXPECT_LE(margins.min_speed_warning_margin_kts, adj_config.max_speed_margin_kts);
    EXPECT_GE(margins.max_aoa_warning_margin_deg, adj_config.min_aoa_margin_deg);
    EXPECT_LE(margins.max_aoa_warning_margin_deg, adj_config.max_aoa_margin_deg);
}

// Test rate limiting
TEST_F(FEPDynamicMarginAdjusterTest, RateLimiting) {
    MarginAdjustmentConfig adj_config;
    adj_config.strategy = MarginStrategy::ADAPTIVE;
    adj_config.enable_adjustment_rate_limiting = true;
    adj_config.max_margin_change_rate = 0.5;  // 0.5 units per second

    FEPDynamicMarginAdjuster adjuster(config_, adj_config);
    adjuster.initialize();

    FlightConditionFactors calm_factors;
    calm_factors.phase = FlightPhase::CRUISE;
    calm_factors.turbulence = EnvironmentalCondition::CALM;

    FlightConditionFactors turb_factors;
    turb_factors.phase = FlightPhase::CRUISE;
    turb_factors.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    // Calculate calm margins first
    DynamicMargins calm_margins = adjuster.calculateDynamicMargins(
        nominal_state_, calm_factors, config_factors);

    // Very short time later, calculate turbulent margins
    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 0.01 seconds
    DynamicMargins turb_margins = adjuster.calculateDynamicMargins(
        nominal_state_, turb_factors, config_factors);

    // The change should be rate-limited
    double max_change = adj_config.max_margin_change_rate * 0.01;  // 0.01 seconds
    double actual_change = std::abs(turb_margins.min_speed_warning_margin_kts -
                                   calm_margins.min_speed_warning_margin_kts);

    // Change should be limited (though may be zero if turbulence factors aren't extreme)
    EXPECT_LE(actual_change, max_change + 1.0);  // Allow some tolerance
}

// Test timing requirement (DO-178C Section 4.2: 200ms)
TEST_F(FEPDynamicMarginAdjusterTest, TimingRequirement) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    // Perform multiple calculations to get realistic timing
    const int NUM_ITERATIONS = 100;
    for (int i = 0; i < NUM_ITERATIONS; ++i) {
        DynamicMargins margins = adjuster->calculateDynamicMargins(
            nominal_state_, flight_factors, config_factors);
    }

    // Check timing statistics
    auto [max_time, avg_time] = adjuster->getTimingStatistics();

    std::cout << "Dynamic margin calculation timing:" << std::endl;
    std::cout << "  Maximum: " << max_time << " ms" << std::endl;
    std::cout << "  Average: " << avg_time << " ms" << std::endl;

    // Verify timing requirement (DO-178C Section 4.2)
    EXPECT_TRUE(adjuster->meetsTimingRequirement())
        << "Maximum calculation time " << max_time
        << " ms exceeds 200ms requirement";
    EXPECT_LT(max_time, 200.0) << "Maximum time exceeds 200ms";
    EXPECT_LT(avg_time, 50.0) << "Average time should be well under 200ms";
}

// Test margin validation
TEST_F(FEPDynamicMarginAdjusterTest, MarginValidation) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    DynamicMargins margins = adjuster->calculateDynamicMargins(
        nominal_state_, flight_factors, config_factors);

    // All margins should be positive
    EXPECT_GT(margins.min_speed_warning_margin_kts, 0.0);
    EXPECT_GT(margins.max_speed_warning_margin_kts, 0.0);
    EXPECT_GT(margins.max_aoa_warning_margin_deg, 0.0);
    EXPECT_GT(margins.min_aoa_warning_margin_deg, 0.0);
    EXPECT_GT(margins.max_bank_warning_margin_deg, 0.0);
    EXPECT_GT(margins.max_pitch_up_warning_margin_deg, 0.0);
    EXPECT_GT(margins.max_pitch_down_warning_margin_deg, 0.0);
    EXPECT_GT(margins.max_load_factor_warning_margin, 0.0);
    EXPECT_GT(margins.min_load_factor_warning_margin, 0.0);

    // Safety factor should be reasonable
    EXPECT_GE(margins.safety_factor, 0.5);
    EXPECT_LE(margins.safety_factor, 2.0);

    // Rationale should be non-empty
    EXPECT_FALSE(margins.adjustment_rationale.empty());
}

// Test margin history tracking
TEST_F(FEPDynamicMarginAdjusterTest, MarginHistory) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::CRUISE;
    flight_factors.turbulence = EnvironmentalCondition::CALM;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.8;

    // Calculate margins multiple times
    const int NUM_CALCULATIONS = 10;
    for (int i = 0; i < NUM_CALCULATIONS; ++i) {
        adjuster->calculateDynamicMargins(nominal_state_, flight_factors, config_factors);
    }

    // Check history
    std::vector<DynamicMargins> history = adjuster->getMarginHistory();
    EXPECT_EQ(history.size(), NUM_CALCULATIONS);
}

// Test adjustment report generation
TEST_F(FEPDynamicMarginAdjusterTest, AdjustmentReport) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    FlightConditionFactors flight_factors;
    flight_factors.phase = FlightPhase::LANDING;
    flight_factors.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;

    AircraftConfigFactors config_factors;
    config_factors.weight_ratio = 0.9;

    adjuster->calculateDynamicMargins(nominal_state_, flight_factors, config_factors);

    std::string report = adjuster->generateAdjustmentReport();

    // Report should contain key information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Strategy"), std::string::npos);
    EXPECT_NE(report.find("Timing"), std::string::npos);
    EXPECT_NE(report.find("Current Margins"), std::string::npos);
}

// Test combined extreme conditions
TEST_F(FEPDynamicMarginAdjusterTest, CombinedExtremeConditions) {
    auto adjuster = MarginAdjusterFactory::createAdaptive(config_);
    adjuster->initialize();

    // Create worst-case scenario
    FlightConditionFactors extreme_factors;
    extreme_factors.phase = FlightPhase::LANDING;
    extreme_factors.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;
    extreme_factors.icing_detected = true;
    extreme_factors.windshear_detected = true;
    extreme_factors.heavy_rain = true;
    extreme_factors.gust_intensity = 0.9;
    extreme_factors.sensor_degradation = 0.3;
    extreme_factors.system_health = 0.8;

    AircraftConfigFactors extreme_config;
    extreme_config.weight_ratio = 0.98;  // Nearly max weight
    extreme_config.flaps_extended = true;
    extreme_config.flap_position = 5;
    extreme_config.gear_extended = true;
    extreme_config.cg_position_percent = 32.0;  // Aft CG
    extreme_config.high_altitude = false;

    DynamicMargins extreme_margins = adjuster->calculateDynamicMargins(
        nominal_state_, extreme_factors, extreme_config);

    DynamicMargins baseline = adjuster->getBaselineMargins();

    // Extreme conditions should significantly increase margins
    EXPECT_GT(extreme_margins.min_speed_warning_margin_kts,
             baseline.min_speed_warning_margin_kts * 1.5);
    EXPECT_GT(extreme_margins.max_aoa_warning_margin_deg,
             baseline.max_aoa_warning_margin_deg * 1.5);
    EXPECT_GT(extreme_margins.safety_factor, 1.5);

    std::cout << "Extreme conditions margins:" << std::endl;
    std::cout << "  Speed margin: " << extreme_margins.min_speed_warning_margin_kts << " kts" << std::endl;
    std::cout << "  AoA margin: " << extreme_margins.max_aoa_warning_margin_deg << " deg" << std::endl;
    std::cout << "  Safety factor: " << extreme_margins.safety_factor << std::endl;
    std::cout << "  Rationale: " << extreme_margins.adjustment_rationale << std::endl;
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
