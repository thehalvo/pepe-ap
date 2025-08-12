#include <gtest/gtest.h>
#include "flight_envelope_calculator.h"
#include "aircraft_configuration.h"
#include <cmath>

using namespace ap;

class FlightEnvelopeCalculatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a test aircraft configuration
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        config_.mass_kg = 65000.0;  // 65 tonnes
        config_.wing_area_m2 = 125.0;
        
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
    
    // Aft CG should reduce stall AoA
    EXPECT_LT(limits_aft.max_aoa, limits_fwd.max_aoa);
    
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
    
    // Check that stick shaker activates before stall
    EXPECT_LT(limits.stick_shaker_aoa, limits.max_aoa);
    EXPECT_LT(limits.stick_pusher_aoa, limits.max_aoa);
    
    // Check proper ordering
    EXPECT_LT(limits.stick_shaker_aoa, limits.stick_pusher_aoa);
    
    // Check minimum speed has proper margin above stall
    double margin = limits.min_speed / limits.vstall_current;
    EXPECT_NEAR(1.3, margin, 0.05);  // Should be approximately 1.3 * Vs
}

TEST_F(FlightEnvelopeCalculatorTest, LimitValidation) {
    // Test with extreme values to trigger validation
    state_.weight_kg = 1000.0;  // Unrealistically light
    auto limits = calculator_->calculateLimits(state_);
    
    // Should still return valid limits (validation should catch this)
    EXPECT_GT(limits.min_speed, 0.0);
    EXPECT_GT(limits.max_speed, limits.min_speed);
}

// Test custom flap configurations
TEST_F(FlightEnvelopeCalculatorTest, CustomFlapConfigurations) {
    std::vector<FlapConfiguration> custom_flaps = {
        {0.0,  340.0, 200.0, 1.0,  1.0,  "UP"},
        {10.0, 250.0, 160.0, 1.3,  1.2,  "10"},
        {20.0, 210.0, 140.0, 1.5,  1.4,  "20"},
        {35.0, 180.0, 130.0, 1.8,  1.7,  "FULL"}
    };
    
    calculator_->setFlapConfigurations(custom_flaps);
    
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