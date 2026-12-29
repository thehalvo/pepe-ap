/**
 * @file stick_pusher_pitch_reduction_rate_validation_test.cpp
 * @brief Unit tests validating stick pusher achieves 2 deg/sec pitch reduction rate
 *
 * This test file validates PR-SP-04: "The stick pusher shall command pitch reduction
 * sufficient to decrease angle-of-attack by at least 2 degrees per second from
 * approach-to-stall condition."
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-04]: Tests shall verify stick pusher commands reduce angle-of-attack by
 *              at least 2 degrees per second from approach-to-stall condition
 * - [VR-SP-01]: Simulator and flight tests shall induce near-stall flight conditions
 *              and verify timely warnings and stick pusher behavior
 *
 * Performance Requirements Verified:
 * - [PR-SP-04]: Stick pusher shall command pitch reduction of at least 2 deg/sec
 * - [PR-SP-03]: Stick pusher activation within 1 second of sustained critical AoA
 *
 * Safety Requirements Verified:
 * - [SR-SP-01]: Stall Protection logic shall be DO-178C DAL A
 * - [SR-SP-02]: System shall achieve DO-178C MC/DC coverage
 *
 * DAL: A (catastrophic failure condition)
 */

#include <gtest/gtest.h>
#include "stall_protection.h"
#include "stick_pusher_pitch_reduction_rate_validator.h"
#include "actuator_interface.h"
#include "certification.h"
#include "../../../test/test_utils.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

namespace ap {
namespace test {

TEST(StickPusherPitchReductionRateMeasurementTest, IncludesFlatAndRisingAoAIntervals) {
    using Validator = StickPusherPitchReductionRateValidator;

    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(5);
    RecordProperty("requirements", "VR-SP-04 PR-SP-04");
    const double aoa_values[] = {16.0, 14.0, 14.0, 15.0, 7.0};
    const int elapsed_seconds[] = {0, 1, 3, 4, 5};
    std::vector<Validator::PitchRateSample> samples;
    for (size_t i = 0; i < 5; ++i) {
        Validator::PitchRateSample sample{};
        sample.timestamp = start + std::chrono::seconds(elapsed_seconds[i]);
        sample.aoa_deg = aoa_values[i];
        sample.pusher_active = i < 4;
        samples.push_back(sample);
    }

    const double rate = Validator::calculateAoAReductionRate(samples);
    EXPECT_DOUBLE_EQ(rate, 1.8);
    EXPECT_FALSE(Validator::meetsMinimumAoAReductionRate(rate));
}

TEST(StickPusherPitchReductionRateMeasurementTest, EnforcesStrictTwoDegreeBoundary) {
    using Validator = StickPusherPitchReductionRateValidator;

    const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    Validator::PitchRateSample first{};
    first.timestamp = start;
    first.aoa_deg = 10.0;
    first.pusher_active = true;

    auto below = first;
    below.timestamp = start + std::chrono::seconds(1);
    below.aoa_deg = 8.001;
    const double below_rate = Validator::calculateAoAReductionRate({first, below});
    EXPECT_NEAR(below_rate, 1.999, 1.0e-12);
    EXPECT_FALSE(Validator::meetsMinimumAoAReductionRate(below_rate));

    auto at_requirement = first;
    at_requirement.timestamp = start + std::chrono::seconds(1);
    at_requirement.aoa_deg = 8.0;
    const double threshold_rate =
        Validator::calculateAoAReductionRate({first, at_requirement});
    EXPECT_DOUBLE_EQ(threshold_rate, 2.0);
    EXPECT_TRUE(Validator::meetsMinimumAoAReductionRate(threshold_rate));
}

TEST(StickPusherPitchReductionRateMeasurementTest, StatisticsIncludeZeroAndNegativeRates) {
    using Validator = StickPusherPitchReductionRateValidator;
    std::vector<Validator::ValidationResult> results(3);
    results[0].average_aoa_reduction_rate = 0.0;
    results[1].average_aoa_reduction_rate = -1.0;
    results[2].average_aoa_reduction_rate = 2.0;

    const auto stats = Validator::calculateStatistics(results);

    EXPECT_DOUBLE_EQ(stats.min_achieved_rate, -1.0);
    EXPECT_DOUBLE_EQ(stats.max_achieved_rate, 2.0);
    EXPECT_DOUBLE_EQ(stats.average_achieved_rate, 1.0 / 3.0);
}

/**
 * @brief Test fixture for stick pusher pitch reduction rate validation
 */
class StickPusherPitchReductionRateValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard test aircraft configuration
        config_ = TestUtils::createTestAircraftConfiguration();

        // Create SPS instance
        sps_ = createSPS(config_, nullptr);
        sps_->initialize();

        // Create pitch reduction rate validator
        validator_ = createPitchReductionRateValidator(config_);
        validator_->setVerboseLogging(false);
    }

    void TearDown() override {
        sps_.reset();
        validator_.reset();
    }

    /**
     * @brief Create aircraft state at approach-to-stall condition
     * @param aoa_margin Margin to stall in degrees (positive means before stall)
     * @return Aircraft state
     */
    AircraftState createApproachToStallState(double aoa_margin) {
        AircraftState state = TestUtils::createTestAircraftState();
        state.angle_of_attack = config_.stall_params.base_stall_aoa_deg - aoa_margin;
        state.airspeed = 120.0;
        state.altitude = 5000.0;
        state.attitude.pitch = state.angle_of_attack - 2.0;
        state.pitch_rate = 0.0;
        state.flap_position_deg = 0.0;
        state.gear_down = false;
        state.on_ground = false;

        // Ensure sensors are valid
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
        state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
        state.sensor_status.any_aoa_valid = true;
        state.sensor_status.all_aoa_invalid = false;
        state.sensor_status.airspeed_primary_valid = true;
        state.sensor_status.any_airspeed_valid = true;

        return state;
    }

    /**
     * @brief Activate stick pusher by driving into stall condition
     * @param state Aircraft state to modify
     */
    void activateStickPusher(AircraftState& state) {
        // Increase AoA beyond stall threshold
        state.angle_of_attack = config_.stall_params.base_stall_aoa_deg + 2.0;

        // Update multiple times to trigger stick pusher
        for (int i = 0; i < 20; ++i) {
            sps_->update(state);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        ASSERT_TRUE(sps_->getStickPusherStatus().active)
            << "Stick pusher should be active at AoA = " << state.angle_of_attack;
    }

    /**
     * @brief Simulate pitch response and measure AoA reduction rate
     * @param initial_aoa Initial angle of attack
     * @param duration_sec Simulation duration
     * @return Measured AoA reduction rate in deg/sec
     */
    double measureAoAReductionRate(double initial_aoa, double duration_sec) {
        AircraftState state = createApproachToStallState(-2.0);  // Beyond stall
        state.angle_of_attack = initial_aoa;

        activateStickPusher(state);

        std::vector<double> aoa_history;
        std::vector<double> time_history;

        auto start_time = std::chrono::steady_clock::now();
        double dt = 0.02;  // 50 Hz
        int num_steps = static_cast<int>(duration_sec / dt);

        for (int i = 0; i < num_steps; ++i) {
            aoa_history.push_back(state.angle_of_attack);
            double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start_time).count();
            time_history.push_back(elapsed);

            // Get protected commands
            ControlCommands commands;
            commands.elevator = 0.0;
            ControlCommands protected_commands = sps_->protectCommands(commands);

            // Simulate pitch response
            const double elevator_command = std::clamp(
                protected_commands.elevator,
                -1.0,
                1.0);
            const double pusher_force_command = std::clamp(
                sps_->getStickPusherStatus().force_command_normalized,
                0.0,
                1.0);
            double airspeed_factor = state.airspeed / 150.0;
            const double elevator_aoa_rate =
                -elevator_command * 3.0 * airspeed_factor;
            const double pusher_aoa_rate =
                -pusher_force_command * 4.5 * airspeed_factor;
            double aoa_rate = elevator_aoa_rate + pusher_aoa_rate;

            state.angle_of_attack += aoa_rate * dt;
            state.angle_of_attack = std::max(0.0, state.angle_of_attack);

            sps_->update(state);

            std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 100)));
        }

        // Calculate average reduction rate
        if (aoa_history.size() < 2) return 0.0;

        double initial = aoa_history.front();
        double final = aoa_history.back();
        double total_time = time_history.back() - time_history.front();

        return (initial - final) / total_time;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    std::unique_ptr<StickPusherPitchReductionRateValidator> validator_;
};

/**
 * @test Validate minimum 2 deg/sec pitch reduction rate requirement
 * @requirement [PR-SP-04] Stick pusher shall command pitch reduction of at least 2 deg/sec
 * @requirement [VR-SP-04] Tests shall verify stick pusher reduces AoA by at least 2 deg/sec
 */
TEST_F(StickPusherPitchReductionRateValidationTest, MinimumPitchReductionRateRequirement) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec minimum pitch reduction rate");

    // Create approach-to-stall condition
    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "PR-SP-04-Validation";
    condition.initial_aoa_deg = 16.0;  // Beyond stall
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = -1.0;   // Already in stall
    condition.airspeed_kts = 120.0;
    condition.altitude_ft = 5000.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    // Validate pitch reduction rate
    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    ASSERT_FALSE(result.samples.empty());
    EXPECT_GE(result.pusher_activation_time_ms, 20.0);
    EXPECT_LE(result.pusher_activation_time_ms, 1000.0);
    EXPECT_FALSE(sps_->getStickPusherStatus().active);
    const auto& first = result.samples.front();
    const auto& last = result.samples.back();
    const auto duration = std::chrono::duration<double>(last.timestamp - first.timestamp);
    EXPECT_NEAR(result.average_aoa_reduction_rate,
                (first.aoa_deg - last.aoa_deg) / duration.count(), 1e-9);

    // Print results for certification evidence
    std::cout << "PR-SP-04 Validation Results:" << std::endl;
    std::cout << "  Peak reduction rate: " << result.peak_pitch_reduction_rate << " deg/sec" << std::endl;
    std::cout << "  Average reduction rate: " << result.average_aoa_reduction_rate << " deg/sec" << std::endl;
    std::cout << "  Response time: " << result.response_time_ms << " ms" << std::endl;
    std::cout << "  Meets 2 deg/sec: " << (result.meets_2_deg_sec_requirement ? "YES" : "NO") << std::endl;

    // Verify requirement is met
    EXPECT_TRUE(result.meets_2_deg_sec_requirement)
        << "Stick pusher must achieve at least 2 deg/sec AoA reduction rate";
    EXPECT_TRUE(StickPusherPitchReductionRateValidator::meetsMinimumAoAReductionRate(
        result.average_aoa_reduction_rate))
        << "Average AoA reduction rate must meet PR-SP-04 requirement";
}

TEST_F(StickPusherPitchReductionRateValidationTest, RejectsPusherOnFirstCriticalSample) {
    RecordProperty("requirements", "PR-SP-03 PR-SP-04");
    class ImmediatePusher final : public StandardSPS {
    public:
        using StandardSPS::StandardSPS;
        StickPusherStatus getStickPusherStatus() const override {
            StickPusherStatus status;
            status.active = true;
            return status;
        }
    } sps(config_, nullptr);

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.initial_aoa_deg = condition.stall_aoa_deg + 1.0;
    const auto result = validator_->validateCondition(&sps, nullptr, condition);
    EXPECT_FALSE(result.overall_compliant);
    EXPECT_FALSE(result.meets_2_deg_sec_requirement);
    EXPECT_TRUE(result.samples.empty());
    ASSERT_EQ(result.failures.size(), 1U);
    EXPECT_NE(result.failures.front().find("first critical sample"), std::string::npos);
}

/**
 * @test Validate pitch reduction rate across standard approach-to-stall conditions
 * @requirement [VR-SP-04] Tests shall verify stick pusher reduces AoA across conditions
 */
TEST_F(StickPusherPitchReductionRateValidationTest, StandardConditionsValidation) {
    AP_TEST_REQUIREMENT_TRACE("VR-SP-04", "Validate pitch reduction rate across standard conditions");

    // Run validation across standard conditions
    auto stats = validator_->validateStandardConditions(sps_.get(), nullptr);

    // Print summary
    std::cout << "Standard Conditions Validation Summary:" << std::endl;
    std::cout << "  Total conditions: " << stats.total_conditions_tested << std::endl;
    std::cout << "  Passed: " << stats.conditions_passed << std::endl;
    std::cout << "  Failed: " << stats.conditions_failed << std::endl;
    std::cout << "  Pass rate: " << stats.pass_rate_percentage << "%" << std::endl;
    std::cout << "  Min rate: " << stats.min_achieved_rate << " deg/sec" << std::endl;
    std::cout << "  Max rate: " << stats.max_achieved_rate << " deg/sec" << std::endl;
    std::cout << "  Avg rate: " << stats.average_achieved_rate << " deg/sec" << std::endl;

    // All conditions must pass for certification
    EXPECT_EQ(stats.conditions_passed, stats.total_conditions_tested)
        << "All approach-to-stall conditions must meet 2 deg/sec requirement";
    EXPECT_GE(stats.min_achieved_rate,
              StickPusherPitchReductionRateValidator::MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC)
        << "Minimum achieved rate must meet 2 deg/sec";
}

/**
 * @test Validate pitch reduction rate in clean configuration
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec in clean config
 */
TEST_F(StickPusherPitchReductionRateValidationTest, CleanConfigurationPitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec in clean configuration");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "Clean-Config";
    condition.initial_aoa_deg = 15.5;
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = -0.5;
    condition.airspeed_kts = 130.0;
    condition.altitude_ft = 10000.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    EXPECT_TRUE(result.overall_compliant)
        << "Clean configuration must achieve compliant pitch reduction rate";
    EXPECT_GE(result.average_aoa_reduction_rate, 2.0)
        << "Clean config rate must meet 2 deg/sec";
}

/**
 * @test Validate pitch reduction rate in landing configuration
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec in landing config
 */
TEST_F(StickPusherPitchReductionRateValidationTest, LandingConfigurationPitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec in landing configuration");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "Landing-Config";
    condition.initial_aoa_deg = 11.0;
    condition.stall_aoa_deg = 10.5;
    condition.aoa_margin_deg = -0.5;
    condition.airspeed_kts = 130.0;
    condition.altitude_ft = 1000.0;
    condition.flap_position_deg = 30.0;
    condition.gear_extended = true;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    EXPECT_TRUE(result.overall_compliant)
        << "Landing configuration must achieve compliant pitch reduction rate";
    EXPECT_GE(result.average_aoa_reduction_rate, 2.0)
        << "Landing config rate must meet 2 deg/sec";
}

/**
 * @test Validate pitch reduction rate at high altitude
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec at high altitude
 */
TEST_F(StickPusherPitchReductionRateValidationTest, HighAltitudePitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec at high altitude");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "HighAlt-35000ft";
    condition.initial_aoa_deg = 15.5;
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = -0.5;
    condition.airspeed_kts = 200.0;  // Higher TAS at altitude
    condition.altitude_ft = 35000.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    EXPECT_TRUE(result.overall_compliant)
        << "High altitude must achieve compliant pitch reduction rate";
    EXPECT_GE(result.average_aoa_reduction_rate, 2.0)
        << "High altitude rate must meet 2 deg/sec";
}

/**
 * @test Validate pitch reduction rate with bank angle
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec with bank angle
 */
TEST_F(StickPusherPitchReductionRateValidationTest, BankAnglePitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec with 30 degree bank");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "Bank30deg";
    // Load factor reduces effective stall AoA
    double load_factor = 1.0 / std::cos(30.0 * M_PI / 180.0);
    condition.initial_aoa_deg = 15.0 / load_factor + 0.5;
    condition.stall_aoa_deg = 15.0 / load_factor;
    condition.aoa_margin_deg = -0.5;
    condition.airspeed_kts = 130.0 * std::sqrt(load_factor);
    condition.altitude_ft = 5000.0;
    condition.bank_angle_deg = 30.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    EXPECT_TRUE(result.overall_compliant)
        << "Bank angle condition must achieve compliant pitch reduction rate";
}

/**
 * @test Validate response time to achieve target rate
 * @requirement [PR-SP-03] Stick pusher activation within 1 second
 */
TEST_F(StickPusherPitchReductionRateValidationTest, ResponseTimeValidation) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-03", "Validate response time to achieve target rate");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "ResponseTime-Test";
    condition.initial_aoa_deg = 16.0;
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = -1.0;
    condition.airspeed_kts = 120.0;
    condition.altitude_ft = 5000.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    std::cout << "Response Time Validation:" << std::endl;
    std::cout << "  Response time: " << result.response_time_ms << " ms" << std::endl;
    std::cout << "  Time to 90% rate: " << result.time_to_90_percent_rate_ms << " ms" << std::endl;
    std::cout << "  Meets requirement: " << (result.meets_response_time ? "YES" : "NO") << std::endl;

    EXPECT_TRUE(result.meets_response_time)
        << "Response time must be within allowed limit";
    EXPECT_LE(result.response_time_ms,
              StickPusherPitchReductionRateValidator::MAX_RESPONSE_TIME_MS)
        << "Response time must not exceed maximum";
}

/**
 * @test Validate sustained rate duration
 * @requirement [PR-SP-04] Sustained pitch reduction rate
 */
TEST_F(StickPusherPitchReductionRateValidationTest, SustainedRateDurationValidation) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate sustained rate duration");

    validator_->setTestDuration(5.0);  // 5 second test

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "SustainedRate-Test";
    condition.initial_aoa_deg = 17.0;  // Well beyond stall
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = -2.0;
    condition.airspeed_kts = 115.0;
    condition.altitude_ft = 5000.0;
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    std::cout << "Sustained Rate Validation:" << std::endl;
    std::cout << "  Sustained duration: " << result.sustained_rate_duration_sec << " sec" << std::endl;
    std::cout << "  Meets requirement: " << (result.meets_sustained_duration ? "YES" : "NO") << std::endl;

    EXPECT_TRUE(result.meets_sustained_duration)
        << "Sustained rate duration must meet minimum requirement";
    EXPECT_GE(result.sustained_rate_duration_sec,
              StickPusherPitchReductionRateValidator::MIN_SUSTAINED_DURATION_SEC)
        << "Sustained duration must meet minimum";
}

/**
 * @test Validate pitch reduction rate at different weights
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec across weight range
 */
TEST_F(StickPusherPitchReductionRateValidationTest, WeightRangePitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec across weight range");

    std::vector<std::pair<double, std::string>> weights = {
        {100000.0, "Light-OEW"},
        {160000.0, "Medium"},
        {200000.0, "Heavy-MTOW"}
    };

    for (const auto& [weight, name] : weights) {
        StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
        condition.condition_name = name;
        condition.initial_aoa_deg = 15.5;
        condition.stall_aoa_deg = 15.0;
        condition.aoa_margin_deg = -0.5;
        condition.airspeed_kts = 120.0 + (weight - 100000.0) / 10000.0;
        condition.altitude_ft = 5000.0;
        condition.weight_lbs = weight;
        condition.flap_position_deg = 0.0;
        condition.gear_extended = false;

        auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

        std::cout << name << " weight: " << result.average_aoa_reduction_rate << " deg/sec" << std::endl;

        EXPECT_TRUE(result.meets_2_deg_sec_requirement)
            << "Weight " << name << " must achieve 2 deg/sec rate";
    }
}

/**
 * @test Validate pitch reduction rate at different CG positions
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec across CG range
 */
TEST_F(StickPusherPitchReductionRateValidationTest, CGRangePitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec across CG range");

    std::vector<std::pair<double, std::string>> cg_positions = {
        {0.15, "Forward-15MAC"},
        {0.25, "Mid-25MAC"},
        {0.35, "Aft-35MAC"}
    };

    for (const auto& [cg, name] : cg_positions) {
        StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
        condition.condition_name = name;
        condition.initial_aoa_deg = 15.5;
        condition.stall_aoa_deg = 15.0;
        condition.aoa_margin_deg = -0.5;
        condition.airspeed_kts = 125.0;
        condition.altitude_ft = 5000.0;
        condition.cg_position_mac = cg;
        condition.flap_position_deg = 0.0;
        condition.gear_extended = false;

        auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

        std::cout << name << " CG: " << result.average_aoa_reduction_rate << " deg/sec" << std::endl;

        EXPECT_TRUE(result.meets_2_deg_sec_requirement)
            << "CG " << name << " must achieve 2 deg/sec rate";
    }
}

/**
 * @test Validate pitch reduction rate with dynamic entry (increasing pitch rate)
 * @requirement [PR-SP-04] Stick pusher 2 deg/sec with dynamic stall entry
 */
TEST_F(StickPusherPitchReductionRateValidationTest, DynamicStallEntryPitchReductionRate) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Validate 2 deg/sec with dynamic stall entry");

    StickPusherPitchReductionRateValidator::ApproachToStallCondition condition;
    condition.condition_name = "DynamicEntry";
    condition.initial_aoa_deg = 14.5;
    condition.stall_aoa_deg = 15.0;
    condition.aoa_margin_deg = 0.5;
    condition.airspeed_kts = 130.0;
    condition.altitude_ft = 5000.0;
    condition.pitch_rate_deg_sec = 5.0;  // Rapid pitch up
    condition.flap_position_deg = 0.0;
    condition.gear_extended = false;

    auto result = validator_->validateCondition(sps_.get(), nullptr, condition);

    std::cout << "Dynamic Entry: " << result.average_aoa_reduction_rate << " deg/sec" << std::endl;

    EXPECT_TRUE(result.meets_2_deg_sec_requirement)
        << "Dynamic stall entry must achieve 2 deg/sec rate";
}

/**
 * @test Generate certification report for PR-SP-04
 * @requirement [CR-DEL-01] Requirements traceability matrix
 */
TEST_F(StickPusherPitchReductionRateValidationTest, CertificationReportGeneration) {
    AP_TEST_REQUIREMENT_TRACE("CR-DEL-01", "Generate certification report for PR-SP-04");

    // Run full validation
    auto stats = validator_->validateStandardConditions(sps_.get(), nullptr);

    // Generate certification report
    std::string report = validator_->generateCertificationReport(stats);

    // Print report for certification evidence
    std::cout << "\n" << report << std::endl;

    // Verify report contains required sections
    EXPECT_TRUE(report.find("PR-SP-04") != std::string::npos)
        << "Report must reference PR-SP-04";
    EXPECT_TRUE(report.find("2 degrees per second") != std::string::npos ||
                report.find("2 deg") != std::string::npos)
        << "Report must mention 2 deg/sec requirement";
    EXPECT_TRUE(report.find("CERTIFICATION") != std::string::npos)
        << "Report must include certification status";
}

/**
 * @test Validate configuration sweep for PR-SP-04
 * @requirement [VR-SP-05] Tests shall verify stall protection across configurations
 */
TEST_F(StickPusherPitchReductionRateValidationTest, ConfigurationSweepValidation) {
    AP_TEST_REQUIREMENT_TRACE("VR-SP-05", "Validate pitch reduction rate across configurations");

    auto conditions = StickPusherPitchReductionRateValidator::createConfigurationConditions();

    auto stats = validator_->validateCustomConditions(sps_.get(), nullptr, conditions);

    std::cout << "Configuration Sweep Results:" << std::endl;
    std::cout << "  Configurations tested: " << stats.total_conditions_tested << std::endl;
    std::cout << "  All passed: " << (stats.conditions_passed == stats.total_conditions_tested ? "YES" : "NO") << std::endl;
    std::cout << "  Min rate: " << stats.min_achieved_rate << " deg/sec" << std::endl;

    // All configurations must pass
    EXPECT_EQ(stats.conditions_passed, stats.total_conditions_tested)
        << "All configurations must achieve 2 deg/sec rate";
}

/**
 * @test Validate altitude sweep for PR-SP-04
 * @requirement [VR-SP-04] Validate across flight envelope
 */
TEST_F(StickPusherPitchReductionRateValidationTest, AltitudeSweepValidation) {
    AP_TEST_REQUIREMENT_TRACE("VR-SP-04", "Validate pitch reduction rate across altitudes");

    std::vector<double> altitudes = {0, 5000, 10000, 20000, 35000, 41000};
    auto conditions = StickPusherPitchReductionRateValidator::createAltitudeSweepConditions(altitudes);

    auto stats = validator_->validateCustomConditions(sps_.get(), nullptr, conditions);

    std::cout << "Altitude Sweep Results:" << std::endl;
    for (const auto& result : stats.all_results) {
        std::cout << "  " << result.test_condition.condition_name << ": "
                  << result.average_aoa_reduction_rate << " deg/sec "
                  << (result.meets_2_deg_sec_requirement ? "PASS" : "FAIL") << std::endl;
    }

    EXPECT_EQ(stats.conditions_passed, stats.total_conditions_tested)
        << "All altitudes must achieve 2 deg/sec rate";
}

/**
 * @test Validate bank angle sweep for PR-SP-04
 * @requirement [VR-SP-04] Validate across bank angles
 */
TEST_F(StickPusherPitchReductionRateValidationTest, BankAngleSweepValidation) {
    AP_TEST_REQUIREMENT_TRACE("VR-SP-04", "Validate pitch reduction rate across bank angles");

    std::vector<double> bank_angles = {0, 15, 30, 45};
    auto conditions = StickPusherPitchReductionRateValidator::createBankAngleSweepConditions(bank_angles);

    auto stats = validator_->validateCustomConditions(sps_.get(), nullptr, conditions);

    std::cout << "Bank Angle Sweep Results:" << std::endl;
    for (const auto& result : stats.all_results) {
        std::cout << "  " << result.test_condition.condition_name << ": "
                  << result.average_aoa_reduction_rate << " deg/sec "
                  << (result.meets_2_deg_sec_requirement ? "PASS" : "FAIL") << std::endl;
    }

    EXPECT_EQ(stats.conditions_passed, stats.total_conditions_tested)
        << "All bank angles must achieve 2 deg/sec rate";
}

/**
 * @test Verify overall certification compliance for PR-SP-04
 * @requirement [PR-SP-04] Complete certification validation
 */
TEST_F(StickPusherPitchReductionRateValidationTest, OverallCertificationCompliance) {
    AP_TEST_REQUIREMENT_TRACE("PR-SP-04", "Verify overall certification compliance");

    auto stats = validator_->validateStandardConditions(sps_.get(), nullptr);

    std::cout << "\n=== PR-SP-04 CERTIFICATION COMPLIANCE SUMMARY ===" << std::endl;
    std::cout << "Rate Compliance: " << stats.rate_compliance_percentage << "%" << std::endl;
    std::cout << "Timing Compliance: " << stats.timing_compliance_percentage << "%" << std::endl;
    std::cout << "Sustained Compliance: " << stats.sustained_compliance_percentage << "%" << std::endl;
    std::cout << "Overall Status: " << stats.certification_status << std::endl;
    std::cout << "================================================\n" << std::endl;

    // Certification requires 100% compliance
    EXPECT_TRUE(stats.meets_certification_requirements)
        << "System must meet all PR-SP-04 certification requirements";
    EXPECT_EQ(stats.rate_compliance_percentage, 100.0)
        << "Rate compliance must be 100%";
    EXPECT_EQ(stats.timing_compliance_percentage, 100.0)
        << "Timing compliance must be 100%";
}

} // namespace test
} // namespace ap
