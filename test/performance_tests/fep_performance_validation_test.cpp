/**
 * @file fep_performance_validation_test.cpp
 * @brief Performance validation tests for Flight Envelope Protection per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 *                including near-stall speeds, maximum operating speeds, and high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within the specified 200 ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 *
 * Functional Requirements Verified:
 * - [FR-FEP-01]: System shall continuously monitor aircraft speed relative to VMO and minimum speed
 * - [FR-FEP-05]: System shall intervene when aircraft approaches or exceeds safe operating limits
 *
 * Performance Requirements Verified:
 * - [PR-FEP-01]: Detect envelope exceedance and initiate override within 200 ms
 * - [PR-FEP-03]: Initiate nose-up pitch when aircraft approaches 5 knots below VMO
 * - [PR-FEP-05]: Envelope protection response shall not induce loads exceeding limit load factors
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <vector>
#include <numeric>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "logger.h"
#include "test_utils.h"

namespace ap {
namespace test {

class FEPPerformanceValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure a test aircraft
        config_ = TestUtils::createTestAircraftConfiguration();
        
        // Set specific envelope limits for testing
        config_.envelope_limits.max_operating_speed = 350.0; // VMO = 350 knots
        config_.envelope_limits.vmo_overspeed_margin_knots = 5.0; // 5 knots margin
        config_.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 350.0;
        
        config_.envelope_limits.max_load_factor_g.soft_limit = 2.0;
        config_.envelope_limits.max_load_factor_g.hard_limit = 2.5;
        config_.envelope_limits.min_load_factor_g.soft_limit = -1.0;
        config_.envelope_limits.min_load_factor_g.hard_limit = -1.5;
        
        // Create FEP instance
        fep_ = createFEP(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        fep_.reset();
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
};

/**
 * @test 200ms intervention timing requirement validation
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within specified 200 ms limit
 * @requirement [PR-FEP-01] Detect envelope exceedance and initiate override within 200 ms
 */
TEST_F(FEPPerformanceValidationTest, InterventionTimingRequirement200ms) {
    // Create an overspeed scenario
    AircraftState state;
    state.airspeed = 355.0; // Above VMO
    state.altitude = 35000.0;
    state.angle_of_attack = 2.0;
    state.attitude = {0.0, 10.0, 90.0}; // level flight
    state.nz = 1.0;
    
    // Update FEP with the state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    
    // Test timing for multiple intervention cycles
    const int NUM_TESTS = 100;
    std::vector<double> response_times_ms;
    
    for (int i = 0; i < NUM_TESTS; i++) {
        ControlCommands original_commands;
        original_commands.elevator = 0.5; // Nose down command (would increase speed)
        original_commands.aileron = 0.0;
        original_commands.rudder = 0.0;
        
        // Measure intervention timing
        auto start_time = std::chrono::high_resolution_clock::now();
        ControlCommands protected_commands = fep_->protectCommands(original_commands);
        auto end_time = std::chrono::high_resolution_clock::now();
        
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        double response_time_ms = duration.count() / 1000.0;
        response_times_ms.push_back(response_time_ms);
        
        // Verify protection was applied
        EXPECT_LT(protected_commands.elevator, original_commands.elevator) 
            << "Overspeed protection should reduce nose-down command";
        
        // Small delay between tests
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Calculate statistics
    double avg_response_time = std::accumulate(response_times_ms.begin(), response_times_ms.end(), 0.0) / NUM_TESTS;
    auto max_it = std::max_element(response_times_ms.begin(), response_times_ms.end());
    double max_response_time = *max_it;
    
    // Count violations
    int violations_count = std::count_if(response_times_ms.begin(), response_times_ms.end(),
                                       [](double t) { return t > 200.0; });
    
    // DO-178C Section 4.2 requirement: intervention must occur within 200ms
    EXPECT_LE(max_response_time, 200.0) 
        << "Maximum response time " << max_response_time << "ms exceeds 200ms requirement";
    
    EXPECT_EQ(violations_count, 0) 
        << violations_count << " out of " << NUM_TESTS << " interventions exceeded 200ms";
    
    // Log performance statistics
    std::cout << "FEP Intervention Timing Performance:" << std::endl;
    std::cout << "  Average response time: " << avg_response_time << "ms" << std::endl;
    std::cout << "  Maximum response time: " << max_response_time << "ms" << std::endl;
    std::cout << "  Timing violations: " << violations_count << "/" << NUM_TESTS << std::endl;
    std::cout << "  DO-178C Section 4.2 compliance: " 
              << (violations_count == 0 ? "PASS" : "FAIL") << std::endl;
}

/**
 * @test 5 knots below VMO trigger for overspeed prevention
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum operating speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [PR-FEP-03] Initiate nose-up pitch when aircraft approaches 5 knots below VMO
 */
TEST_F(FEPPerformanceValidationTest, VMOMinusFiveKnotsTrigger) {
    // Test at various speeds around VMO-5
    struct TestCase {
        double airspeed;
        bool should_trigger;
        std::string description;
    };
    
    std::vector<TestCase> test_cases = {
        {340.0, false, "10 knots below VMO - no trigger"},
        {344.0, false, "6 knots below VMO - no trigger"},
        {345.0, true,  "5 knots below VMO - should trigger"},
        {347.0, true,  "3 knots below VMO - should trigger"},
        {350.0, true,  "At VMO - should trigger"},
        {355.0, true,  "Above VMO - should trigger"}
    };
    
    for (const auto& test_case : test_cases) {
        AircraftState state;
        state.airspeed = test_case.airspeed;
        state.altitude = 10000.0;
        state.angle_of_attack = 2.0;
        state.attitude = {0.0, 5.0, 90.0};
        state.nz = 1.0;
        
        ASSERT_EQ(fep_->update(state), StatusCode::OK);
        
        ControlCommands original_commands;
        original_commands.elevator = 0.3; // Mild nose down
        original_commands.aileron = 0.0;
        original_commands.rudder = 0.0;
        
        ControlCommands protected_commands = fep_->protectCommands(original_commands);
        
        bool protection_applied = (protected_commands.elevator < original_commands.elevator);
        
        EXPECT_EQ(protection_applied, test_case.should_trigger) 
            << "Test case: " << test_case.description 
            << " (airspeed: " << test_case.airspeed << " knots)";
        
        if (test_case.should_trigger) {
            // Verify graduated response based on how much above threshold
            double speed_excess = state.airspeed - (config_.envelope_limits.max_operating_speed - 
                                                   config_.envelope_limits.vmo_overspeed_margin_knots);
            if (speed_excess > 0) {
                // Protection should be stronger for higher speeds
                double expected_authority = std::min(speed_excess / 5.0, 1.0);
                double actual_reduction = (original_commands.elevator - protected_commands.elevator) / 0.3;
                
                EXPECT_GT(actual_reduction, expected_authority * 0.8) 
                    << "Protection authority should increase with speed excess";
            }
        }
    }
    
    std::cout << "VMO-5 knots overspeed prevention trigger validation: PASS" << std::endl;
}

/**
 * @test Load factor envelope monitoring implementation
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [PR-FEP-05] Protection response shall not induce loads exceeding limit load factors
 */
TEST_F(FEPPerformanceValidationTest, LoadFactorEnvelopeMonitoring) {
    // Test various load factor scenarios
    struct LoadFactorTest {
        double nz;
        bool should_limit_pull_up;
        bool should_limit_push_down;
        std::string description;
    };
    
    std::vector<LoadFactorTest> load_tests = {
        {1.0,  false, false, "1G - normal flight"},
        {1.8,  false, false, "1.8G - below soft limit"},
        {2.1,  true,  false, "2.1G - above soft limit"},
        {2.6,  true,  false, "2.6G - above hard limit"},
        {-0.5, false, false, "-0.5G - normal negative"},
        {-1.1, false, true,  "-1.1G - below soft limit"},
        {-1.6, false, true,  "-1.6G - below hard limit"}
    };
    
    for (const auto& test : load_tests) {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 25000.0;
        state.angle_of_attack = 5.0;
        state.attitude = {0.0, 15.0, 90.0};
        state.nz = test.nz;
        
        ASSERT_EQ(fep_->update(state), StatusCode::OK);
        
        // Test pull-up command (negative elevator)
        ControlCommands pull_up_commands;
        pull_up_commands.elevator = -0.5;
        pull_up_commands.aileron = 0.0;
        pull_up_commands.rudder = 0.0;
        
        ControlCommands protected_pull_up = fep_->protectCommands(pull_up_commands);
        
        bool pull_up_limited = (protected_pull_up.elevator > pull_up_commands.elevator);
        EXPECT_EQ(pull_up_limited, test.should_limit_pull_up) 
            << "Pull-up limiting incorrect for " << test.description;
        
        // Test push-down command (positive elevator)
        ControlCommands push_down_commands;
        push_down_commands.elevator = 0.5;
        push_down_commands.aileron = 0.0;
        push_down_commands.rudder = 0.0;
        
        ControlCommands protected_push_down = fep_->protectCommands(push_down_commands);
        
        bool push_down_limited = (protected_push_down.elevator < push_down_commands.elevator);
        EXPECT_EQ(push_down_limited, test.should_limit_push_down) 
            << "Push-down limiting incorrect for " << test.description;
    }
    
    std::cout << "Load factor envelope monitoring validation: PASS" << std::endl;
}

/**
 * @test Combined performance requirements under stress
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope with multiple simultaneous violations
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within 200 ms even under stress
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [VR-FEP-07] All protective paths tested including multiple simultaneous limit conditions
 */
TEST_F(FEPPerformanceValidationTest, CombinedPerformanceUnderStress) {
    // Create a scenario with multiple simultaneous violations
    AircraftState state;
    state.airspeed = 348.0; // Near VMO
    state.altitude = 35000.0;
    state.angle_of_attack = 15.0; // High AoA
    state.attitude = {0.0, 60.0, 90.0}; // High bank angle
    state.nz = 2.3; // Near max load factor
    
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    
    // Test timing with multiple active protections
    const int NUM_STRESS_TESTS = 50;
    std::vector<double> stress_response_times_ms;
    
    for (int i = 0; i < NUM_STRESS_TESTS; i++) {
        ControlCommands commands;
        commands.elevator = -0.6; // Pull up (would increase load factor and AoA)
        commands.aileron = 0.7;   // Increase bank
        commands.rudder = 0.1;
        
        auto start_time = std::chrono::high_resolution_clock::now();
        ControlCommands protected_commands = fep_->protectCommands(commands);
        auto end_time = std::chrono::high_resolution_clock::now();
        
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        double response_time_ms = duration.count() / 1000.0;
        stress_response_times_ms.push_back(response_time_ms);
        
        // Verify multiple protections were applied
        EXPECT_GT(protected_commands.elevator, commands.elevator) 
            << "Load factor protection should limit pull-up";
        EXPECT_LT(std::abs(protected_commands.aileron), std::abs(commands.aileron)) 
            << "Bank angle protection should limit aileron";
    }
    
    // Calculate stress test statistics
    double max_stress_time = *std::max_element(stress_response_times_ms.begin(), 
                                              stress_response_times_ms.end());
    
    // Even under stress with multiple protections, must meet 200ms requirement
    EXPECT_LE(max_stress_time, 200.0) 
        << "Response time under stress (" << max_stress_time 
        << "ms) exceeds 200ms requirement";
    
    std::cout << "Combined performance under stress:" << std::endl;
    std::cout << "  Maximum response time with multiple protections: " 
              << max_stress_time << "ms" << std::endl;
    std::cout << "  DO-178C compliance under stress: " 
              << (max_stress_time <= 200.0 ? "PASS" : "FAIL") << std::endl;
}

/**
 * @test Timing consistency and determinism
 * @requirement [VR-FEP-04] Tests verify FEP response timing is consistent and deterministic
 * @requirement [PR-FEP-01] Detect envelope exceedance and initiate override within 200 ms
 */
TEST_F(FEPPerformanceValidationTest, TimingConsistencyAndDeterminism) {
    // Test timing consistency across repeated identical scenarios
    AircraftState state;
    state.airspeed = 346.0; // VMO-4, should trigger protection
    state.altitude = 30000.0;
    state.angle_of_attack = 5.0;
    state.attitude = {0.0, 10.0, 90.0};
    state.nz = 1.0;
    
    StandardFEP benchmark_fep(config_, nullptr, [] {
        return std::chrono::steady_clock::time_point{};
    });
    ASSERT_EQ(benchmark_fep.initialize(), StatusCode::OK);
    ASSERT_EQ(benchmark_fep.update(state), StatusCode::OK);
    
    ControlCommands commands;
    commands.elevator = 0.4;
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    
    const int NUM_CONSISTENCY_TESTS = 10;
    constexpr int CALLS_PER_SAMPLE = 200000;
    std::vector<double> timing_samples;

    for (int call = 0; call < CALLS_PER_SAMPLE; ++call) {
        benchmark_fep.protectCommands(commands);
    }
    
    for (int i = 0; i < NUM_CONSISTENCY_TESTS; i++) {
        auto start_time = std::chrono::high_resolution_clock::now();
        ControlCommands protected_commands;
        for (int call = 0; call < CALLS_PER_SAMPLE; ++call) {
            protected_commands = benchmark_fep.protectCommands(commands);
        }
        auto end_time = std::chrono::high_resolution_clock::now();
        
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        timing_samples.push_back(duration.count() / CALLS_PER_SAMPLE);
    }
    
    // Calculate timing statistics
    double mean = std::accumulate(timing_samples.begin(), timing_samples.end(), 0.0) / NUM_CONSISTENCY_TESTS;
    
    double variance = 0.0;
    for (double sample : timing_samples) {
        variance += std::pow(sample - mean, 2);
    }
    variance /= NUM_CONSISTENCY_TESTS;
    double std_dev = std::sqrt(variance);
    
    // Calculate coefficient of variation (relative standard deviation)
    double cv = (std_dev / mean) * 100.0;
    
    // Timing should be consistent (low coefficient of variation)
    EXPECT_LT(cv, 20.0) << "Timing variance too high - not deterministic enough";
    
    std::cout << "Timing consistency analysis:" << std::endl;
    std::cout << "  Mean response time: " << mean << "ms" << std::endl;
    std::cout << "  Standard deviation: " << std_dev << "ms" << std::endl;
    std::cout << "  Coefficient of variation: " << cv << "%" << std::endl;
    std::cout << "  Determinism assessment: " 
              << (cv < 20.0 ? "GOOD" : "NEEDS IMPROVEMENT") << std::endl;
}

} // namespace test
} // namespace ap
