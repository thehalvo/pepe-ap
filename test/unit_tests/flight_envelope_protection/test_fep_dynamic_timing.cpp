#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "fep_delivery_timing_test_support.h"
#include "flight_envelope_calculator.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <cmath>
#include <vector>
#include <numeric>
#include <limits>
#include <algorithm>

using namespace ap;

/**
 * @brief Test suite for DO-178C Section 4.2 timing compliance
 * 
 * Verifies that the Flight Envelope Protection system with dynamic
 * envelope calculation meets the 200ms intervention timing requirement
 */
class FEPDynamicTimingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        config_.mass_kg = 65000.0;
        
        // Create FEP with dynamic envelope calculation
        fep_ = std::make_unique<StandardFEP>(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        path_ = std::make_unique<ap::test::FEPActuatorDeliveryTestRig>(config_);
        ASSERT_EQ(path_->initializationStatus(), StatusCode::OK);
        
        // Set up test states
        setupTestStates();
    }
    
    void setupTestStates() {
        // Normal cruise state
        normal_state_.airspeed = 250.0;
        normal_state_.altitude = 35000.0;
        normal_state_.angle_of_attack = 3.0;
        normal_state_.weight_kg = 65000.0;
        normal_state_.flap_position_deg = 0.0;
        normal_state_.mach_number = 0.78;
        normal_state_.center_of_gravity_pct = 25.0;
        
        // Near limit state (approaching VMO)
        near_limit_state_ = normal_state_;
        near_limit_state_.airspeed = 345.0;  // Near VMO
        
        // Exceeding limit state
        exceeding_state_ = normal_state_;
        exceeding_state_.airspeed = 360.0;  // Above VMO
        exceeding_state_.angle_of_attack = 15.0;  // High AoA
        
        // Complex state (multiple configurations)
        complex_state_ = normal_state_;
        complex_state_.flap_position_deg = 15.0;
        complex_state_.gear_extended = true;
        complex_state_.altitude = 5000.0;
        complex_state_.weight_kg = 75000.0;  // Heavy
        complex_state_.center_of_gravity_pct = 35.0;  // Aft CG
        complex_state_.attitude.roll = 25.0;  // Banked
    }
    
    double measureCycleMs(AircraftState state, ControlCommands commands) {
        commands.valid = true;
        state.timestamp = std::chrono::steady_clock::now();
        EXPECT_EQ(fep_->update(state), StatusCode::OK);
        const auto delivery = path_->send(*fep_, state, commands);
        EXPECT_EQ(delivery.actuator_status, StatusCode::OK);
        EXPECT_TRUE(delivery.accepted_surfaces_match);
        if (!delivery.accepted_surfaces_match) return std::numeric_limits<double>::infinity();

        // A cycle without a new intervention is only a throughput sample.
        const auto& token = delivery.token;
        if (token.limit_mask != 0U) {
            const auto evidence = fep_->getInterventionTimingEvidence();
            for (size_t i = 0; i < evidence.latest_by_limit.size(); ++i) {
                if (!(token.limit_mask & (1U << i))) continue;
                const auto& event = evidence.latest_by_limit[i];
                EXPECT_TRUE(event.delivered);
                EXPECT_EQ(event.event_id, token.event_ids[i]);
                EXPECT_EQ(event.delivered_at, delivery.accepted_at);
                EXPECT_LE(event.delivered_at - event.detected_at, std::chrono::milliseconds(200));
            }
        }
        return std::chrono::duration<double, std::milli>(delivery.accepted_at - state.timestamp).count();
    }

    std::unique_ptr<ap::test::FEPActuatorDeliveryTestRig> path_;
    AircraftConfiguration config_;
    std::unique_ptr<StandardFEP> fep_;
    AircraftState normal_state_;
    AircraftState near_limit_state_;
    AircraftState exceeding_state_;
    AircraftState complex_state_;
};

/**
 * @brief Test DO-178C Section 4.2 - 200ms intervention timing requirement
 */
TEST_F(FEPDynamicTimingTest, InterventionTimingRequirement) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01");
    ControlCommands commands;
    commands.elevator = -0.5;
    commands.pitch = 5.0;
    commands.roll = 10.0;
    commands.throttle = 0.8;
    
    const int iterations = 100;
    std::vector<double> timings_ms;
    
    // Test with various states
    std::vector<AircraftState> test_states = {
        normal_state_, near_limit_state_, exceeding_state_, complex_state_
    };
    
    for (const auto& state : test_states) {
        for (int i = 0; i < iterations; ++i) {
            timings_ms.push_back(measureCycleMs(state, commands));
        }
    }
    
    const auto evidence = fep_->getInterventionTimingEvidence();
    ASSERT_GT(evidence.delivered_events, 0U);
    EXPECT_EQ(evidence.timing_violations, 0U);
    EXPECT_LE(evidence.maximum_response_time_ms, evidence.budget_ms);

    // Calculate statistics
    double max_time = *std::max_element(timings_ms.begin(), timings_ms.end());
    double avg_time = std::accumulate(timings_ms.begin(), timings_ms.end(), 0.0) / timings_ms.size();
    
    // DO-178C Section 4.2: Maximum intervention time shall not exceed 200ms
    EXPECT_LE(max_time, 200.0) << "Maximum FEP intervention time exceeds 200ms requirement";
    
    // Typical operation should be much faster
    EXPECT_LT(avg_time, 20.0) << "Average FEP intervention time is too high";
    
    // Log performance metrics
    std::cout << "FEP Dynamic Timing Performance:" << std::endl;
    std::cout << "  Maximum time: " << max_time << " ms" << std::endl;
    std::cout << "  Average time: " << avg_time << " ms" << std::endl;
}

/**
 * @brief Test timing consistency across different envelope conditions
 */
TEST_F(FEPDynamicTimingTest, TimingConsistencyAcrossConditions) {
    ControlCommands commands;
    commands.pitch = 5.0;
    
    const int iterations = 50;
    
    // Test timing for each condition
    std::vector<std::pair<std::string, AircraftState>> conditions = {
        {"Normal", normal_state_},
        {"Near Limit", near_limit_state_},
        {"Exceeding", exceeding_state_},
        {"Complex Config", complex_state_}
    };
    
    for (const auto& [name, state] : conditions) {
        std::vector<double> timings_ms;
        
        for (int i = 0; i < iterations; ++i) {
            timings_ms.push_back(measureCycleMs(state, commands));
        }
        
        double max_time = *std::max_element(timings_ms.begin(), timings_ms.end());
        double min_time = *std::min_element(timings_ms.begin(), timings_ms.end());
        double variance = max_time - min_time;
        
        // Timing should be consistent (low variance)
        EXPECT_LT(variance, 10.0) << "High timing variance for condition: " << name;
        
        // All timings must meet requirement
        EXPECT_LE(max_time, 200.0) << "Timing violation for condition: " << name;
    }
}

/**
 * @brief Test timing with rapid state changes
 */
TEST_F(FEPDynamicTimingTest, RapidStateChangeTiming) {
    ControlCommands commands;
    const int iterations = 100;
    std::vector<double> timings_ms;
    
    // Simulate rapid state changes
    for (int i = 0; i < iterations; ++i) {
        AircraftState changing_state = normal_state_;
        
        // Vary parameters rapidly
        changing_state.airspeed = 200.0 + (i % 50) * 3.0;
        changing_state.altitude = 10000.0 + (i % 30) * 1000.0;
        changing_state.flap_position_deg = (i % 4) * 10.0;
        changing_state.weight_kg = 60000.0 + (i % 20) * 1000.0;
        
        timings_ms.push_back(measureCycleMs(changing_state, commands));
    }
    
    double max_time = *std::max_element(timings_ms.begin(), timings_ms.end());
    
    // Even with rapid changes, must meet timing requirement
    EXPECT_LE(max_time, 200.0) << "Timing violation during rapid state changes";
}

/**
 * @brief Test worst-case timing scenario
 */
TEST_F(FEPDynamicTimingTest, WorstCaseScenarioTiming) {
    // Set up worst-case scenario
    AircraftState worst_case = complex_state_;
    worst_case.airspeed = 355.0;  // Just above VMO
    worst_case.angle_of_attack = 16.0;  // Near stall
    worst_case.attitude.roll = 35.0;  // At bank limit
    worst_case.nx = 2.4;  // Near load factor limit
    
    ControlCommands aggressive_commands;
    aggressive_commands.pitch = 20.0;  // Large pitch command
    aggressive_commands.roll = 30.0;   // Large roll command
    aggressive_commands.throttle = 1.0;  // Full throttle
    
    const int iterations = 50;
    std::vector<double> timings_ms;
    
    for (int i = 0; i < iterations; ++i) {
        timings_ms.push_back(measureCycleMs(worst_case, aggressive_commands));
    }
    
    double max_time = *std::max_element(timings_ms.begin(), timings_ms.end());
    std::sort(timings_ms.begin(), timings_ms.end());
    double p95_time = timings_ms[static_cast<size_t>(iterations * 0.95)];
    
    // Must meet requirement even in worst case
    EXPECT_LE(max_time, 200.0) << "Worst-case timing exceeds 200ms requirement";
    EXPECT_LT(p95_time, 100.0) << "95th percentile timing is too high";
}

/**
 * @brief Verify timing statistics collection
 */
TEST_F(FEPDynamicTimingTest, TimingStatisticsCollection) {
    ControlCommands commands;
    
    // Reset timing statistics
    fep_->initialize();
    
    // Perform multiple protection cycles
    for (int i = 0; i < 10; ++i) {
        fep_->update(exceeding_state_);
        fep_->protectCommands(commands);
    }
    
    // Get timing compliance statistics
    auto [violations, total] = fep_->getTimingComplianceStats();
    
    // Protection calculations alone do not establish successful actuator delivery.
    EXPECT_EQ(0, violations) << "Timing violations detected";
    EXPECT_EQ(0, total) << "Computation cycles were counted as delivered interventions";
    EXPECT_EQ(0U, fep_->getInterventionTimingEvidence().delivered_events);
    EXPECT_TRUE(std::isnan(fep_->getLastResponseTimeMs()));
}

/**
 * @brief Test dynamic envelope calculation performance
 */
TEST_F(FEPDynamicTimingTest, DynamicEnvelopeCalculationPerformance) {
    FlightEnvelopeCalculator calculator(config_);
    calculator.initialize();
    
    const int iterations = 1000;
    auto start = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < iterations; ++i) {
        auto limits = calculator.calculateLimits(complex_state_);
    }
    
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    double avg_time_ms = duration.count() / 1000.0 / iterations;
    
    // Dynamic calculation should be fast enough for real-time use
    EXPECT_LT(avg_time_ms, 5.0) << "Dynamic envelope calculation too slow";
}
