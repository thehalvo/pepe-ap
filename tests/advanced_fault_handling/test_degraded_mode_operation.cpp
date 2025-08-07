#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/degraded_mode_operation.h"
#include <thread>
#include <chrono>

using namespace ap::fault_handling;
using namespace std::chrono_literals;

class DegradedModeTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.enable_automatic_degradation = true;
        config_.enable_progressive_degradation = true;
        config_.require_pilot_confirmation = false;  // For testing
        config_.min_update_rate_factor = 0.5f;
        config_.min_algorithm_complexity = 0.3f;
        config_.degraded_cpu_limit = 0.6f;
        config_.degraded_memory_limit = 0.7f;
        
        manager_ = std::make_unique<DegradedModeOperationManager>(config_);
        
        // Register test functions
        registerTestFunctions();
    }
    
    void registerTestFunctions() {
        manager_->register_function({
            "pitch_control",
            FunctionCategory::CRITICAL_FLIGHT_CONTROL,
            1, 0.15f, {}, false, std::nullopt
        });
        
        manager_->register_function({
            "roll_control",
            FunctionCategory::CRITICAL_FLIGHT_CONTROL,
            1, 0.15f, {}, false, std::nullopt
        });
        
        manager_->register_function({
            "stall_protection",
            FunctionCategory::ENVELOPE_PROTECTION,
            2, 0.10f, {"aoa_sensor"}, false, std::nullopt
        });
        
        manager_->register_function({
            "navigation",
            FunctionCategory::NAVIGATION,
            3, 0.12f, {"gps", "fms"}, true, "heading_hold"
        });
        
        manager_->register_function({
            "optimization",
            FunctionCategory::PERFORMANCE_OPTIMIZATION,
            4, 0.08f, {}, true, std::nullopt
        });
        
        manager_->register_function({
            "comfort_control",
            FunctionCategory::PASSENGER_COMFORT,
            5, 0.05f, {}, true, std::nullopt
        });
    }
    
    DegradedModeOperationManager::Configuration config_;
    std::unique_ptr<DegradedModeOperationManager> manager_;
};

TEST_F(DegradedModeTest, InitialNormalOperation) {
    EXPECT_EQ(manager_->get_current_mode(), DegradedMode::NORMAL_OPERATION);
    
    // All functions should be enabled
    EXPECT_TRUE(manager_->is_function_enabled("pitch_control"));
    EXPECT_TRUE(manager_->is_function_enabled("navigation"));
    EXPECT_TRUE(manager_->is_function_enabled("optimization"));
    
    // No performance scaling in normal mode
    EXPECT_FLOAT_EQ(manager_->get_performance_scaling_factor("pitch_control"), 1.0f);
}

TEST_F(DegradedModeTest, TransitionToReducedPerformance) {
    bool result = manager_->transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "System load high");
    
    EXPECT_TRUE(result);
    EXPECT_EQ(manager_->get_current_mode(), DegradedMode::REDUCED_PERFORMANCE);
    
    // Check disabled functions
    auto disabled = manager_->get_disabled_functions();
    
    // Performance optimization should be scaled back
    float perf_scaling = manager_->get_performance_scaling_factor("optimization");
    EXPECT_LT(perf_scaling, 1.0f);
    
    // Critical functions should remain at full performance
    EXPECT_TRUE(manager_->is_function_enabled("pitch_control"));
    EXPECT_TRUE(manager_->is_function_enabled("roll_control"));
}

TEST_F(DegradedModeTest, EssentialFunctionsOnly) {
    bool result = manager_->transition_to_degraded_mode(
        DegradedMode::ESSENTIAL_FUNCTIONS_ONLY, "Multiple failures");
    
    EXPECT_TRUE(result);
    
    // Only critical and safety functions enabled
    EXPECT_TRUE(manager_->is_function_enabled("pitch_control"));
    EXPECT_TRUE(manager_->is_function_enabled("stall_protection"));
    
    // Non-essential functions disabled
    EXPECT_FALSE(manager_->is_function_enabled("optimization"));
    EXPECT_FALSE(manager_->is_function_enabled("comfort_control"));
    
    // Navigation may be scaled back
    float nav_scaling = manager_->get_performance_scaling_factor("navigation");
    EXPECT_LE(nav_scaling, 0.5f);
}

TEST_F(DegradedModeTest, ManualReversionMode) {
    bool result = manager_->transition_to_degraded_mode(
        DegradedMode::MANUAL_REVERSION, "Critical system failure");
    
    EXPECT_TRUE(result);
    
    // Check pilot notification
    auto notification = manager_->get_pending_notification();
    ASSERT_TRUE(notification.has_value());
    EXPECT_EQ(notification->mode, DegradedMode::MANUAL_REVERSION);
    EXPECT_FALSE(notification->requires_acknowledgment);  // Immediate action
    EXPECT_FALSE(notification->message.empty());
    
    // Acknowledge notification
    manager_->acknowledge_notification();
    EXPECT_FALSE(manager_->get_pending_notification().has_value());
}

TEST_F(DegradedModeTest, FunctionHealthDegradation) {
    // Degrade navigation health
    manager_->update_function_health("navigation", 0.25f);
    
    // Should trigger automatic degradation
    std::this_thread::sleep_for(100ms);
    
    // Navigation should be disabled due to poor health
    EXPECT_FALSE(manager_->is_function_enabled("navigation"));
    
    auto metrics = manager_->get_metrics();
    EXPECT_GT(metrics.function_disable_counts["navigation"], 0);
}

TEST_F(DegradedModeTest, ResourceAllocation) {
    // Request resources for functions
    EXPECT_TRUE(manager_->request_resource_allocation("pitch_control", 0.15f));
    EXPECT_TRUE(manager_->request_resource_allocation("roll_control", 0.15f));
    
    float available = manager_->get_available_resources();
    EXPECT_FLOAT_EQ(available, 0.7f);  // 1.0 - 0.15 - 0.15
    
    // Try to allocate more than available
    EXPECT_FALSE(manager_->request_resource_allocation("big_function", 0.8f));
    
    // Release resources
    manager_->release_resources("pitch_control");
    available = manager_->get_available_resources();
    EXPECT_FLOAT_EQ(available, 0.85f);
}

TEST_F(DegradedModeTest, ProgressiveDegradation) {
    // Transition to reduced performance
    manager_->transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "Initial degradation");
    
    // Resource exhaustion should disable low priority functions
    float high_usage = 0.9f;
    manager_->request_resource_allocation("high_usage_func", high_usage);
    
    // Low priority functions should be disabled
    auto disabled = manager_->get_disabled_functions();
    
    bool found_low_priority = false;
    for (const auto& func : disabled) {
        if (func == "comfort_control" || func == "optimization") {
            found_low_priority = true;
            break;
        }
    }
    EXPECT_TRUE(found_low_priority);
}

TEST_F(DegradedModeTest, ModeRecommendation) {
    // Test various scenarios
    std::vector<std::string> no_failures;
    auto mode = manager_->recommend_degraded_mode(0.9f, 0.8f, no_failures);
    EXPECT_EQ(mode, DegradedMode::NORMAL_OPERATION);
    
    // Low health
    mode = manager_->recommend_degraded_mode(0.4f, 0.5f, no_failures);
    EXPECT_EQ(mode, DegradedMode::ESSENTIAL_FUNCTIONS_ONLY);
    
    // Critical failures
    std::vector<std::string> critical_failures = {"pitch_control", "roll_control"};
    mode = manager_->recommend_degraded_mode(0.7f, 0.7f, critical_failures);
    EXPECT_EQ(mode, DegradedMode::MANUAL_REVERSION);
    
    // Navigation failure
    std::vector<std::string> nav_failure = {"navigation"};
    mode = manager_->recommend_degraded_mode(0.8f, 0.8f, nav_failure);
    EXPECT_EQ(mode, DegradedMode::HOLD_PATTERN);
}

TEST_F(DegradedModeTest, AdjustedCycleTime) {
    // Normal mode - nominal cycle time
    auto cycle_time = manager_->get_adjusted_cycle_time("pitch_control");
    EXPECT_EQ(cycle_time, 20ms);  // Default from mode definition
    
    // Degraded mode - slower cycle time
    manager_->transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "Test");
    
    cycle_time = manager_->get_adjusted_cycle_time("pitch_control");
    EXPECT_GT(cycle_time, 20ms);  // Should be slower
}

TEST_F(DegradedModeTest, RecoveryAttempt) {
    // First degrade
    manager_->transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "Test degradation");
    
    // Immediately can't exit
    EXPECT_FALSE(manager_->can_exit_degraded_mode());
    
    // Wait for stability
    std::this_thread::sleep_for(100ms);
    
    // Improve health scores
    manager_->update_function_health("pitch_control", 0.95f);
    manager_->update_function_health("roll_control", 0.95f);
    manager_->update_function_health("stall_protection", 0.9f);
    
    // Release resources to improve availability
    manager_->release_resources("optimization");
    
    // Now should be able to recover
    bool can_exit = manager_->can_exit_degraded_mode();
    
    if (can_exit) {
        bool improved = manager_->attempt_mode_improvement();
        EXPECT_TRUE(improved);
        
        auto metrics = manager_->get_metrics();
        EXPECT_GT(metrics.successful_recoveries, 0);
    }
}

TEST_F(DegradedModeTest, PerformanceMetrics) {
    // Perform several mode transitions
    manager_->transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "Test 1");
    
    std::this_thread::sleep_for(50ms);
    
    manager_->transition_to_degraded_mode(
        DegradedMode::ESSENTIAL_FUNCTIONS_ONLY, "Test 2");
    
    std::this_thread::sleep_for(50ms);
    
    manager_->transition_to_degraded_mode(
        DegradedMode::NORMAL_OPERATION, "Recovery");
    
    auto metrics = manager_->get_metrics();
    
    EXPECT_EQ(metrics.total_degradations, 3);
    EXPECT_GT(metrics.total_time_degraded.count(), 0);
    EXPECT_GT(metrics.mode_entry_counts[DegradedMode::REDUCED_PERFORMANCE], 0);
    EXPECT_GT(metrics.average_performance_factor, 0.0f);
    EXPECT_LE(metrics.average_performance_factor, 1.0f);
}

// Autopilot-specific degraded mode tests
TEST_F(DegradedModeTest, AutopilotDegradedModes) {
    auto ap_manager = std::make_unique<AutopilotDegradedModeManager>(config_);
    
    // Configure degraded altitude hold
    ap_manager->configure_altitude_hold_degraded();
    
    // Check that optimizations are disabled
    EXPECT_FLOAT_EQ(ap_manager->get_performance_scaling_factor("wind_compensation"), 0.0f);
    
    // Configure degraded heading hold
    ap_manager->configure_heading_hold_degraded();
    
    // FMS coupling should be disabled
    EXPECT_FALSE(ap_manager->is_function_enabled("fms_coupling"));
}

TEST_F(DegradedModeTest, ApproachModeDegradation) {
    auto ap_manager = std::make_unique<AutopilotDegradedModeManager>(config_);
    
    // In normal mode, approach should be available
    bool approach_available = ap_manager->handle_approach_degradation();
    EXPECT_TRUE(approach_available);
    
    // Degrade to essential functions
    ap_manager->transition_to_degraded_mode(
        DegradedMode::ESSENTIAL_FUNCTIONS_ONLY, "System degraded");
    
    // Approach should not be available
    approach_available = ap_manager->handle_approach_degradation();
    EXPECT_FALSE(approach_available);
    
    // Autoland should definitely not be available
    bool autoland_available = ap_manager->handle_autoland_degradation();
    EXPECT_FALSE(autoland_available);
}

// Performance adapter tests
TEST_F(DegradedModeTest, PerformanceAdaptation) {
    // Test control algorithm simplification
    float full_output = 10.0f;
    float simplified = DegradedModePerformanceAdapter::simplify_control_algorithm(
        full_output, 0.5f);
    EXPECT_FLOAT_EQ(simplified, 5.0f);
    
    // Test update rate adaptation
    auto nominal_rate = 20ms;
    auto adapted_rate = DegradedModePerformanceAdapter::adapt_update_rate(
        nominal_rate, 0.5f);
    EXPECT_EQ(adapted_rate, 40ms);  // Doubled period = half rate
    
    // Test sensor fusion complexity reduction
    uint32_t active_sensors = 10;
    DegradedModePerformanceAdapter::reduce_sensor_fusion_complexity(
        active_sensors, 0.3f);
    EXPECT_EQ(active_sensors, 3);  // 30% of 10
    
    // Test control law degradation
    auto degraded_law = DegradedModePerformanceAdapter::degrade_control_law(
        1.0f, 0.1f, 0.01f, 0.3f);
    
    EXPECT_FLOAT_EQ(degraded_law.proportional_gain, 0.3f);
    EXPECT_TRUE(degraded_law.disable_integral);
    EXPECT_TRUE(degraded_law.disable_derivative);
    EXPECT_LT(degraded_law.output_limit, 1.0f);
}

// Stress test for concurrent operations
TEST_F(DegradedModeTest, ConcurrentModeTransitions) {
    const int num_threads = 4;
    const int iterations = 20;
    std::atomic<int> success_count{0};
    
    auto worker = [&](int thread_id) {
        std::mt19937 gen(thread_id);
        std::uniform_int_distribution<> mode_dist(0, 3);
        
        for (int i = 0; i < iterations; ++i) {
            DegradedMode target_mode;
            switch (mode_dist(gen)) {
                case 0:
                    target_mode = DegradedMode::NORMAL_OPERATION;
                    break;
                case 1:
                    target_mode = DegradedMode::REDUCED_PERFORMANCE;
                    break;
                case 2:
                    target_mode = DegradedMode::ESSENTIAL_FUNCTIONS_ONLY;
                    break;
                case 3:
                    target_mode = DegradedMode::HOLD_PATTERN;
                    break;
            }
            
            if (manager_->transition_to_degraded_mode(target_mode, "Stress test")) {
                success_count++;
            }
            
            // Random function health updates
            std::uniform_real_distribution<float> health_dist(0.0f, 1.0f);
            manager_->update_function_health("navigation", health_dist(gen));
            
            std::this_thread::sleep_for(5ms);
        }
    };
    
    std::vector<std::thread> threads;
    for (int i = 0; i < num_threads; ++i) {
        threads.emplace_back(worker, i);
    }
    
    for (auto& t : threads) {
        t.join();
    }
    
    // Should have reasonable success rate
    EXPECT_GT(success_count, num_threads * iterations / 4);
    
    // System should still be consistent
    auto active = manager_->get_active_functions();
    auto disabled = manager_->get_disabled_functions();
    
    // No function should be both active and disabled
    for (const auto& func : active) {
        EXPECT_EQ(std::find(disabled.begin(), disabled.end(), func), disabled.end());
    }
}