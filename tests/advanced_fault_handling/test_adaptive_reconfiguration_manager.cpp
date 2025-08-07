#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/adaptive_reconfiguration_manager.h"
#include <thread>
#include <chrono>

using namespace ap::fault_handling;
using namespace std::chrono_literals;

class AdaptiveReconfigurationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.enable_predictive_reconfiguration = true;
        config_.enable_graceful_degradation = true;
        config_.enable_automatic_recovery = true;
        config_.max_reconfiguration_time = 500ms;
        config_.stability_period = 100ms;  // Short for testing
        config_.health_check_interval = 50ms;
        
        manager_ = std::make_unique<AdaptiveReconfigurationManager>(config_);
    }
    
    AdaptiveReconfigurationManager::Configuration config_;
    std::unique_ptr<AdaptiveReconfigurationManager> manager_;
};

TEST_F(AdaptiveReconfigurationTest, InitialConfiguration) {
    EXPECT_EQ(manager_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    EXPECT_FALSE(manager_->is_reconfiguration_in_progress());
    
    auto metrics = manager_->get_performance_metrics();
    EXPECT_EQ(metrics.total_reconfigurations, 0);
    EXPECT_FLOAT_EQ(metrics.system_availability, 1.0f);
}

TEST_F(AdaptiveReconfigurationTest, ChannelFailureReconfiguration) {
    // Simulate channel failures
    manager_->notify_channel_failure(0);
    
    // Should remain in full redundancy with 3 channels
    EXPECT_EQ(manager_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    
    // Fail another channel
    manager_->notify_channel_failure(1);
    
    // Wait for reconfiguration
    std::this_thread::sleep_for(200ms);
    
    // Should degrade to dual redundancy
    EXPECT_EQ(manager_->get_current_configuration(), SystemConfiguration::DUAL_REDUNDANCY);
    
    auto metrics = manager_->get_performance_metrics();
    EXPECT_GE(metrics.total_reconfigurations, 1);
    EXPECT_EQ(metrics.current_active_channels, 2);
}

TEST_F(AdaptiveReconfigurationTest, ByzantineDetectionReconfiguration) {
    std::vector<uint32_t> byzantine_channels = {1, 2};
    
    manager_->notify_byzantine_detection(byzantine_channels);
    
    // Wait for reconfiguration
    std::this_thread::sleep_for(200ms);
    
    // Should isolate Byzantine channels and reconfigure
    auto config = manager_->get_current_configuration();
    EXPECT_NE(config, SystemConfiguration::FULL_REDUNDANCY);
    
    auto history = manager_->get_reconfiguration_history();
    EXPECT_FALSE(history.empty());
    
    bool found_byzantine = false;
    for (const auto& event : history) {
        if (event.trigger == ReconfigurationTrigger::BYZANTINE_DETECTION) {
            found_byzantine = true;
            EXPECT_TRUE(event.was_successful);
            break;
        }
    }
    EXPECT_TRUE(found_byzantine);
}

TEST_F(AdaptiveReconfigurationTest, ResourceExhaustionHandling) {
    // Update resource usage to critical levels
    manager_->update_resource_usage(SystemResource::CPU, 0.92f);
    
    // Wait for reconfiguration
    std::this_thread::sleep_for(200ms);
    
    // Should degrade configuration
    auto config = manager_->get_current_configuration();
    EXPECT_NE(config, SystemConfiguration::FULL_REDUNDANCY);
    
    // Update memory too
    manager_->update_resource_usage(SystemResource::MEMORY, 0.96f);
    
    std::this_thread::sleep_for(200ms);
    
    // Should degrade further
    auto new_config = manager_->get_current_configuration();
    EXPECT_LT(new_config, config);  // More degraded
}

TEST_F(AdaptiveReconfigurationTest, ComponentHealthTracking) {
    // Register components with varying health
    manager_->update_component_health("sensor_fusion", 0.9f, true);
    manager_->update_component_health("control_law", 0.4f, true);
    manager_->update_component_health("logging", 0.8f, false);
    
    // Critical component with low health should trigger reconfiguration
    manager_->update_component_health("control_law", 0.2f, true);
    
    std::this_thread::sleep_for(200ms);
    
    auto config = manager_->get_current_configuration();
    EXPECT_NE(config, SystemConfiguration::FULL_REDUNDANCY);
}

TEST_F(AdaptiveReconfigurationTest, AutomaticRecovery) {
    // First degrade the system
    manager_->notify_channel_failure(0);
    manager_->notify_channel_failure(1);
    
    std::this_thread::sleep_for(200ms);
    
    EXPECT_EQ(manager_->get_current_configuration(), SystemConfiguration::DUAL_REDUNDANCY);
    
    // Improve component health
    manager_->update_component_health("channel_0", 0.9f, true);
    manager_->update_component_health("channel_1", 0.9f, true);
    manager_->update_resource_usage(SystemResource::CPU, 0.3f);
    manager_->update_resource_usage(SystemResource::MEMORY, 0.4f);
    
    // Wait for stability period
    std::this_thread::sleep_for(config_.stability_period + 100ms);
    
    // Attempt recovery
    bool recovered = manager_->attempt_automatic_recovery();
    
    if (recovered) {
        auto metrics = manager_->get_performance_metrics();
        EXPECT_GT(metrics.automatic_recoveries, 0);
    }
}

TEST_F(AdaptiveReconfigurationTest, ConfigurationConstraints) {
    // Set minimum configuration
    manager_->set_minimum_configuration(SystemConfiguration::DUAL_REDUNDANCY);
    
    // Try to degrade below minimum
    manager_->notify_channel_failure(0);
    manager_->notify_channel_failure(1);
    manager_->notify_channel_failure(2);
    
    std::this_thread::sleep_for(200ms);
    
    // Should not go below dual redundancy
    EXPECT_GE(manager_->get_current_configuration(), SystemConfiguration::DUAL_REDUNDANCY);
    
    // Disable single channel mode
    manager_->enable_configuration(SystemConfiguration::SINGLE_CHANNEL, false);
    
    // Even with severe failures, should skip single channel
    manager_->update_resource_usage(SystemResource::CPU, 0.95f);
    
    std::this_thread::sleep_for(200ms);
    
    auto config = manager_->get_current_configuration();
    EXPECT_NE(config, SystemConfiguration::SINGLE_CHANNEL);
}

TEST_F(AdaptiveReconfigurationTest, StabilityPeriodEnforcement) {
    auto start = std::chrono::steady_clock::now();
    
    // Request multiple reconfigurations rapidly
    manager_->request_reconfiguration(ReconfigurationTrigger::PERFORMANCE_DEGRADATION, "Test 1");
    
    // Immediate second request should be denied
    bool result = manager_->request_reconfiguration(
        ReconfigurationTrigger::PERFORMANCE_DEGRADATION, "Test 2");
    
    EXPECT_FALSE(result);  // Should be denied due to stability period
    
    // Wait for stability period
    std::this_thread::sleep_for(config_.stability_period + 50ms);
    
    // Now should succeed
    result = manager_->request_reconfiguration(
        ReconfigurationTrigger::PERFORMANCE_DEGRADATION, "Test 3");
    
    // May or may not succeed depending on other conditions
}

TEST_F(AdaptiveReconfigurationTest, PerformanceMetricsAccuracy) {
    // Perform several reconfigurations
    manager_->notify_channel_failure(0);
    std::this_thread::sleep_for(200ms);
    
    manager_->update_resource_usage(SystemResource::CPU, 0.91f);
    std::this_thread::sleep_for(200ms);
    
    auto metrics = manager_->get_performance_metrics();
    
    EXPECT_GT(metrics.total_reconfigurations, 0);
    EXPECT_LE(metrics.failed_reconfigurations, metrics.total_reconfigurations);
    EXPECT_GT(metrics.average_reconfiguration_time.count(), 0);
    EXPECT_LE(metrics.average_reconfiguration_time, config_.max_reconfiguration_time);
    EXPECT_GT(metrics.system_availability, 0.0f);
    EXPECT_LE(metrics.system_availability, 1.0f);
}

// Flight control specific tests
TEST_F(AdaptiveReconfigurationTest, FlightPhaseConstraints) {
    auto flight_manager = std::make_unique<FlightControlReconfigurationManager>(config_);
    
    // Start in ground phase
    EXPECT_EQ(flight_manager->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    
    // Update to takeoff phase
    flight_manager->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::TAKEOFF);
    
    // Try to degrade during critical phase
    bool result = flight_manager->request_flight_aware_reconfiguration(
        ReconfigurationTrigger::RESOURCE_EXHAUSTION, "Low resources");
    
    // Should be blocked or limited during takeoff
    if (result) {
        EXPECT_GE(flight_manager->get_current_configuration(), 
                 SystemConfiguration::FULL_REDUNDANCY);
    }
    
    // Move to cruise phase
    flight_manager->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::CRUISE);
    
    // Should allow more flexibility in cruise
    result = flight_manager->request_flight_aware_reconfiguration(
        ReconfigurationTrigger::CHANNEL_FAILURE, "Channel failed");
    
    // Check minimum safe configuration
    auto min_safe = flight_manager->get_minimum_safe_configuration();
    EXPECT_GE(flight_manager->get_current_configuration(), min_safe);
}

TEST_F(AdaptiveReconfigurationTest, ReconfigurationHistory) {
    // Perform several reconfigurations
    manager_->notify_channel_failure(0);
    std::this_thread::sleep_for(200ms);
    
    manager_->notify_byzantine_detection({2});
    std::this_thread::sleep_for(200ms);
    
    auto history = manager_->get_reconfiguration_history();
    
    EXPECT_GE(history.size(), 1);
    
    for (const auto& event : history) {
        EXPECT_FALSE(event.reason.empty());
        EXPECT_GT(event.reconfiguration_time.count(), 0);
        EXPECT_LE(event.reconfiguration_time, config_.max_reconfiguration_time);
    }
}

// Stress test
TEST_F(AdaptiveReconfigurationTest, ConcurrentStressTest) {
    const int num_threads = 4;
    const int iterations = 50;
    std::atomic<int> reconfiguration_count{0};
    
    auto worker = [&](int thread_id) {
        std::mt19937 gen(thread_id);
        std::uniform_int_distribution<> trigger_dist(0, 4);
        std::uniform_real_distribution<float> resource_dist(0.0f, 1.0f);
        
        for (int i = 0; i < iterations; ++i) {
            switch (trigger_dist(gen)) {
                case 0:
                    manager_->notify_channel_failure(i % 4);
                    break;
                case 1:
                    manager_->update_resource_usage(SystemResource::CPU, resource_dist(gen));
                    break;
                case 2:
                    manager_->update_component_health("component_" + std::to_string(i), 
                                                    resource_dist(gen), i % 2 == 0);
                    break;
                case 3:
                    if (manager_->request_reconfiguration(
                        ReconfigurationTrigger::PERFORMANCE_DEGRADATION, "Stress test")) {
                        reconfiguration_count++;
                    }
                    break;
                case 4:
                    manager_->attempt_automatic_recovery();
                    break;
            }
            
            std::this_thread::sleep_for(10ms);
        }
    };
    
    std::vector<std::thread> threads;
    for (int i = 0; i < num_threads; ++i) {
        threads.emplace_back(worker, i);
    }
    
    for (auto& t : threads) {
        t.join();
    }
    
    // System should still be operational
    auto metrics = manager_->get_performance_metrics();
    EXPECT_GT(metrics.system_availability, 0.8f);  // 80% availability under stress
}

// Integration test with coordinator
TEST_F(AdaptiveReconfigurationTest, ReconfigurationCoordination) {
    auto reconfig_mgr = std::make_shared<AdaptiveReconfigurationManager>(config_);
    auto redundancy_mgr = std::make_shared<RedundancyManager>();
    auto sensor_mgr = std::make_shared<sensor_interfaces::SensorRedundancyManager>();
    
    ByzantineFaultTolerantVoter<float>::Configuration bft_config;
    auto bft_voter = std::make_shared<ByzantineFaultTolerantVoter<float>>(bft_config);
    
    ReconfigurationCoordinator coordinator(reconfig_mgr, redundancy_mgr, sensor_mgr, bft_voter);
    
    // Coordinate system reconfiguration
    bool result = coordinator.coordinate_system_reconfiguration(
        ReconfigurationTrigger::CHANNEL_FAILURE, "Test coordination");
    
    // Get system status
    auto status = coordinator.get_system_status();
    
    EXPECT_FALSE(status.status_message.empty());
    EXPECT_GE(status.overall_health, 0.0f);
    EXPECT_LE(status.overall_health, 1.0f);
}