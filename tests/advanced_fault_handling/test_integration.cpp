#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/byzantine_fault_tolerant_voter.h"
#include "../../src/advanced_fault_handling/adaptive_reconfiguration_manager.h"
#include "../../src/advanced_fault_handling/degraded_mode_operation.h"
#include "../../src/flight_control_computers/redundancy_management/redundancy_manager.h"
#include "../../src/sensor_interfaces_data_fusion/sensor_redundancy.h"
#include <thread>
#include <chrono>
#include <random>

using namespace ap::fault_handling;
using namespace std::chrono_literals;

class AdvancedFaultHandlingIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure Byzantine voter
        bft_config_.total_channels = 3;
        bft_config_.algorithm = ByzantineAlgorithm::CASTRO_LISKOV;
        bft_config_.consensus_timeout = 50ms;
        bft_voter_ = std::make_shared<ByzantineFaultTolerantVoter<float>>(bft_config_);
        
        // Configure adaptive reconfiguration
        reconfig_config_.enable_automatic_recovery = true;
        reconfig_config_.stability_period = 200ms;
        reconfig_mgr_ = std::make_shared<AdaptiveReconfigurationManager>(reconfig_config_);
        
        // Configure degraded modes
        degraded_config_.enable_automatic_degradation = true;
        degraded_config_.enable_progressive_degradation = true;
        degraded_mgr_ = std::make_shared<AutopilotDegradedModeManager>(degraded_config_);
        
        // Create coordinators
        setupCoordinators();
    }
    
    void setupCoordinators() {
        // Mock redundancy and sensor managers for testing
        redundancy_mgr_ = std::make_shared<RedundancyManager>();
        
        sensor_interfaces::SensorRedundancyManager::Configuration sensor_config;
        sensor_mgr_ = std::make_shared<sensor_interfaces::SensorRedundancyManager>(sensor_config);
        
        // Create reconfiguration coordinator
        reconfig_coordinator_ = std::make_unique<ReconfigurationCoordinator>(
            reconfig_mgr_, redundancy_mgr_, sensor_mgr_, bft_voter_);
        
        // Create degraded mode coordinator
        degraded_coordinator_ = std::make_unique<DegradedModeCoordinator>(
            degraded_mgr_, reconfig_mgr_);
    }
    
    // Component configurations
    ByzantineFaultTolerantVoter<float>::Configuration bft_config_;
    AdaptiveReconfigurationManager::Configuration reconfig_config_;
    DegradedModeOperationManager::Configuration degraded_config_;
    
    // Components
    std::shared_ptr<ByzantineFaultTolerantVoter<float>> bft_voter_;
    std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr_;
    std::shared_ptr<AutopilotDegradedModeManager> degraded_mgr_;
    std::shared_ptr<RedundancyManager> redundancy_mgr_;
    std::shared_ptr<sensor_interfaces::SensorRedundancyManager> sensor_mgr_;
    
    // Coordinators
    std::unique_ptr<ReconfigurationCoordinator> reconfig_coordinator_;
    std::unique_ptr<DegradedModeCoordinator> degraded_coordinator_;
};

TEST_F(AdvancedFaultHandlingIntegrationTest, ByzantineDetectionTriggersReconfiguration) {
    // Simulate Byzantine behavior in channel data
    std::vector<ChannelValue<float>> channel_values;
    auto now = std::chrono::steady_clock::now();
    
    // Two honest channels, one Byzantine
    channel_values.push_back({0, 50.0f, now, true, {}});
    channel_values.push_back({1, 50.0f, now, true, {}});
    channel_values.push_back({2, 999.9f, now, true, {}});  // Byzantine
    
    // Byzantine voting should detect the faulty channel
    auto consensus = bft_voter_->reach_consensus(channel_values);
    
    ASSERT_TRUE(consensus.has_value());
    EXPECT_EQ(consensus->byzantine_channels.size(), 1);
    EXPECT_EQ(consensus->byzantine_channels[0], 2);
    
    // Notify reconfiguration manager of Byzantine detection
    reconfig_mgr_->notify_byzantine_detection(consensus->byzantine_channels);
    
    // Wait for reconfiguration
    std::this_thread::sleep_for(300ms);
    
    // System should have reconfigured
    EXPECT_NE(reconfig_mgr_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    
    // Byzantine channel should be isolated
    EXPECT_EQ(bft_voter_->get_channel_state(2), ChannelState::CONFIRMED_BYZANTINE);
}

TEST_F(AdvancedFaultHandlingIntegrationTest, ProgressiveDegradationUnderLoad) {
    // Initial state
    EXPECT_EQ(reconfig_mgr_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    EXPECT_EQ(degraded_mgr_->get_current_mode(), DegradedMode::NORMAL_OPERATION);
    
    // Simulate increasing resource usage
    reconfig_mgr_->update_resource_usage(SystemResource::CPU, 0.75f);
    reconfig_mgr_->update_resource_usage(SystemResource::MEMORY, 0.82f);
    
    std::this_thread::sleep_for(300ms);
    
    // Should trigger degradation
    EXPECT_NE(degraded_mgr_->get_current_mode(), DegradedMode::NORMAL_OPERATION);
    
    // Further resource exhaustion
    reconfig_mgr_->update_resource_usage(SystemResource::CPU, 0.92f);
    
    std::this_thread::sleep_for(300ms);
    
    // Should degrade further
    auto degraded_status = degraded_coordinator_->get_degraded_status();
    EXPECT_LT(degraded_status.overall_performance_factor, 1.0f);
    EXPECT_FALSE(degraded_status.active_limitations.empty());
}

TEST_F(AdvancedFaultHandlingIntegrationTest, CoordinatedChannelFailureResponse) {
    // Simulate progressive channel failures
    reconfig_mgr_->notify_channel_failure(0);
    
    // First failure shouldn't cause major changes
    EXPECT_EQ(reconfig_mgr_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    
    // Second failure
    reconfig_mgr_->notify_channel_failure(1);
    
    // Coordinate system response
    bool result = reconfig_coordinator_->coordinate_system_reconfiguration(
        ReconfigurationTrigger::CHANNEL_FAILURE, "Multiple channel failures");
    
    EXPECT_TRUE(result);
    
    // Check coordinated state
    auto system_status = reconfig_coordinator_->get_system_status();
    EXPECT_EQ(system_status.active_channels, 1);
    EXPECT_EQ(system_status.current_config, SystemConfiguration::SINGLE_CHANNEL);
    
    // Degraded mode should also be updated
    auto degraded_status = degraded_coordinator_->get_degraded_status();
    EXPECT_EQ(degraded_status.current_mode, DegradedMode::ESSENTIAL_FUNCTIONS_ONLY);
}

TEST_F(AdvancedFaultHandlingIntegrationTest, FlightPhaseAwareDegradation) {
    auto flight_reconfig = std::make_shared<FlightControlReconfigurationManager>(reconfig_config_);
    
    // Set critical flight phase
    flight_reconfig->update_flight_phase(
        FlightControlReconfigurationManager::FlightPhase::APPROACH);
    
    // Try to degrade during approach
    flight_reconfig->notify_channel_failure(0);
    
    bool allowed = flight_reconfig->request_flight_aware_reconfiguration(
        ReconfigurationTrigger::CHANNEL_FAILURE, "Channel failure during approach");
    
    // Should maintain minimum safe configuration for approach
    auto min_safe = flight_reconfig->get_minimum_safe_configuration();
    EXPECT_EQ(min_safe, SystemConfiguration::FULL_REDUNDANCY);
    
    if (allowed) {
        EXPECT_GE(flight_reconfig->get_current_configuration(), min_safe);
    }
}

TEST_F(AdvancedFaultHandlingIntegrationTest, AutomaticRecoveryScenario) {
    // First, degrade the system
    reconfig_mgr_->notify_channel_failure(0);
    reconfig_mgr_->update_resource_usage(SystemResource::CPU, 0.85f);
    
    // Trigger degradation
    degraded_coordinator_->coordinate_system_degradation(0.6f, {"channel_0"});
    
    std::this_thread::sleep_for(300ms);
    
    // Verify degraded state
    EXPECT_NE(reconfig_mgr_->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    EXPECT_NE(degraded_mgr_->get_current_mode(), DegradedMode::NORMAL_OPERATION);
    
    // Improve conditions
    reconfig_mgr_->update_component_health("channel_0", 0.95f, true);
    reconfig_mgr_->update_resource_usage(SystemResource::CPU, 0.4f);
    degraded_mgr_->update_function_health("pitch_control", 0.95f);
    degraded_mgr_->update_function_health("roll_control", 0.95f);
    
    // Wait for stability period
    std::this_thread::sleep_for(reconfig_config_.stability_period + 100ms);
    
    // Attempt coordinated recovery
    bool recovered = degraded_coordinator_->coordinate_degraded_recovery();
    
    if (recovered) {
        // Should have improved configuration
        auto final_status = reconfig_coordinator_->get_system_status();
        EXPECT_GT(final_status.overall_health, 0.8f);
    }
}

TEST_F(AdvancedFaultHandlingIntegrationTest, ComplexFailureScenario) {
    // Simulate complex failure with Byzantine behavior, resource exhaustion, and component failures
    
    // 1. Byzantine channel detection
    std::vector<ChannelValue<float>> byzantine_data;
    auto now = std::chrono::steady_clock::now();
    byzantine_data.push_back({0, 30.0f, now, true, {}});
    byzantine_data.push_back({1, 30.1f, now, true, {}});
    byzantine_data.push_back({2, 88.8f, now, true, {}});  // Byzantine
    
    auto consensus = bft_voter_->reach_consensus(byzantine_data);
    ASSERT_TRUE(consensus.has_value());
    
    reconfig_mgr_->notify_byzantine_detection(consensus->byzantine_channels);
    
    // 2. Resource exhaustion
    reconfig_mgr_->update_resource_usage(SystemResource::CPU, 0.88f);
    reconfig_mgr_->update_resource_usage(SystemResource::MEMORY, 0.91f);
    
    // 3. Component health degradation
    degraded_mgr_->update_function_health("navigation", 0.3f);
    degraded_mgr_->update_function_health("optimization", 0.2f);
    
    // 4. Additional channel failure
    reconfig_mgr_->notify_channel_failure(1);
    
    // Allow system to respond
    std::this_thread::sleep_for(500ms);
    
    // Verify coordinated response
    auto system_status = reconfig_coordinator_->get_system_status();
    auto degraded_status = degraded_coordinator_->get_degraded_status();
    
    // System should be in degraded but stable state
    EXPECT_TRUE(system_status.is_stable);
    EXPECT_GT(system_status.active_channels, 0);
    
    // Should have appropriate degraded mode
    EXPECT_NE(degraded_status.current_mode, DegradedMode::NORMAL_OPERATION);
    EXPECT_FALSE(degraded_status.pilot_advisory.empty());
    
    // Critical functions should still be available
    EXPECT_TRUE(degraded_mgr_->is_function_enabled("pitch_control"));
    EXPECT_TRUE(degraded_mgr_->is_function_enabled("roll_control"));
}

TEST_F(AdvancedFaultHandlingIntegrationTest, PerformanceUnderStress) {
    // Stress test with rapid changes
    const int duration_seconds = 2;
    const auto start_time = std::chrono::steady_clock::now();
    
    std::atomic<int> consensus_count{0};
    std::atomic<int> reconfig_count{0};
    std::atomic<int> mode_change_count{0};
    
    // Byzantine voting thread
    std::thread bft_thread([&]() {
        std::mt19937 gen(1);
        std::uniform_real_distribution<float> value_dist(0.0f, 100.0f);
        std::uniform_int_distribution<int> byzantine_dist(0, 10);
        
        while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(duration_seconds)) {
            std::vector<ChannelValue<float>> values;
            auto now = std::chrono::steady_clock::now();
            float base_value = value_dist(gen);
            
            for (uint32_t i = 0; i < 3; ++i) {
                float value = (i == 2 && byzantine_dist(gen) > 7) ? 
                    base_value + 50.0f : base_value;
                values.push_back({i, value, now, true, {}});
            }
            
            if (bft_voter_->reach_consensus(values).has_value()) {
                consensus_count++;
            }
            
            std::this_thread::sleep_for(10ms);
        }
    });
    
    // Reconfiguration thread
    std::thread reconfig_thread([&]() {
        std::mt19937 gen(2);
        std::uniform_real_distribution<float> resource_dist(0.3f, 0.95f);
        
        while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(duration_seconds)) {
            reconfig_mgr_->update_resource_usage(SystemResource::CPU, resource_dist(gen));
            
            if (resource_dist(gen) > 0.8f) {
                reconfig_count++;
            }
            
            std::this_thread::sleep_for(50ms);
        }
    });
    
    // Degraded mode thread
    std::thread degraded_thread([&]() {
        std::mt19937 gen(3);
        std::uniform_real_distribution<float> health_dist(0.2f, 1.0f);
        
        while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(duration_seconds)) {
            degraded_mgr_->update_function_health("navigation", health_dist(gen));
            
            auto old_mode = degraded_mgr_->get_current_mode();
            std::this_thread::sleep_for(100ms);
            
            if (degraded_mgr_->get_current_mode() != old_mode) {
                mode_change_count++;
            }
        }
    });
    
    // Join all threads
    bft_thread.join();
    reconfig_thread.join();
    degraded_thread.join();
    
    // Verify system performed well under stress
    EXPECT_GT(consensus_count, 100);  // Should achieve many consensuses
    EXPECT_LT(mode_change_count, 20);  // Shouldn't thrash modes
    
    // System should still be operational
    auto final_status = reconfig_coordinator_->get_system_status();
    EXPECT_TRUE(final_status.is_stable);
    EXPECT_GT(final_status.overall_health, 0.5f);
}

TEST_F(AdvancedFaultHandlingIntegrationTest, EndToEndFlightScenario) {
    // Simulate complete flight with various fault scenarios
    
    // Phase 1: Ground/Taxi
    auto flight_mgr = std::make_shared<FlightControlReconfigurationManager>(reconfig_config_);
    flight_mgr->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::GROUND);
    
    // Minor sensor issue on ground - should handle gracefully
    degraded_mgr_->update_function_health("optimization", 0.4f);
    
    // Phase 2: Takeoff - critical phase
    flight_mgr->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::TAKEOFF);
    
    // Byzantine detection during takeoff
    std::vector<ChannelValue<float>> takeoff_data;
    auto now = std::chrono::steady_clock::now();
    takeoff_data.push_back({0, 15.0f, now, true, {}});
    takeoff_data.push_back({1, 15.0f, now, true, {}});
    takeoff_data.push_back({2, 45.0f, now, true, {}});  // Byzantine
    
    auto consensus = bft_voter_->reach_consensus(takeoff_data);
    ASSERT_TRUE(consensus.has_value());
    
    // Should maintain full redundancy during takeoff despite Byzantine channel
    EXPECT_EQ(flight_mgr->get_current_configuration(), SystemConfiguration::FULL_REDUNDANCY);
    
    // Phase 3: Cruise - more flexibility
    flight_mgr->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::CRUISE);
    
    // Resource usage increases during cruise
    flight_mgr->update_resource_usage(SystemResource::CPU, 0.75f);
    
    // Can degrade in cruise if needed
    flight_mgr->request_flight_aware_reconfiguration(
        ReconfigurationTrigger::RESOURCE_EXHAUSTION, "High CPU in cruise");
    
    // Phase 4: Approach - critical again
    flight_mgr->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::APPROACH);
    
    // Try to recover for approach
    flight_mgr->update_component_health("channel_2", 0.9f, true);
    flight_mgr->update_resource_usage(SystemResource::CPU, 0.5f);
    
    std::this_thread::sleep_for(300ms);
    
    flight_mgr->attempt_automatic_recovery();
    
    // Should prioritize safety for approach
    auto approach_config = flight_mgr->get_current_configuration();
    EXPECT_GE(approach_config, flight_mgr->get_minimum_safe_configuration());
    
    // Verify approach handling
    bool approach_ok = degraded_mgr_->handle_approach_degradation();
    
    if (approach_config == SystemConfiguration::FULL_REDUNDANCY) {
        EXPECT_TRUE(approach_ok);
    }
}