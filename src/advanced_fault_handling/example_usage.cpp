/**
 * Example usage of Advanced Fault Handling components
 * Demonstrates Byzantine fault tolerance, adaptive reconfiguration, and degraded modes
 */

#include "byzantine_fault_tolerant_voter.h"
#include "adaptive_reconfiguration_manager.h"
#include "degraded_mode_operation.h"
#include "../logger.h"
#include <iostream>
#include <thread>
#include <chrono>

using namespace ap::fault_handling;
using namespace std::chrono_literals;

// Example 1: Byzantine Fault Tolerant Voting for Flight Control
void example_byzantine_voting() {
    std::cout << "\n=== Byzantine Fault Tolerant Voting Example ===" << std::endl;
    
    // Configure BFT voter for flight control data
    ByzantineFaultTolerantVoter<float>::Configuration config;
    config.total_channels = 4;  // Quad-redundant system
    config.min_channels_for_operation = 2;
    config.algorithm = ByzantineAlgorithm::CASTRO_LISKOV;  // Fast path optimization
    config.consensus_timeout = 50ms;  // Tight deadline for flight control
    
    ByzantineFaultTolerantVoter<float> altitude_voter(config);
    
    // Simulate altitude sensor readings from 4 channels
    std::vector<ChannelValue<float>> altitude_readings;
    auto now = std::chrono::steady_clock::now();
    
    // Three channels agree, one is Byzantine
    altitude_readings.push_back({0, 5000.0f, now, true, {}});  // Channel 0: 5000 ft
    altitude_readings.push_back({1, 5000.5f, now, true, {}});  // Channel 1: 5000.5 ft
    altitude_readings.push_back({2, 4999.8f, now, true, {}});  // Channel 2: 4999.8 ft
    altitude_readings.push_back({3, 8888.8f, now, true, {}});  // Channel 3: Byzantine!
    
    // Reach consensus
    auto result = altitude_voter.reach_consensus(altitude_readings);
    
    if (result.has_value()) {
        std::cout << "Consensus reached!" << std::endl;
        std::cout << "  Agreed altitude: " << result->agreed_value << " ft" << std::endl;
        std::cout << "  Agreeing channels: " << result->agreeing_channels.size() << std::endl;
        std::cout << "  Byzantine channels detected: " << result->byzantine_channels.size() << std::endl;
        std::cout << "  Confidence factor: " << result->confidence_factor << std::endl;
        
        // Mark Byzantine channel for isolation
        if (!result->byzantine_channels.empty()) {
            for (uint32_t channel : result->byzantine_channels) {
                altitude_voter.mark_channel_byzantine(channel);
                std::cout << "  Channel " << channel << " marked as Byzantine" << std::endl;
            }
        }
    }
}

// Example 2: Flight Control Byzantine Voting with Safety Override
void example_flight_control_voting() {
    std::cout << "\n=== Flight Control Byzantine Voting Example ===" << std::endl;
    
    FlightControlByzantineVoter fc_voter;
    
    // Simulate flight control commands from 3 channels
    std::vector<ChannelValue<FlightControlByzantineVoter::FlightControlData>> commands;
    auto now = std::chrono::steady_clock::now();
    
    // Normal commands from 2 channels, dangerous from 1
    FlightControlByzantineVoter::FlightControlData normal_cmd{
        10.0f,   // pitch: 10 degrees
        5.0f,    // roll: 5 degrees
        0.0f,    // yaw: 0 degrees
        0.7f,    // throttle: 70%
        1,       // mode: altitude hold
        true     // autopilot engaged
    };
    
    FlightControlByzantineVoter::FlightControlData dangerous_cmd{
        50.0f,   // pitch: 50 degrees (excessive!)
        75.0f,   // roll: 75 degrees (excessive!)
        0.0f,    // yaw: 0 degrees
        1.2f,    // throttle: 120% (impossible!)
        1,       // mode: altitude hold
        true     // autopilot engaged
    };
    
    commands.push_back({0, normal_cmd, now, true, {}});
    commands.push_back({1, normal_cmd, now, true, {}});
    commands.push_back({2, dangerous_cmd, now, true, {}});
    
    auto result = fc_voter.reach_flight_consensus(commands);
    
    std::cout << "Flight control consensus:" << std::endl;
    std::cout << "  Pitch command: " << result.agreed_commands.pitch_command << " degrees" << std::endl;
    std::cout << "  Roll command: " << result.agreed_commands.roll_command << " degrees" << std::endl;
    std::cout << "  Throttle: " << result.agreed_commands.throttle_command * 100 << "%" << std::endl;
    
    if (result.safety_override_triggered) {
        std::cout << "  SAFETY OVERRIDE: " << result.safety_reason << std::endl;
    }
}

// Example 3: Adaptive Reconfiguration Manager
void example_adaptive_reconfiguration() {
    std::cout << "\n=== Adaptive Reconfiguration Example ===" << std::endl;
    
    AdaptiveReconfigurationManager::Configuration config;
    config.enable_automatic_recovery = true;
    config.stability_period = 2s;
    config.cpu_critical_threshold = 0.9f;
    
    AdaptiveReconfigurationManager reconfig_mgr(config);
    
    std::cout << "Initial configuration: " << 
        static_cast<int>(reconfig_mgr.get_current_configuration()) << std::endl;
    
    // Simulate channel failures
    std::cout << "\nSimulating channel failures..." << std::endl;
    reconfig_mgr.notify_channel_failure(0);
    std::cout << "  Channel 0 failed" << std::endl;
    
    reconfig_mgr.notify_channel_failure(1);
    std::cout << "  Channel 1 failed" << std::endl;
    
    // Allow reconfiguration
    std::this_thread::sleep_for(500ms);
    
    std::cout << "New configuration: " << 
        static_cast<int>(reconfig_mgr.get_current_configuration()) << std::endl;
    
    // Simulate resource exhaustion
    std::cout << "\nSimulating resource exhaustion..." << std::endl;
    reconfig_mgr.update_resource_usage(SystemResource::CPU, 0.92f);
    std::cout << "  CPU usage: 92%" << std::endl;
    
    std::this_thread::sleep_for(500ms);
    
    std::cout << "Configuration after resource exhaustion: " << 
        static_cast<int>(reconfig_mgr.get_current_configuration()) << std::endl;
    
    // Show metrics
    auto metrics = reconfig_mgr.get_performance_metrics();
    std::cout << "\nReconfiguration metrics:" << std::endl;
    std::cout << "  Total reconfigurations: " << metrics.total_reconfigurations << std::endl;
    std::cout << "  Successful: " << metrics.successful_reconfigurations << std::endl;
    std::cout << "  System availability: " << metrics.system_availability * 100 << "%" << std::endl;
}

// Example 4: Degraded Mode Operations
void example_degraded_modes() {
    std::cout << "\n=== Degraded Mode Operations Example ===" << std::endl;
    
    AutopilotDegradedModeManager::Configuration config;
    config.enable_automatic_degradation = true;
    config.enable_progressive_degradation = true;
    
    AutopilotDegradedModeManager degraded_mgr(config);
    
    std::cout << "Initial mode: Normal Operation" << std::endl;
    
    // Simulate component health degradation
    std::cout << "\nDegrading component health..." << std::endl;
    degraded_mgr.update_function_health("navigation", 0.4f);
    degraded_mgr.update_function_health("optimization", 0.3f);
    
    // Transition to reduced performance
    bool success = degraded_mgr.transition_to_degraded_mode(
        DegradedMode::REDUCED_PERFORMANCE, "System load high");
    
    if (success) {
        std::cout << "Transitioned to: Reduced Performance Mode" << std::endl;
        
        // Check what functions are disabled
        auto disabled = degraded_mgr.get_disabled_functions();
        std::cout << "Disabled functions:" << std::endl;
        for (const auto& func : disabled) {
            std::cout << "  - " << func << std::endl;
        }
        
        // Check performance scaling
        float pitch_scaling = degraded_mgr.get_performance_scaling_factor("pitch_control");
        std::cout << "Pitch control performance: " << pitch_scaling * 100 << "%" << std::endl;
    }
    
    // Check pilot notification
    auto notification = degraded_mgr.get_pending_notification();
    if (notification.has_value()) {
        std::cout << "\nPILOT NOTIFICATION: " << notification->message << std::endl;
        std::cout << "Recommended actions:" << std::endl;
        for (const auto& action : notification->recommended_actions) {
            std::cout << "  - " << action << std::endl;
        }
        
        // Acknowledge
        degraded_mgr.acknowledge_notification();
    }
}

// Example 5: Integrated Fault Handling Scenario
void example_integrated_scenario() {
    std::cout << "\n=== Integrated Fault Handling Scenario ===" << std::endl;
    std::cout << "Simulating approach phase with multiple failures..." << std::endl;
    
    // Setup components
    FlightControlReconfigurationManager::Configuration reconfig_config;
    reconfig_config.enable_automatic_recovery = true;
    auto flight_mgr = std::make_shared<FlightControlReconfigurationManager>(reconfig_config);
    
    AutopilotDegradedModeManager::Configuration degraded_config;
    auto degraded_mgr = std::make_shared<AutopilotDegradedModeManager>(degraded_config);
    
    // Set flight phase to approach (critical)
    flight_mgr->update_flight_phase(FlightControlReconfigurationManager::FlightPhase::APPROACH);
    std::cout << "\nFlight phase: APPROACH" << std::endl;
    
    // Simulate Byzantine channel during approach
    std::cout << "\nByzantine behavior detected in channel 2" << std::endl;
    flight_mgr->notify_byzantine_detection({2});
    
    // Check if approach mode is still available
    bool approach_ok = degraded_mgr->handle_approach_degradation();
    std::cout << "Approach mode available: " << (approach_ok ? "YES" : "NO") << std::endl;
    
    // Simulate additional failure
    std::cout << "\nChannel 1 failure detected" << std::endl;
    flight_mgr->notify_channel_failure(1);
    
    // System should maintain safety for approach
    auto min_safe = flight_mgr->get_minimum_safe_configuration();
    auto current = flight_mgr->get_current_configuration();
    
    std::cout << "Minimum safe configuration for approach: " << static_cast<int>(min_safe) << std::endl;
    std::cout << "Current configuration: " << static_cast<int>(current) << std::endl;
    
    if (current < min_safe) {
        std::cout << "WARNING: Below minimum safe configuration!" << std::endl;
        std::cout << "Manual landing required" << std::endl;
    }
}

// Example 6: Performance Monitoring
void example_performance_monitoring() {
    std::cout << "\n=== Performance Monitoring Example ===" << std::endl;
    
    // Create BFT voter and run performance test
    ByzantineFaultTolerantVoter<float>::Configuration config;
    config.total_channels = 3;
    config.algorithm = ByzantineAlgorithm::PBFT;
    
    ByzantineFaultTolerantVoter<float> voter(config);
    
    const int iterations = 100;
    auto start = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < iterations; ++i) {
        std::vector<ChannelValue<float>> values;
        auto now = std::chrono::steady_clock::now();
        
        values.push_back({0, 100.0f + i, now, true, {}});
        values.push_back({1, 100.0f + i, now, true, {}});
        values.push_back({2, 100.0f + i, now, true, {}});
        
        voter.reach_consensus(values);
    }
    
    auto duration = std::chrono::high_resolution_clock::now() - start;
    auto avg_time = duration / iterations;
    
    std::cout << "Byzantine consensus performance:" << std::endl;
    std::cout << "  Algorithm: PBFT" << std::endl;
    std::cout << "  Channels: 3" << std::endl;
    std::cout << "  Average time: " << 
        std::chrono::duration_cast<std::chrono::microseconds>(avg_time).count() << " µs" << std::endl;
    
    auto metrics = voter.get_performance_metrics();
    std::cout << "  Success rate: " << metrics.consensus_success_rate * 100 << "%" << std::endl;
    std::cout << "  Worst case: " << metrics.worst_consensus_time.count() << " µs" << std::endl;
}

int main() {
    std::cout << "Advanced Fault Handling Examples" << std::endl;
    std::cout << "================================" << std::endl;
    
    try {
        // Run examples
        example_byzantine_voting();
        example_flight_control_voting();
        example_adaptive_reconfiguration();
        example_degraded_modes();
        example_integrated_scenario();
        example_performance_monitoring();
        
        std::cout << "\n=== All examples completed successfully ===" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}