#include "redundancy_manager.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>

namespace ap {

// Run built-in test for the redundancy manager
bool RedundancyManager::runBuiltInTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running Redundancy Manager BIT");
    
    bool all_tests_passed = true;
    
    // Test 1: Verify all channels are initialized
    for (const auto& channel : channels_) {
        if (!channel) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Channel not initialized");
            all_tests_passed = false;
        }
    }
    
    // Test 2: Verify at least minimum channels are available
    int active_count = getActiveChannelCount();
    if (active_count < 2 && num_channels_ >= 2) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Insufficient active channels for redundancy: " + 
                    std::to_string(active_count));
        all_tests_passed = false;
    }
    
    // Test 3: Test voting mechanism with known inputs
    std::vector<ControlCommands> test_commands;
    std::vector<int> test_channels;
    
    // Create test commands for triplex voting test
    if (num_channels_ >= 3) {
        // Test median voting with known values
        test_commands.push_back({10.0, 20.0, 30.0, 40.0});  // Channel 0
        test_commands.push_back({11.0, 21.0, 31.0, 41.0});  // Channel 1
        test_commands.push_back({12.0, 22.0, 32.0, 42.0});  // Channel 2
        test_channels = {0, 1, 2};
        
        ControlCommands voted_result = voteOnCommands(test_commands, test_channels);
        
        // Expected median values should be from channel 1
        bool voting_correct = (std::abs(voted_result.elevator - 11.0) < 0.001) &&
                            (std::abs(voted_result.aileron - 21.0) < 0.001) &&
                            (std::abs(voted_result.rudder - 31.0) < 0.001) &&
                            (std::abs(voted_result.throttle - 41.0) < 0.001);
        
        if (!voting_correct) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                        "Voting mechanism test failed - incorrect median selection");
            all_tests_passed = false;
        }
    }
    
    // Test 4: Test cross-check mechanism
    test_commands.clear();
    test_channels.clear();
    test_commands.push_back({10.0, 20.0, 30.0, 40.0});
    test_commands.push_back({10.05, 20.05, 30.05, 40.05});  // Within threshold
    test_channels = {0, 1};
    
    bool cross_check_result = crossCheckCommands(test_commands, test_channels);
    if (!cross_check_result) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                    "Cross-check test failed - commands within threshold rejected");
        all_tests_passed = false;
    }
    
    // Test 5: Test failover timing constraints
    if (num_channels_ >= 2) {
        auto test_start = std::chrono::steady_clock::now();
        // Simulate quick failover check
        bool timing_ok = validateFailoverTiming(test_start);
        if (!timing_ok) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                        "Failover timing test failed");
            all_tests_passed = false;
        }
    }
    
    // Test 6: Verify disagreement statistics tracking
    if (disagreement_stats_.empty() && num_channels_ >= 2) {
        // Initialize some test stats
        updateDisagreementStats(0, 1, 0.01, false);
        if (disagreement_stats_.empty()) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
                        "Disagreement statistics tracking failed");
            all_tests_passed = false;
        }
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Redundancy Manager BIT " + std::string(all_tests_passed ? "PASSED" : "FAILED"));
    
    return all_tests_passed;
}

// Check if the redundancy manager is healthy
bool RedundancyManager::isHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if we have the minimum required channels
    int active_count = 0;
    for (const auto& channel : channels_) {
        if (channel && channel->getStatus() == ChannelStatus::ACTIVE) {
            active_count++;
        }
    }
    
    // For triplex system, need at least 2 active channels
    // For duplex system, need at least 1 active channel
    int min_required = (num_channels_ >= 3) ? 2 : 1;
    
    return active_count >= min_required && normal_operation_;
}

} // namespace ap