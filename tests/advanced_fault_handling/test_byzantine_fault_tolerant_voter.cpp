#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/byzantine_fault_tolerant_voter.h"
#include <thread>
#include <random>

using namespace ap::fault_handling;
using namespace std::chrono_literals;

class ByzantineVoterTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.total_channels = 4;
        config_.min_channels_for_operation = 2;
        config_.algorithm = ByzantineAlgorithm::BYZANTINE_GENERALS;
        config_.consensus_timeout = 100ms;
        config_.enable_authentication = false;  // Simplify for testing
    }
    
    ByzantineFaultTolerantVoter<float>::Configuration config_;
};

TEST_F(ByzantineVoterTest, SimpleMajorityVoting_AllAgree) {
    config_.algorithm = ByzantineAlgorithm::SIMPLE_MAJORITY;
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // All channels agree on value 10.5
    for (uint32_t i = 0; i < 4; ++i) {
        values.push_back({i, 10.5f, now, true, {}});
    }
    
    auto result = voter.reach_consensus(values);
    
    ASSERT_TRUE(result.has_value());
    EXPECT_FLOAT_EQ(result->agreed_value, 10.5f);
    EXPECT_EQ(result->agreeing_channels.size(), 4);
    EXPECT_EQ(result->byzantine_channels.size(), 0);
    EXPECT_TRUE(result->is_unanimous);
    EXPECT_FLOAT_EQ(result->confidence_factor, 1.0f);
}

TEST_F(ByzantineVoterTest, SimpleMajorityVoting_OneByzantine) {
    config_.algorithm = ByzantineAlgorithm::SIMPLE_MAJORITY;
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // 3 channels agree, 1 Byzantine
    values.push_back({0, 20.0f, now, true, {}});
    values.push_back({1, 20.0f, now, true, {}});
    values.push_back({2, 20.0f, now, true, {}});
    values.push_back({3, 99.9f, now, true, {}});  // Byzantine value
    
    auto result = voter.reach_consensus(values);
    
    ASSERT_TRUE(result.has_value());
    EXPECT_FLOAT_EQ(result->agreed_value, 20.0f);
    EXPECT_EQ(result->agreeing_channels.size(), 3);
    EXPECT_EQ(result->byzantine_channels.size(), 1);
    EXPECT_FALSE(result->is_unanimous);
    EXPECT_FLOAT_EQ(result->confidence_factor, 0.75f);
    
    // Check Byzantine channel identified
    EXPECT_EQ(result->byzantine_channels[0], 3);
}

TEST_F(ByzantineVoterTest, ByzantineGenerals_TwoByzantine) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // 2 honest, 2 Byzantine (should still reach consensus with n=4, f=1)
    values.push_back({0, 30.0f, now, true, {}});
    values.push_back({1, 30.0f, now, true, {}});
    values.push_back({2, 55.5f, now, true, {}});  // Byzantine
    values.push_back({3, 77.7f, now, true, {}});  // Byzantine
    
    // Mark Byzantine channels
    voter.mark_channel_byzantine(2);
    voter.mark_channel_byzantine(3);
    
    auto result = voter.reach_consensus(values);
    
    ASSERT_TRUE(result.has_value());
    EXPECT_FLOAT_EQ(result->agreed_value, 30.0f);
    EXPECT_GE(result->agreeing_channels.size(), 2);
}

TEST_F(ByzantineVoterTest, PBFT_ConsensusWithFailure) {
    config_.algorithm = ByzantineAlgorithm::PBFT;
    config_.total_channels = 4;  // 3f+1 = 4, so f=1
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // Primary proposes, 1 Byzantine disagrees
    values.push_back({0, 40.0f, now, true, {}});  // Primary
    values.push_back({1, 40.0f, now, true, {}});
    values.push_back({2, 40.0f, now, true, {}});
    values.push_back({3, 88.8f, now, true, {}});  // Byzantine
    
    auto result = voter.reach_consensus(values);
    
    ASSERT_TRUE(result.has_value());
    EXPECT_FLOAT_EQ(result->agreed_value, 40.0f);
    EXPECT_GE(result->agreeing_channels.size(), 3);  // 2f+1 = 3
}

TEST_F(ByzantineVoterTest, CastroLiskov_FastPath) {
    config_.algorithm = ByzantineAlgorithm::CASTRO_LISKOV;
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // All non-Byzantine nodes agree (fast path)
    for (uint32_t i = 0; i < 3; ++i) {
        values.push_back({i, 50.0f, now, true, {}});
    }
    values.push_back({3, 50.0f, now, true, {}});  // Even Byzantine agrees
    
    auto start = std::chrono::steady_clock::now();
    auto result = voter.reach_consensus(values);
    auto duration = std::chrono::steady_clock::now() - start;
    
    ASSERT_TRUE(result.has_value());
    EXPECT_FLOAT_EQ(result->agreed_value, 50.0f);
    EXPECT_EQ(result->consensus_round, 1);  // Fast path uses 1 round
    EXPECT_LT(duration, 50ms);  // Fast path should be quick
}

TEST_F(ByzantineVoterTest, ChannelRecovery) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    // Mark channel as Byzantine
    voter.mark_channel_byzantine(2);
    EXPECT_EQ(voter.get_channel_state(2), ChannelState::CONFIRMED_BYZANTINE);
    
    // Get Byzantine channels
    auto byzantine_channels = voter.get_byzantine_channels();
    EXPECT_EQ(byzantine_channels.size(), 1);
    EXPECT_EQ(byzantine_channels[0], 2);
    
    // Try immediate recovery (should fail due to cool-down)
    voter.recover_channel(2);
    EXPECT_NE(voter.get_channel_state(2), ChannelState::NORMAL);
    
    // Note: In real tests, would wait for cool-down period
}

TEST_F(ByzantineVoterTest, PerformanceMetrics) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // Run multiple consensus rounds
    for (int round = 0; round < 10; ++round) {
        values.clear();
        for (uint32_t i = 0; i < 4; ++i) {
            values.push_back({i, 60.0f + round, now, true, {}});
        }
        voter.reach_consensus(values);
    }
    
    auto metrics = voter.get_performance_metrics();
    
    EXPECT_EQ(metrics.total_consensus_attempts, 10);
    EXPECT_EQ(metrics.successful_consensus, 10);
    EXPECT_EQ(metrics.failed_consensus, 0);
    EXPECT_FLOAT_EQ(metrics.consensus_success_rate, 1.0f);
    EXPECT_GT(metrics.average_consensus_time.count(), 0);
}

TEST_F(ByzantineVoterTest, FlightControlConsensus) {
    FlightControlByzantineVoter voter;
    
    std::vector<ChannelValue<FlightControlByzantineVoter::FlightControlData>> values;
    auto now = std::chrono::steady_clock::now();
    
    // Normal operation - all agree
    FlightControlByzantineVoter::FlightControlData cmd{10.0f, 5.0f, 0.0f, 0.7f, 1, true};
    for (uint32_t i = 0; i < 3; ++i) {
        values.push_back({i, cmd, now, true, {}});
    }
    
    auto result = voter.reach_flight_consensus(values);
    
    EXPECT_FALSE(result.safety_override_triggered);
    EXPECT_FLOAT_EQ(result.agreed_commands.pitch_command, 10.0f);
    EXPECT_FLOAT_EQ(result.agreed_commands.roll_command, 5.0f);
    EXPECT_FLOAT_EQ(result.agreed_commands.throttle_command, 0.7f);
}

TEST_F(ByzantineVoterTest, FlightControlSafetyOverride) {
    FlightControlByzantineVoter voter;
    
    std::vector<ChannelValue<FlightControlByzantineVoter::FlightControlData>> values;
    auto now = std::chrono::steady_clock::now();
    
    // Dangerous command
    FlightControlByzantineVoter::FlightControlData dangerous{
        45.0f,  // Excessive pitch
        80.0f,  // Excessive roll
        0.0f, 1.5f, 1, true
    };
    
    for (uint32_t i = 0; i < 3; ++i) {
        values.push_back({i, dangerous, now, true, {}});
    }
    
    auto result = voter.reach_flight_consensus(values);
    
    EXPECT_TRUE(result.safety_override_triggered);
    EXPECT_EQ(result.safety_reason, "Commands exceed safe operating limits");
    
    // Check limits applied
    EXPECT_LE(std::abs(result.agreed_commands.pitch_command), 30.0f);
    EXPECT_LE(std::abs(result.agreed_commands.roll_command), 60.0f);
    EXPECT_LE(result.agreed_commands.throttle_command, 1.0f);
}

TEST_F(ByzantineVoterTest, StaleDataRejection) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    auto old_time = now - 200ms;  // Older than timeout
    
    // Mix of fresh and stale data
    values.push_back({0, 70.0f, now, true, {}});
    values.push_back({1, 70.0f, now, true, {}});
    values.push_back({2, 70.0f, old_time, true, {}});  // Stale
    values.push_back({3, 70.0f, old_time, true, {}});  // Stale
    
    auto result = voter.reach_consensus(values);
    
    ASSERT_TRUE(result.has_value());  // Should still work with 2 valid channels
    EXPECT_EQ(result->agreeing_channels.size(), 2);
}

TEST_F(ByzantineVoterTest, InsufficientChannels) {
    config_.min_channels_for_operation = 3;
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    std::vector<ChannelValue<float>> values;
    auto now = std::chrono::steady_clock::now();
    
    // Only 2 channels when 3 required
    values.push_back({0, 80.0f, now, true, {}});
    values.push_back({1, 80.0f, now, true, {}});
    
    auto result = voter.reach_consensus(values);
    
    EXPECT_FALSE(result.has_value());
    
    auto metrics = voter.get_performance_metrics();
    EXPECT_EQ(metrics.failed_consensus, 1);
}

// Test concurrent access
TEST_F(ByzantineVoterTest, ConcurrentAccess) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    const int num_threads = 4;
    const int iterations = 100;
    std::atomic<int> success_count{0};
    
    auto worker = [&](int thread_id) {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<float> dist(0.0f, 100.0f);
        
        for (int i = 0; i < iterations; ++i) {
            std::vector<ChannelValue<float>> values;
            auto now = std::chrono::steady_clock::now();
            float base_value = dist(gen);
            
            // Create values with some variation
            for (uint32_t ch = 0; ch < 4; ++ch) {
                float value = (ch == 3 && i % 10 == 0) ? 
                    base_value + 50.0f :  // Byzantine every 10th iteration
                    base_value;
                values.push_back({ch, value, now, true, {}});
            }
            
            auto result = voter.reach_consensus(values);
            if (result.has_value()) {
                success_count++;
            }
        }
    };
    
    std::vector<std::thread> threads;
    for (int i = 0; i < num_threads; ++i) {
        threads.emplace_back(worker, i);
    }
    
    for (auto& t : threads) {
        t.join();
    }
    
    // Should have high success rate
    EXPECT_GT(success_count, num_threads * iterations * 0.9);
}

// Benchmark test
TEST_F(ByzantineVoterTest, PerformanceBenchmark) {
    ByzantineFaultTolerantVoter<float> voter(config_);
    
    const int iterations = 1000;
    auto start = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < iterations; ++i) {
        std::vector<ChannelValue<float>> values;
        auto now = std::chrono::steady_clock::now();
        
        for (uint32_t ch = 0; ch < 4; ++ch) {
            values.push_back({ch, 90.0f + i % 10, now, true, {}});
        }
        
        voter.reach_consensus(values);
    }
    
    auto duration = std::chrono::high_resolution_clock::now() - start;
    auto avg_time = duration / iterations;
    
    std::cout << "Average consensus time: " 
              << std::chrono::duration_cast<std::chrono::microseconds>(avg_time).count() 
              << " µs" << std::endl;
    
    // Performance requirement: < 1ms average
    EXPECT_LT(avg_time, 1ms);
}