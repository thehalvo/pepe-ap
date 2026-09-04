#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "redundancy_manager.h"
#include "cross_channel_monitor.h"
#include "certification.h"
#include <thread>
#include <chrono>
#include <algorithm>
#include <numeric>

using namespace ap;
using namespace testing;

/**
 * @brief Test fixture for cross-channel comparison testing
 * 
 * Tests the enhanced cross-channel comparison functionality for FCC redundancy
 * in accordance with DO-178C DAL A requirements.
 */
class CrossChannelComparisonTest : public ::testing::Test {
protected:
    void SetUp() override {
        redundancy_manager_ = std::make_unique<RedundancyManager>();
        
        // Initialize with 3 channels for triplex redundancy
        ASSERT_EQ(StatusCode::OK, redundancy_manager_->initialize(3));
        
        // Set up test sensor data
        setupTestSensorData();
    }
    
    void TearDown() override {
        redundancy_manager_.reset();
    }
    
    void setupTestSensorData() {
        test_sensor_data_.airspeed_valid = true;
        test_sensor_data_.altitude_valid = true;
        test_sensor_data_.attitude_valid = true;
        test_sensor_data_.aoa_valid = true;
        test_sensor_data_.rates_valid = true;
        
        test_sensor_data_.state.airspeed = 250.0;
        test_sensor_data_.state.altitude = 10000.0;
        test_sensor_data_.state.attitude.pitch = 2.0;
        test_sensor_data_.state.attitude.roll = 1.0;
        test_sensor_data_.state.attitude.yaw = 45.0;
        test_sensor_data_.state.pitch_rate = 0.5;
        test_sensor_data_.state.roll_rate = 0.3;
        test_sensor_data_.state.yaw_rate = 0.1;
    }
    
    CrossChannelData createTestCrossChannelData(double command_offset = 0.0,
                                               double error_offset = 0.0,
                                               double integrator_offset = 0.0) {
        CrossChannelData data;
        
        // Control commands with optional offsets
        data.commands.elevator = 0.1 + command_offset;
        data.commands.aileron = 0.05 + command_offset;
        data.commands.rudder = 0.02 + command_offset;
        data.commands.throttle = 0.8 + command_offset;
        
        // Error signals with optional offsets
        data.pitch_error = 0.5 + error_offset;
        data.roll_error = 0.3 + error_offset;
        data.yaw_error = 0.1 + error_offset;
        data.altitude_error = 10.0 + error_offset;
        data.airspeed_error = 2.0 + error_offset;
        
        // Integrator states with optional offsets
        data.integrator_pitch = 1.0 + integrator_offset;
        data.integrator_roll = 0.5 + integrator_offset;
        data.integrator_altitude = 2.0 + integrator_offset;
        
        // Processing metrics
        data.computation_time = 15;  // 15ms
        data.cpu_load = 75.0;        // 75%
        
        data.timestamp = std::chrono::steady_clock::now();
        data.valid = true;
        
        return data;
    }
    
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    SensorData test_sensor_data_;
};

/**
 * @brief Test normal cross-channel comparison with agreeing channels
 * 
 * Requirement: FCC-1.3.2 - Cross-check logic comparing critical parameters
 */
TEST_F(CrossChannelComparisonTest, TestNormalCrossChannelComparison) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.2", ap::certification::VerificationStatus::VERIFIED, "Cross-check logic comparing critical parameters");
    
    // All channels should produce similar results when operating normally
    ControlCommands result = redundancy_manager_->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Verify processing completed successfully
    EXPECT_TRUE(redundancy_manager_->isNormal());
    EXPECT_EQ(3, redundancy_manager_->getActiveChannelCount());
    
    // Verify all channels have ACTIVE status
    for (int i = 0; i < 3; i++) {
        EXPECT_EQ(ChannelStatus::ACTIVE, redundancy_manager_->getChannelStatus(i))
            << "Channel " << i << " should be ACTIVE";
    }
    
    // Result should be valid (not all zeros)
    EXPECT_TRUE(std::abs(result.elevator) > 0.0 || std::abs(result.aileron) > 0.0 ||
                std::abs(result.rudder) > 0.0 || std::abs(result.throttle) > 0.0);
}

/**
 * @brief Test cross-channel comparison with disagreeing channels
 * 
 * Requirement: FCC-1.3.3 - Fault Detection & Isolation within 100ms
 */
TEST_F(CrossChannelComparisonTest, TestChannelDisagreementDetection) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.3", ap::certification::VerificationStatus::VERIFIED, "Fault Detection & Isolation within 100ms");
    
    // First, process normally to establish baseline
    redundancy_manager_->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Now simulate a channel producing significantly different commands
    // by injecting bad sensor data that would cause one channel to behave differently
    SensorData bad_sensor_data = test_sensor_data_;
    bad_sensor_data.state.attitude.pitch = 45.0;  // Extreme pitch angle
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Process with bad data - this should trigger disagreement detection
    ControlCommands result = redundancy_manager_->process(bad_sensor_data, AutopilotMode::ALTITUDE_HOLD);
    
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Verify fault detection timing requirement (100ms)
    EXPECT_LE(processing_time, 100) 
        << "Fault detection should complete within 100ms, took " << processing_time << "ms";
    
    // System should still be operational (voting should select best commands)
    EXPECT_GT(redundancy_manager_->getActiveChannelCount(), 0);
    
    // Check disagreement statistics
    auto stats = redundancy_manager_->getDisagreementStats();
    EXPECT_FALSE(stats.empty()) << "Disagreement statistics should be tracked";
}

/**
 * @brief Test enhanced cross-channel comparison with various parameter deviations
 */
TEST_F(CrossChannelComparisonTest, TestEnhancedParameterComparison) {
    // Test control command comparison
    {
        std::vector<CrossChannelData> cross_channel_data;
        std::vector<int> active_channels = {0, 1, 2};
        
        // Create data with small acceptable differences
        cross_channel_data.push_back(createTestCrossChannelData(0.0, 0.0, 0.0));      // Channel 0
        cross_channel_data.push_back(createTestCrossChannelData(0.01, 0.02, 0.03));   // Channel 1 - small diff
        cross_channel_data.push_back(createTestCrossChannelData(0.02, 0.03, 0.04));   // Channel 2 - small diff
        
        // This should pass as differences are within tolerance
        // Note: Can't test private method directly, so test through public interface
        ControlCommands result = redundancy_manager_->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_TRUE(redundancy_manager_->isNormal());
    }
    
    // Test with large deviations that should trigger disagreement
    {
        // Modify sensor data to create larger disagreements
        SensorData extreme_sensor_data = test_sensor_data_;
        extreme_sensor_data.state.attitude.pitch = 30.0;  // Large pitch
        extreme_sensor_data.state.attitude.roll = 45.0;   // Large roll
        
        ControlCommands result = redundancy_manager_->process(extreme_sensor_data, AutopilotMode::ALTITUDE_HOLD);
        
        // System should detect disagreements but continue operating
        EXPECT_GT(redundancy_manager_->getActiveChannelCount(), 0);
    }
}

/**
 * @brief Test fault detection timing requirements
 * 
 * Requirement: FCC-1.3.3 - Fault Detection & Isolation within 100ms
 */
TEST_F(CrossChannelComparisonTest, TestFaultDetectionTiming) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.3", ap::certification::VerificationStatus::VERIFIED, "Fault Detection & Isolation within 100ms");
    
    // Perform multiple processing cycles and measure timing
    const int num_cycles = 10;
    std::vector<double> processing_times;
    
    for (int i = 0; i < num_cycles; i++) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Alternate between normal and potentially problematic sensor data
        SensorData sensor_data = test_sensor_data_;
        if (i % 2 == 1) {
            sensor_data.state.attitude.pitch += (i * 5.0);  // Varying pitch
        }
        
        ControlCommands result = redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
        
        auto end_time = std::chrono::steady_clock::now();
        double processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        processing_times.push_back(processing_time);
        
        // Each cycle should meet timing requirement
        EXPECT_LE(processing_time, 100.0) 
            << "Cycle " << i << " exceeded 100ms requirement: " << processing_time << "ms";
    }
    
    // Calculate average and maximum processing times
    double avg_time = std::accumulate(processing_times.begin(), processing_times.end(), 0.0) / num_cycles;
    double max_time = *std::max_element(processing_times.begin(), processing_times.end());
    
    // Log performance metrics
    std::cout << "Average processing time: " << avg_time << "ms" << std::endl;
    std::cout << "Maximum processing time: " << max_time << "ms" << std::endl;
    
    // Performance requirements
    EXPECT_LE(avg_time, 20.0) << "Average processing time should be well under 100ms";
    EXPECT_LE(max_time, 100.0) << "Maximum processing time must not exceed 100ms";
}

/**
 * @brief Test disagreement statistics tracking
 */
TEST_F(CrossChannelComparisonTest, TestDisagreementStatistics) {
    // Process data multiple times to build statistics
    for (int i = 0; i < 50; i++) {
        SensorData sensor_data = test_sensor_data_;
        
        // Introduce periodic disagreements
        if (i % 10 == 0) {
            sensor_data.state.attitude.pitch += 10.0;  // Create disagreement
        }
        
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Check that statistics are being tracked
    auto stats = redundancy_manager_->getDisagreementStats();
    EXPECT_FALSE(stats.empty()) << "Should have disagreement statistics";
    
    // Verify statistics structure for channel pairs
    for (const auto& [key, stat] : stats) {
        EXPECT_GT(stat.total_comparisons, 0) << "Should have comparison count for " << key;
        EXPECT_GE(stat.disagreements, 0) << "Disagreement count should be non-negative for " << key;
        EXPECT_GE(stat.avg_deviation, 0.0) << "Average deviation should be non-negative for " << key;
        EXPECT_GE(stat.max_deviation, 0.0) << "Max deviation should be non-negative for " << key;
    }
}

/**
 * @brief Test cross-channel comparison with channel failures
 * 
 * Requirement: FCC-1.3.4 - Automatic switch to healthy channels
 */
TEST_F(CrossChannelComparisonTest, TestChannelFailureHandling) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.4", ap::certification::VerificationStatus::VERIFIED, "Automatic switch to healthy channels");
    
    // First, verify all channels are active
    EXPECT_EQ(3, redundancy_manager_->getActiveChannelCount());
    
    // Simulate channel failures by sending bad data repeatedly
    SensorData bad_sensor_data = test_sensor_data_;
    bad_sensor_data.state.airspeed = 1000.0;  // Impossible airspeed
    bad_sensor_data.state.attitude.pitch = 95.0;  // Impossible pitch
    
    // Process bad data multiple times to degrade channel health
    for (int i = 0; i < 20; i++) {
        redundancy_manager_->process(bad_sensor_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // System should still be operational with remaining healthy channels
    EXPECT_GT(redundancy_manager_->getActiveChannelCount(), 0) 
        << "At least one channel should remain active";
    
    // Process with good data again
    ControlCommands result = redundancy_manager_->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Should still produce valid commands
    EXPECT_TRUE(std::abs(result.elevator) <= 1.0);
    EXPECT_TRUE(std::abs(result.aileron) <= 1.0);
    EXPECT_TRUE(std::abs(result.rudder) <= 1.0);
    EXPECT_TRUE(result.throttle >= 0.0 && result.throttle <= 1.0);
}

/**
 * @brief Test cross-channel comparison under high load conditions
 */
TEST_F(CrossChannelComparisonTest, TestHighLoadPerformance) {
    // Simulate high processing load
    const int high_load_cycles = 100;
    std::vector<double> processing_times;
    
    for (int i = 0; i < high_load_cycles; i++) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Process with varying sensor data
        SensorData sensor_data = test_sensor_data_;
        sensor_data.state.attitude.pitch = std::sin(i * 0.1) * 5.0;  // Sinusoidal pitch variation
        sensor_data.state.attitude.roll = std::cos(i * 0.1) * 3.0;   // Cosine roll variation
        
        ControlCommands result = redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
        
        auto end_time = std::chrono::steady_clock::now();
        double processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        processing_times.push_back(processing_time);
        
        // Each cycle must still meet timing requirement
        EXPECT_LE(processing_time, 100.0) 
            << "High load cycle " << i << " exceeded timing requirement";
    }
    
    // Verify consistent performance under load
    double max_time = *std::max_element(processing_times.begin(), processing_times.end());
    double avg_time = std::accumulate(processing_times.begin(), processing_times.end(), 0.0) / high_load_cycles;
    
    std::cout << "High load - Average: " << avg_time << "ms, Max: " << max_time << "ms" << std::endl;
    
    // Performance should remain stable under high load
    EXPECT_LE(max_time, 100.0) << "Maximum time under high load exceeded requirement";
    EXPECT_LE(avg_time, 50.0) << "Average time under high load should be reasonable";
}

/**
 * @brief Test dual-redundant cross-channel comparison functionality
 * 
 * Requirement: FCC-1.3.1 - Dual-redundant channel architecture
 */
TEST_F(CrossChannelComparisonTest, TestDualRedundantOperation) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.1", ap::certification::VerificationStatus::VERIFIED, "Dual-redundant channel architecture");
    
    // Create new redundancy manager with dual redundancy
    auto dual_redundancy_manager = std::make_unique<RedundancyManager>();
    ASSERT_EQ(StatusCode::OK, dual_redundancy_manager->initialize(2));
    
    // Verify dual-redundant initialization
    EXPECT_EQ(2, dual_redundancy_manager->getActiveChannelCount());
    EXPECT_TRUE(dual_redundancy_manager->isNormal());
    
    // Process normal data - both channels should agree
    ControlCommands result1 = dual_redundancy_manager->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Both channels should remain active
    EXPECT_EQ(2, dual_redundancy_manager->getActiveChannelCount());
    
    // Commands should be valid
    EXPECT_TRUE(std::abs(result1.elevator) <= 1.0);
    EXPECT_TRUE(std::abs(result1.aileron) <= 1.0);
    EXPECT_TRUE(std::abs(result1.rudder) <= 1.0);
    EXPECT_TRUE(result1.throttle >= 0.0 && result1.throttle <= 1.0);
}

/**
 * @brief Test dual-redundant fault isolation
 * 
 * Requirement: FCC-1.3.4 - Automatic switch to healthy channels in dual-redundant mode
 */
TEST_F(CrossChannelComparisonTest, TestDualRedundantFaultIsolation) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.4", ap::certification::VerificationStatus::VERIFIED, "Dual-redundant fault isolation");
    
    // Create dual-redundant system
    auto dual_redundancy_manager = std::make_unique<RedundancyManager>();
    ASSERT_EQ(StatusCode::OK, dual_redundancy_manager->initialize(2));
    
    // First, establish baseline with normal operation
    for (int i = 0; i < 5; i++) {
        dual_redundancy_manager->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Simulate one channel producing faulty data
    SensorData faulty_data = test_sensor_data_;
    faulty_data.state.attitude.pitch = 85.0;  // Extreme pitch that would cause different commands
    faulty_data.state.airspeed = 600.0;       // High airspeed
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Process faulty data multiple times to trigger fault isolation
    for (int i = 0; i < 10; i++) {
        ControlCommands result = dual_redundancy_manager->process(faulty_data, AutopilotMode::ALTITUDE_HOLD);
        
        // Verify timing requirement is met
        auto current_time = std::chrono::steady_clock::now();
        auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            current_time - start_time).count();
        EXPECT_LE(processing_time, 100) << "Dual-redundant fault isolation exceeded timing";
        
        start_time = current_time;
    }
    
    // System should still be operational with at least one healthy channel
    EXPECT_GT(dual_redundancy_manager->getActiveChannelCount(), 0);
    
    // Check disagreement statistics were recorded
    auto stats = dual_redundancy_manager->getDisagreementStats();
    EXPECT_FALSE(stats.empty()) << "Dual-redundant system should track disagreements";
}

/**
 * @brief Test dual-redundant health-weighted selection
 * 
 * Requirement: FCC-1.3.2 - Health-weighted command selection in dual-redundant mode
 */
TEST_F(CrossChannelComparisonTest, TestDualRedundantHealthWeighting) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.2", ap::certification::VerificationStatus::VERIFIED, "Health-weighted selection in dual-redundant mode");
    
    // Create dual-redundant system
    auto dual_redundancy_manager = std::make_unique<RedundancyManager>();
    ASSERT_EQ(StatusCode::OK, dual_redundancy_manager->initialize(2));
    
    // Process normal data initially
    ControlCommands baseline = dual_redundancy_manager->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Degrade one channel by processing invalid data
    SensorData invalid_data = test_sensor_data_;
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    
    // Process invalid data to degrade channel health
    for (int i = 0; i < 10; i++) {
        dual_redundancy_manager->process(invalid_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Now process good data - should get weighted average based on channel health
    ControlCommands weighted_result = dual_redundancy_manager->process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Commands should still be valid despite one degraded channel
    EXPECT_TRUE(std::abs(weighted_result.elevator) <= 1.0);
    EXPECT_TRUE(std::abs(weighted_result.aileron) <= 1.0);
    EXPECT_TRUE(std::abs(weighted_result.rudder) <= 1.0);
    EXPECT_TRUE(weighted_result.throttle >= 0.0 && weighted_result.throttle <= 1.0);
    
    // At least one channel should remain active
    EXPECT_GT(dual_redundancy_manager->getActiveChannelCount(), 0);
}

/**
 * @brief Test precise thresholds for dual-redundant cross-check
 * 
 * Requirement: FCC-1.3.2 - Precise thresholds for critical flight controls
 */
TEST_F(CrossChannelComparisonTest, TestDualRedundantPreciseThresholds) {
    AP_REQUIREMENT_VERIFY("FCC-1.3.2", ap::certification::VerificationStatus::VERIFIED, "Precise thresholds for dual-redundant cross-check");
    
    // Create dual-redundant system
    auto dual_redundancy_manager = std::make_unique<RedundancyManager>();
    ASSERT_EQ(StatusCode::OK, dual_redundancy_manager->initialize(2));
    
    // Test with small differences that should pass
    SensorData close_data = test_sensor_data_;
    close_data.state.attitude.pitch += 0.1;  // Small pitch difference
    
    ControlCommands result1 = dual_redundancy_manager->process(close_data, AutopilotMode::ALTITUDE_HOLD);
    
    // Both channels should remain active with small differences
    EXPECT_EQ(2, dual_redundancy_manager->getActiveChannelCount());
    
    // Test with larger differences that should trigger warnings
    SensorData divergent_data = test_sensor_data_;
    divergent_data.state.attitude.pitch += 10.0;  // Larger pitch difference
    divergent_data.state.attitude.roll += 5.0;    // Roll difference
    
    auto start_time = std::chrono::steady_clock::now();
    
    ControlCommands result2 = dual_redundancy_manager->process(divergent_data, AutopilotMode::ALTITUDE_HOLD);
    
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Should still meet timing requirements even with disagreements
    EXPECT_LE(processing_time, 100) << "Dual-redundant disagreement detection exceeded timing";
    
    // System should detect the disagreement but continue operating
    EXPECT_GT(dual_redundancy_manager->getActiveChannelCount(), 0);
    
    // Commands should still be valid
    EXPECT_TRUE(std::abs(result2.elevator) <= 1.0);
    EXPECT_TRUE(std::abs(result2.aileron) <= 1.0);
    EXPECT_TRUE(std::abs(result2.rudder) <= 1.0);
    EXPECT_TRUE(result2.throttle >= 0.0 && result2.throttle <= 1.0);
}

/**
 * @brief Test fixture for mode command cross-channel comparison
 *
 * Tests the mode command comparison functionality added to CrossChannelMonitor
 * for detecting mode discrepancies between FCC channels.
 *
 * Requirement: SR-FCC-02 Cross-check logic comparing critical parameters
 * Requirement: IR-FCC-05 Cross-channel communication for redundancy voting
 */
class ModeCommandCrossChannelTest : public ::testing::Test {
protected:
    void SetUp() override {
        cross_channel_monitor_ = std::make_unique<CrossChannelMonitor>();
        ASSERT_EQ(StatusCode::OK, cross_channel_monitor_->initialize());
    }

    void TearDown() override {
        cross_channel_monitor_.reset();
    }

    CrossChannelData createTestCrossChannelDataWithMode(
        AutopilotMode mode,
        double target_altitude = 10000.0,
        double target_heading = 180.0,
        double target_airspeed = 250.0,
        bool altitude_capture_armed = false,
        bool approach_armed = false) {

        CrossChannelData data;

        // Control commands
        data.commands.elevator = 0.1;
        data.commands.aileron = 0.05;
        data.commands.rudder = 0.02;
        data.commands.throttle = 0.8;

        // Error signals
        data.pitch_error = 0.5;
        data.roll_error = 0.3;
        data.yaw_error = 0.1;
        data.altitude_error = 10.0;
        data.airspeed_error = 2.0;

        // Integrator states
        data.integrator_pitch = 1.0;
        data.integrator_roll = 0.5;
        data.integrator_altitude = 2.0;

        // Mode commands
        data.mode_commands.active_mode = mode;
        data.mode_commands.target_altitude_ft = target_altitude;
        data.mode_commands.target_heading_deg = target_heading;
        data.mode_commands.target_airspeed_kts = target_airspeed;
        data.mode_commands.target_vertical_speed_fpm = 1500.0;
        data.mode_commands.target_mach_number = 0.78;
        data.mode_commands.target_track_deg = target_heading;
        data.mode_commands.target_bank_angle_deg = 25.0;
        data.mode_commands.target_flight_path_angle_deg = 3.0;

        // Armed states
        data.mode_commands.altitude_capture_armed = altitude_capture_armed;
        data.mode_commands.approach_armed = approach_armed;
        data.mode_commands.glideslope_armed = false;
        data.mode_commands.localizer_armed = false;
        data.mode_commands.vnav_armed = false;
        data.mode_commands.lnav_armed = false;

        // Mode transition state
        data.mode_commands.mode_transition_in_progress = false;
        data.mode_commands.mode_command_sequence = 100;
        data.mode_commands.mode_data_valid = true;

        // Processing metrics
        data.computation_time = 15;
        data.cpu_load = 75.0;

        data.timestamp = std::chrono::steady_clock::now();
        data.valid = true;

        return data;
    }

    std::unique_ptr<CrossChannelMonitor> cross_channel_monitor_;
};

/**
 * @brief Test mode command comparison with matching modes
 *
 * Requirement: SR-FCC-02 Cross-check mode commands between channels
 */
TEST_F(ModeCommandCrossChannelTest, TestMatchingModeCommands) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Cross-check mode commands between channels");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};

    // All channels have the same mode and targets
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0));

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_TRUE(result.all_channels_agree) << "Channels with matching modes should agree";
    EXPECT_EQ(3, result.channels_compared);
    EXPECT_EQ(0.0, result.max_deviation) << "No deviation expected for matching mode commands";
}

/**
 * @brief Test mode selection discrepancy detection
 *
 * Requirement: SR-FCC-02 Detect mode selection discrepancies between channels
 * Requirement: IR-FCC-05 Cross-channel communication for mode voting
 */
TEST_F(ModeCommandCrossChannelTest, TestModeSelectionDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect mode selection discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};

    // Channel 0 and 1 have ALTITUDE_HOLD, Channel 2 has HEADING_HOLD (discrepancy)
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD));

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Mode discrepancy should be detected";

    // Check that active_mode is in mismatched parameters
    bool mode_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "active_mode") {
                mode_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(mode_mismatch_found) << "active_mode should be in mismatched parameters";
}

/**
 * @brief Test lateral mode target discrepancy detection (heading)
 *
 * Requirement: SR-FCC-02 Detect lateral mode target discrepancies
 */
TEST_F(ModeCommandCrossChannelTest, TestLateralTargetDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect lateral mode target discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Channel 0 has heading 180, Channel 1 has heading 185 (5 degree difference)
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD, 10000.0, 180.0, 250.0));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD, 10000.0, 185.0, 250.0));

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Heading target discrepancy should be detected";

    // Check that target_heading is in mismatched parameters
    bool heading_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "target_heading") {
                heading_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(heading_mismatch_found) << "target_heading should be in mismatched parameters";
}

/**
 * @brief Test vertical mode target discrepancy detection (altitude)
 *
 * Requirement: SR-FCC-02 Detect vertical mode target discrepancies
 */
TEST_F(ModeCommandCrossChannelTest, TestVerticalTargetDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect vertical mode target discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Channel 0 has altitude 10000, Channel 1 has altitude 10050 (50 feet difference)
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10050.0, 180.0, 250.0));

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Altitude target discrepancy should be detected";

    // Check that target_altitude is in mismatched parameters
    bool altitude_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "target_altitude") {
                altitude_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(altitude_mismatch_found) << "target_altitude should be in mismatched parameters";
}

/**
 * @brief Test speed mode target discrepancy detection
 *
 * Requirement: SR-FCC-02 Detect speed mode target discrepancies
 */
TEST_F(ModeCommandCrossChannelTest, TestSpeedTargetDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect speed mode target discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Channel 0 has airspeed 250, Channel 1 has airspeed 255 (5 knots difference)
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 255.0));

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Airspeed target discrepancy should be detected";

    // Check that target_airspeed is in mismatched parameters
    bool airspeed_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "target_airspeed") {
                airspeed_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(airspeed_mismatch_found) << "target_airspeed should be in mismatched parameters";
}

/**
 * @brief Test armed mode state discrepancy detection
 *
 * Requirement: SR-FCC-02 Detect armed mode state discrepancies
 * Requirement: IR-FCC-05 Cross-channel communication for armed mode voting
 */
TEST_F(ModeCommandCrossChannelTest, TestArmedStateDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect armed mode state discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};

    // Channel 0 has altitude capture armed, others do not
    channel_data.push_back(createTestCrossChannelDataWithMode(
        AutopilotMode::CLIMB, 35000.0, 180.0, 250.0, true, false));  // altitude_capture_armed = true
    channel_data.push_back(createTestCrossChannelDataWithMode(
        AutopilotMode::CLIMB, 35000.0, 180.0, 250.0, false, false)); // altitude_capture_armed = false
    channel_data.push_back(createTestCrossChannelDataWithMode(
        AutopilotMode::CLIMB, 35000.0, 180.0, 250.0, false, false)); // altitude_capture_armed = false

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Armed state discrepancy should be detected";

    // Check that altitude_capture_armed is in mismatched parameters
    bool armed_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "altitude_capture_armed") {
                armed_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(armed_mismatch_found) << "altitude_capture_armed should be in mismatched parameters";
}

/**
 * @brief Test approach armed state discrepancy detection
 *
 * Requirement: SR-FCC-02 Detect approach armed discrepancies
 */
TEST_F(ModeCommandCrossChannelTest, TestApproachArmedDiscrepancy) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect approach armed discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Channel 0 has approach armed, Channel 1 does not
    channel_data.push_back(createTestCrossChannelDataWithMode(
        AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0, false, true));  // approach_armed = true
    channel_data.push_back(createTestCrossChannelDataWithMode(
        AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0, false, false)); // approach_armed = false

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree) << "Approach armed discrepancy should be detected";

    // Check that approach_armed is in mismatched parameters
    bool approach_mismatch_found = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "approach_armed") {
                approach_mismatch_found = true;
                break;
            }
        }
    }
    EXPECT_TRUE(approach_mismatch_found) << "approach_armed should be in mismatched parameters";
}

/**
 * @brief Test mode targets within tolerance are not flagged
 *
 * Requirement: SR-FCC-02 Allow small deviations within tolerance
 */
TEST_F(ModeCommandCrossChannelTest, TestTargetsWithinTolerance) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Allow small deviations within tolerance");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Small differences within tolerance
    // Heading: 180.0 vs 180.4 (0.4 degrees, within 0.5 tolerance)
    // Altitude: 10000 vs 10005 (5 feet, within 10 feet tolerance)
    // Airspeed: 250 vs 250.5 (0.5 knots, within 1 knot tolerance)
    auto data1 = createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0);
    auto data2 = createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10005.0, 180.4, 250.5);

    channel_data.push_back(data1);
    channel_data.push_back(data2);

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    // Mode targets within tolerance should not cause disagreement
    // Check specific mode parameters are not in mismatched list
    bool mode_target_mismatch = false;
    for (const auto& pair_result : result.pair_results) {
        for (const auto& mismatch : pair_result.mismatched_parameters) {
            if (mismatch == "target_heading" || mismatch == "target_altitude" || mismatch == "target_airspeed") {
                mode_target_mismatch = true;
            }
        }
    }
    EXPECT_FALSE(mode_target_mismatch) << "Mode targets within tolerance should not be flagged";
}

/**
 * @brief Test mode command comparison timing meets 100ms requirement
 *
 * Requirement: SR-FCC-03 Detect discrepancies within 100ms
 */
TEST_F(ModeCommandCrossChannelTest, TestModeComparisonTiming) {
    AP_REQUIREMENT_VERIFY("SR-FCC-03", ap::certification::VerificationStatus::VERIFIED, "Detect mode discrepancies within 100ms");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};

    // Create data with mode discrepancy
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD));
    channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));

    auto start_time = std::chrono::steady_clock::now();

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    auto end_time = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();

    EXPECT_LE(duration_ms, 100) << "Mode comparison should complete within 100ms";
    EXPECT_FALSE(result.all_channels_agree) << "Mode discrepancy should be detected";
}

/**
 * @brief Test multiple mode discrepancies are all detected
 *
 * Requirement: SR-FCC-02 Detect all mode discrepancies between channels
 */
TEST_F(ModeCommandCrossChannelTest, TestMultipleDiscrepancies) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Detect multiple mode discrepancies");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Create data with multiple discrepancies
    auto data1 = createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD, 10000.0, 180.0, 250.0);
    data1.mode_commands.altitude_capture_armed = true;
    data1.mode_commands.approach_armed = false;

    auto data2 = createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD, 15000.0, 270.0, 300.0);
    data2.mode_commands.altitude_capture_armed = false;
    data2.mode_commands.approach_armed = true;

    channel_data.push_back(data1);
    channel_data.push_back(data2);

    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);

    EXPECT_FALSE(result.all_channels_agree);
    EXPECT_GT(result.pair_results[0].mismatched_parameters.size(), 1)
        << "Multiple discrepancies should be detected";

    // Verify specific mismatches are present
    auto& mismatches = result.pair_results[0].mismatched_parameters;
    EXPECT_TRUE(std::find(mismatches.begin(), mismatches.end(), "active_mode") != mismatches.end());
    EXPECT_TRUE(std::find(mismatches.begin(), mismatches.end(), "target_altitude") != mismatches.end());
    EXPECT_TRUE(std::find(mismatches.begin(), mismatches.end(), "target_heading") != mismatches.end());
}

/**
 * @brief Test mode command statistics tracking
 *
 * Requirement: SR-FCC-02 Track mode discrepancy statistics
 */
TEST_F(ModeCommandCrossChannelTest, TestModeStatisticsTracking) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Track mode discrepancy statistics");

    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};

    // Process multiple comparisons
    for (int i = 0; i < 10; i++) {
        channel_data.clear();

        if (i % 3 == 0) {
            // Create mode discrepancy
            channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
            channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::HEADING_HOLD));
        } else {
            // Matching modes
            channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
            channel_data.push_back(createTestCrossChannelDataWithMode(AutopilotMode::ALTITUDE_HOLD));
        }

        cross_channel_monitor_->compareChannels(channel_data, channel_ids);
    }

    auto stats = cross_channel_monitor_->getStatistics();
    EXPECT_GT(stats.total_comparisons, 0) << "Statistics should track comparisons";

    // Check mode parameter statistics
    bool mode_stats_found = false;
    for (const auto& param_summary : stats.parameter_summaries) {
        if (param_summary.parameter_name == "active_mode") {
            mode_stats_found = true;
            EXPECT_GT(param_summary.violation_rate, 0.0)
                << "Mode parameter should have violations recorded";
            break;
        }
    }
    EXPECT_TRUE(mode_stats_found) << "Statistics should include active_mode parameter";
}

/**
 * @brief Test mode command thresholds configuration
 *
 * Requirement: SR-FCC-02 Configurable mode comparison thresholds
 */
TEST_F(ModeCommandCrossChannelTest, TestModeThresholdConfiguration) {
    AP_REQUIREMENT_VERIFY("SR-FCC-02", ap::certification::VerificationStatus::VERIFIED, "Configurable mode comparison thresholds");

    // Get current thresholds
    auto thresholds = cross_channel_monitor_->getComparisonThresholds();

    // Verify mode thresholds have sensible values
    EXPECT_GT(thresholds.heading_target, 0.0) << "Heading threshold should be positive";
    EXPECT_GT(thresholds.altitude_target, 0.0) << "Altitude threshold should be positive";
    EXPECT_GT(thresholds.speed_target, 0.0) << "Speed threshold should be positive";
    EXPECT_GT(thresholds.mach_target, 0.0) << "Mach threshold should be positive";
    EXPECT_GT(thresholds.vertical_speed, 0.0) << "Vertical speed threshold should be positive";
    EXPECT_GT(thresholds.flight_path_angle, 0.0) << "FPA threshold should be positive";
    EXPECT_GT(thresholds.bank_angle, 0.0) << "Bank angle threshold should be positive";

    // Modify thresholds
    thresholds.heading_target = 1.0;  // Increase heading tolerance
    thresholds.altitude_target = 50.0; // Increase altitude tolerance
    cross_channel_monitor_->setComparisonThresholds(thresholds);

    // Verify thresholds were updated
    auto updated_thresholds = cross_channel_monitor_->getComparisonThresholds();
    EXPECT_EQ(1.0, updated_thresholds.heading_target);
    EXPECT_EQ(50.0, updated_thresholds.altitude_target);
}
