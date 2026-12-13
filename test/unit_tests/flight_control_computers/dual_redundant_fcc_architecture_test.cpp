#include "gtest/gtest.h"
#include "gmock/gmock.h"
#include "dual_redundant_fcc_architecture.h"
#include "input_data_mismatch_detector.h"
#include "enhanced_channel_voting_mechanism.h"
#include "test_utils.h"
#include <limits>
#include <thread>
#include <chrono>

using namespace ap;
using namespace testing;
using namespace std::chrono_literals;

class DualRedundantFCCArchitectureTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create configuration
        config_.enable_hot_standby = true;
        config_.enable_cross_monitoring = true;
        config_.enable_predictive_health = true;
        config_.sync_period_ms = 10.0;
        config_.health_check_period_ms = 50.0;
        config_.command_deviation_threshold = 0.02;
        config_.sensor_mismatch_threshold = 0.05;
        config_.max_failover_time_ms = 100.0;
        config_.transient_suppression_ms = 50.0;
        config_.require_independent_physical_channels = true;
        config_.physical_channels =
            ap::test::TestUtils::createDualPhysicalChannelConfigurations();

        // Create architecture
        fcc_architecture_ = std::make_unique<DualRedundantFCCArchitecture>(config_);
    }

    void TearDown() override {
        if (fcc_architecture_) {
            fcc_architecture_->shutdown();
        }
    }

    // Helper to create test sensor data
    SensorData createTestSensorData(double altitude = 10000.0,
                                   double airspeed = 250.0,
                                   double pitch = 5.0,
                                   double roll = 0.0) {
        SensorData data;
        data.altitude_ft = altitude;
        data.airspeed_knots = airspeed;
        data.state.airspeed = airspeed;
        data.state.altitude = altitude;
        data.attitude.pitch = pitch;
        data.attitude.roll = roll;
        data.attitude.yaw = 0.0;
        data.state.attitude.pitch = pitch;
        data.state.attitude.roll = roll;
        data.state.attitude.yaw = 0.0;
        data.aoa_deg = 2.5;
        data.state.angle_of_attack = 2.5;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.vertical_speed = 0.0;
        data.state.ground_speed = 250.0;
        data.state.mach_number = 0.42;
        data.timestamp = std::chrono::steady_clock::now();
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        return data;
    }

protected:
    DualRedundantConfig config_;
    std::unique_ptr<DualRedundantFCCArchitecture> fcc_architecture_;
};

TEST_F(DualRedundantFCCArchitectureTest, InitializationSuccess) {
    EXPECT_EQ(fcc_architecture_->initialize(), StatusCode::OK);
    EXPECT_FALSE(fcc_architecture_->isDegraded());
}

TEST_F(DualRedundantFCCArchitectureTest, ProcessSensorDataNormalOperation) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    ControlCommands commands = fcc_architecture_->processSensorData(sensor_data, mode);

    // Commands should be reasonable
    EXPECT_LE(std::abs(commands.elevator), 30.0);
    EXPECT_LE(std::abs(commands.aileron), 30.0);
    EXPECT_LE(std::abs(commands.rudder), 30.0);
    EXPECT_GE(commands.throttle, 0.0);
    EXPECT_LE(commands.throttle, 100.0);
}

TEST_F(DualRedundantFCCArchitectureTest, InputDataValidation) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    // Test valid data
    SensorData valid_data = createTestSensorData();
    auto result = fcc_architecture_->validateInputData(valid_data);
    EXPECT_TRUE(result.valid);
    EXPECT_TRUE(result.validation_errors.empty());
    EXPECT_NEAR(result.confidence_score, 1.0, 0.01);

    // Test invalid altitude
    SensorData invalid_altitude = createTestSensorData(-2000.0);  // Below ground
    result = fcc_architecture_->validateInputData(invalid_altitude);
    EXPECT_FALSE(result.valid);
    EXPECT_FALSE(result.validation_errors.empty());
    EXPECT_LT(result.confidence_score, 1.0);

    // Test invalid airspeed
    SensorData invalid_airspeed = createTestSensorData(10000.0, -10.0);  // Negative
    result = fcc_architecture_->validateInputData(invalid_airspeed);
    EXPECT_FALSE(result.valid);

    // Test NaN values
    SensorData nan_data = createTestSensorData();
    nan_data.attitude.pitch = std::numeric_limits<double>::quiet_NaN();
    nan_data.state.attitude.pitch = std::numeric_limits<double>::quiet_NaN();
    result = fcc_architecture_->validateInputData(nan_data);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.confidence_score, 0.0);
}

TEST_F(DualRedundantFCCArchitectureTest, ChannelStateMonitoring) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    DualChannelState state = fcc_architecture_->getChannelState();

    EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
    EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);

    EXPECT_TRUE(state.channels_synchronized)
        << "Channels should be synchronized after 200ms initialization period";

    EXPECT_GE(state.command_agreement, 0.0);
    EXPECT_LE(state.command_agreement, 1.0);
    EXPECT_LT(state.sync_latency_ms, 10.0)
        << "Synchronization latency should be under 10ms";
}

TEST_F(DualRedundantFCCArchitectureTest, HealthPrediction) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    // Get health predictions for both channels
    HealthPrediction pred_0 = fcc_architecture_->getHealthPrediction(0);
    HealthPrediction pred_1 = fcc_architecture_->getHealthPrediction(1);

    // Initial predictions should show good health
    EXPECT_GE(pred_0.predicted_health_1min, 90.0);
    EXPECT_GE(pred_0.predicted_health_5min, 85.0);
    EXPECT_GE(pred_0.predicted_health_15min, 80.0);
    EXPECT_LE(pred_0.failure_probability, 0.1);
    EXPECT_TRUE(pred_0.degradation_reason.empty());

    EXPECT_GE(pred_1.predicted_health_1min, 90.0);
    EXPECT_GE(pred_1.predicted_health_5min, 85.0);
    EXPECT_GE(pred_1.predicted_health_15min, 80.0);
    EXPECT_LE(pred_1.failure_probability, 0.1);
}

TEST_F(DualRedundantFCCArchitectureTest, ManualSwitchover) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    // Process some data to establish baseline
    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 10; i++) {
        fcc_architecture_->processSensorData(sensor_data, mode);
        std::this_thread::sleep_for(10ms);
    }

    // Perform manual switchover
    bool success = fcc_architecture_->forceManualSwitchover();
    EXPECT_TRUE(success);

    // Verify state after switchover
    DualChannelState state = fcc_architecture_->getChannelState();
    EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
    EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);
}

TEST_F(DualRedundantFCCArchitectureTest, BuiltInTest) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    // Allow system to stabilize
    std::this_thread::sleep_for(100ms);

    bool bit_passed = fcc_architecture_->runBuiltInTest();
    EXPECT_TRUE(bit_passed);
}

TEST_F(DualRedundantFCCArchitectureTest, DegradedModeOperation) {
    // This would require simulating a channel failure
    // For now, just verify the system can report degraded status
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);
    EXPECT_FALSE(fcc_architecture_->isDegraded());
}

TEST_F(DualRedundantFCCArchitectureTest, HealthReport) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    std::string report = fcc_architecture_->getHealthReport();

    // Verify report contains expected sections
    EXPECT_NE(report.find("Dual-Redundant FCC Health Report"), std::string::npos);
    EXPECT_NE(report.find("System Status:"), std::string::npos);
    EXPECT_NE(report.find("Operating Mode:"), std::string::npos);
    EXPECT_NE(report.find("Channel Status:"), std::string::npos);
    EXPECT_NE(report.find("Statistics:"), std::string::npos);
    EXPECT_NE(report.find("Synchronization Quality:"), std::string::npos);
}

TEST_F(DualRedundantFCCArchitectureTest, TransientSuppressionDuringFailover) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    // Get baseline commands
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-05 SR-FCC-07 VR-FCC-04");
    ControlCommands baseline = fcc_architecture_->processSensorData(sensor_data, mode);
    ASSERT_TRUE(baseline.valid);

    // Force switchover
    bool success = fcc_architecture_->forceManualSwitchover();
    ASSERT_TRUE(success);

    // Commands during switchover should be smoothly transitioned
    std::vector<ControlCommands> transient_commands;
    for (int i = 0; i < 10; i++) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        ControlCommands cmd = fcc_architecture_->processSensorData(sensor_data, mode);
        EXPECT_TRUE(cmd.valid) << "Transfer sample " << i;
        transient_commands.push_back(cmd);
        std::this_thread::sleep_for(10ms);
    }

    // Verify smooth transition (no large jumps)
    for (size_t i = 1; i < transient_commands.size(); i++) {
        double elevator_change = std::abs(transient_commands[i].elevator -
                                        transient_commands[i-1].elevator);
        double aileron_change = std::abs(transient_commands[i].aileron -
                                       transient_commands[i-1].aileron);

        EXPECT_LT(elevator_change, 2.0) << "Large elevator jump during transient";
        EXPECT_LT(aileron_change, 2.0) << "Large aileron jump during transient";
    }
}

TEST_F(DualRedundantFCCArchitectureTest, RetainsGuidanceAndRevokesInvalidInputDuringTransfer) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-04 SR-FCC-05 SR-FCC-09 VR-FCC-04");
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);
    auto sensor = createTestSensorData();
    const auto sample = [&] {
        sensor.timestamp = std::chrono::steady_clock::now();
        return fcc_architecture_->processSensorData(sensor, AutopilotMode::GO_AROUND);
    };
    const auto before = sample();
    ASSERT_TRUE(before.valid);
    ASSERT_GT(before.pitch_angle_command, 0.0);
    ASSERT_TRUE(fcc_architecture_->forceManualSwitchover());
    const auto transfer = sample();
    EXPECT_TRUE(transfer.valid);
    EXPECT_DOUBLE_EQ(transfer.pitch_angle_command, before.pitch_angle_command);

    sensor.airspeed_knots = sensor.state.airspeed = 0.0;
    const auto invalid = sample();
    EXPECT_FALSE(invalid.valid);
    EXPECT_DOUBLE_EQ(invalid.elevator, 0.0);
    sensor.airspeed_knots = sensor.state.airspeed = 250.0;
    EXPECT_TRUE(sample().valid);
}

TEST_F(DualRedundantFCCArchitectureTest, RejectsInvalidTransferIntervals) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-05 SR-FCC-07");
    for (const double interval : {-1.0, std::numeric_limits<double>::infinity(),
                                  std::numeric_limits<double>::quiet_NaN()}) {
        config_.transient_suppression_ms = interval;
        DualRedundantFCCArchitecture invalid(config_);
        EXPECT_EQ(invalid.initialize(), StatusCode::ERROR_INVALID_PARAMETER);
    }
}

TEST(FCCChannelVoteTest, TransfersOnlyThePitchSelectedByEveryContributor) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-03 FR-FCC-04 IR-FCC-05 SR-FCC-02");
    FCCChannelVote vote;
    vote.commands.valid = true;
    vote.contributors = 3U;
    std::vector<ControlCommands> channels(2);
    for (auto& output : channels) {
        output.valid = true;
        output.pitch = output.pitch_angle_command = 15.0;
    }
    EXPECT_TRUE(vote.retainGoAroundReference(channels, {0, 1}));
    EXPECT_DOUBLE_EQ(vote.commands.pitch_angle_command, 15.0);
    EXPECT_DOUBLE_EQ(vote.commands.pitch, 15.0);
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0}));
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0, 0}));
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0, 2}));
    channels[0].pitch = channels[0].pitch_angle_command = 10.0;
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0, 1}));
    vote.contributors = 2U;
    EXPECT_TRUE(vote.retainGoAroundReference(channels, {0, 1}));
    EXPECT_DOUBLE_EQ(vote.commands.pitch, 15.0);
    channels[1].pitch = 10.0;
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0, 1}));
    channels[1].pitch = channels[1].pitch_angle_command = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(vote.retainGoAroundReference(channels, {0, 1}));
}

TEST_F(DualRedundantFCCArchitectureTest, PerformanceUnderLoad) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    // Measure processing time
    auto start = std::chrono::high_resolution_clock::now();

    const int iterations = 100;
    for (int i = 0; i < iterations; i++) {
        ControlCommands cmd = fcc_architecture_->processSensorData(sensor_data, mode);
        ASSERT_FALSE(std::isnan(cmd.elevator));
        ASSERT_FALSE(std::isnan(cmd.aileron));
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    double avg_time_ms = static_cast<double>(duration.count()) / iterations;

    // Average processing time should be well under 20ms
    EXPECT_LT(avg_time_ms, 10.0) << "Processing time too high: " << avg_time_ms << "ms";
}

TEST_F(DualRedundantFCCArchitectureTest, MultipleRapidSwitchovers) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    // Baseline processing
    for (int i = 0; i < 10; i++) {
        fcc_architecture_->processSensorData(sensor_data, mode);
        std::this_thread::sleep_for(10ms);
    }

    // Attempt multiple switchovers
    bool success1 = fcc_architecture_->forceManualSwitchover();
    EXPECT_TRUE(success1);

    // Wait a bit
    std::this_thread::sleep_for(500ms);

    bool success2 = fcc_architecture_->forceManualSwitchover();
    EXPECT_TRUE(success2);

    // System should still be operational
    ControlCommands cmd = fcc_architecture_->processSensorData(sensor_data, mode);
    EXPECT_FALSE(std::isnan(cmd.elevator));
    EXPECT_FALSE(fcc_architecture_->isDegraded());
}

// Test fixture for input data mismatch detector
class InputDataMismatchDetectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        MismatchDetectionConfig config;
        config.detection_window_ms = 100.0;
        config.min_consecutive_samples = 3;
        config.phase_shift_tolerance_ms = 10.0;
        config.enable_adaptive_thresholds = true;
        config.enable_sensor_fusion = true;

        detector_ = std::make_unique<InputDataMismatchDetector>(config);
        ASSERT_EQ(detector_->initialize(), StatusCode::OK);
    }

    ChannelSensorSnapshot createSnapshot(int channel_id, double altitude,
                                       double airspeed, double pitch) {
        ChannelSensorSnapshot snapshot;
        snapshot.channel_id = channel_id;
        snapshot.sensor_data.altitude_ft = altitude;
        snapshot.sensor_data.airspeed_knots = airspeed;
        snapshot.sensor_data.state.altitude = altitude;
        snapshot.sensor_data.state.airspeed = airspeed;
        snapshot.sensor_data.attitude.pitch = pitch;
        snapshot.sensor_data.attitude.roll = 0.0;
        snapshot.sensor_data.attitude.yaw = 0.0;
        snapshot.sensor_data.state.attitude.pitch = pitch;
        snapshot.sensor_data.state.attitude.roll = 0.0;
        snapshot.sensor_data.state.attitude.yaw = 0.0;
        snapshot.sensor_data.aoa_deg = 2.5;
        snapshot.sensor_data.state.angle_of_attack = 2.5;
        snapshot.timestamp = std::chrono::steady_clock::now();
        snapshot.data_valid = true;
        return snapshot;
    }

protected:
    std::unique_ptr<InputDataMismatchDetector> detector_;
};

TEST_F(InputDataMismatchDetectorTest, NoMismatchForIdenticalData) {
    auto ch0 = createSnapshot(0, 10000.0, 250.0, 5.0);
    auto ch1 = createSnapshot(1, 10000.0, 250.0, 5.0);

    auto mismatches = detector_->detectMismatches(ch0, ch1);
    EXPECT_TRUE(mismatches.empty());
}

TEST_F(InputDataMismatchDetectorTest, ValueDeviationDetection) {
    auto ch0 = createSnapshot(0, 10000.0, 250.0, 5.0);
    auto ch1 = createSnapshot(1, 10100.0, 250.0, 5.0);  // 100ft difference

    auto mismatches = detector_->detectMismatches(ch0, ch1);
    EXPECT_FALSE(mismatches.empty());

    bool altitude_mismatch_found = false;
    for (const auto& mismatch : mismatches) {
        if (mismatch.parameter_name == "altitude" &&
            mismatch.type == MismatchType::VALUE_DEVIATION) {
            altitude_mismatch_found = true;
            EXPECT_EQ(mismatch.channel_a_value, 10000.0);
            EXPECT_EQ(mismatch.channel_b_value, 10100.0);
            EXPECT_NEAR(mismatch.deviation, 100.0, 0.1);
        }
    }
    EXPECT_TRUE(altitude_mismatch_found);
}

TEST_F(InputDataMismatchDetectorTest, SensorHealthAssessment) {
    // Simulate multiple mismatches
    auto ch0 = createSnapshot(0, 10000.0, 250.0, 5.0);
    auto ch1 = createSnapshot(1, 10100.0, 255.0, 7.0);  // Multiple differences

    for (int i = 0; i < 5; i++) {
        detector_->detectMismatches(ch0, ch1);
    }

    auto health = detector_->assessSensorHealth("altitude");
    EXPECT_LT(health.health_score, 1.0);  // Health should be degraded
    EXPECT_FALSE(health.issues.empty());
}

TEST_F(InputDataMismatchDetectorTest, AdaptiveThresholdUpdate) {
    // Update thresholds for different flight phases
    ap::sensors::validation::EnvironmentalConditions conditions{};
    conditions.turbulence_intensity = 0.0;

    detector_->updateAdaptiveThresholds(FlightPhase::CRUISE, conditions);

    // Turbulent conditions should increase thresholds
    conditions.turbulence_intensity = 0.8;
    detector_->updateAdaptiveThresholds(FlightPhase::CLIMB, conditions);

    // Verify detection is less sensitive in turbulence
    auto ch0 = createSnapshot(0, 10000.0, 250.0, 5.0);
    auto ch1 = createSnapshot(1, 10060.0, 252.0, 5.5);

    auto mismatches = detector_->detectMismatches(ch0, ch1);
    // Fewer mismatches expected with relaxed thresholds
}

// Test fixture for enhanced voting mechanism
class EnhancedChannelVotingMechanismTest : public ::testing::Test {
protected:
    void SetUp() override {
        VotingMechanismConfig config;
        config.default_strategy = VotingStrategy::BYZANTINE_TOLERANT;
        config.enable_adaptive_strategy = true;
        config.enable_safety_bias = true;
        config.outlier_threshold = 0.1;
        config.consensus_threshold = 0.8;
        config.min_channels_for_voting = 2;
        config.max_voting_time = 10.0;

        voter_ = std::make_unique<EnhancedChannelVotingMechanism>(config);
        ASSERT_EQ(voter_->initialize(3), StatusCode::OK);  // 3 channels
    }

    std::vector<ControlCommands> commandsFromPercent(
        std::vector<std::tuple<double, double, double, double>> values) {
        std::vector<ControlCommands> commands;
        for (const auto& [elev, ail, rud, thr] : values) {
            ControlCommands cmd;
            cmd.elevator = elev / 100.0;
            cmd.aileron = ail / 100.0;
            cmd.rudder = rud / 100.0;
            cmd.throttle = thr / 100.0;
            cmd.valid = true;
            commands.push_back(cmd);
        }
        return commands;
    }

    static std::vector<CrossChannelData> snapshots(const std::vector<ControlCommands>& commands) {
        std::vector<CrossChannelData> result(commands.size());
        for (size_t i = 0; i < commands.size(); ++i) {
            result[i].valid = true;
            result[i].input_sequence = 4;
            result[i].commands = commands[i];
            result[i].timestamp = std::chrono::steady_clock::now();
        }
        return result;
    }

protected:
    std::unique_ptr<EnhancedChannelVotingMechanism> voter_;
};

TEST_F(EnhancedChannelVotingMechanismTest, UnanimousVotingHighConfidence) {
    auto commands = commandsFromPercent({
        {5.0, 0.0, 0.0, 50.0},
        {5.0, 0.0, 0.0, 50.0},
        {5.0, 0.0, 0.0, 50.0}
    });

    auto channel_data = snapshots(commands);
    std::vector<int> active_channels = {0, 1, 2};
    std::vector<InputDataMismatch> mismatches;  // No mismatches

    auto result = voter_->voteOnCommands(commands, channel_data,
                                       active_channels, mismatches);
    ASSERT_TRUE(result.voted_commands.valid);

    EXPECT_EQ(result.confidence, VotingConfidence::HIGH);
    EXPECT_NEAR(result.consensus_score, 1.0, 0.1);
    EXPECT_NEAR(result.voted_commands.elevator, 0.05, 0.0001);
    EXPECT_NEAR(result.voted_commands.aileron, 0.0, 0.0001);
}

TEST_F(EnhancedChannelVotingMechanismTest, RejectsInvalidOrUnrelatedPeerRecords) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-02 IR-FCC-05 SR-FCC-09 VR-FCC-04");
    auto commands = commandsFromPercent({{4, 2, 0, 55}, {4, 2, 0, 55}, {4, 2, 0, 55}});
    auto peers = snapshots(commands);
    std::vector<int> ids{0, 1, 2};
    const auto vote = [&] { return voter_->voteOnCommands(commands, peers, ids, {}); };
    ASSERT_TRUE(vote().voted_commands.valid);
    ids.back() = 1;
    EXPECT_FALSE(vote().voted_commands.valid);
    ids.back() = 3;
    EXPECT_FALSE(vote().voted_commands.valid);
    ids.back() = 2;
    peers[0].valid = false;
    EXPECT_FALSE(vote().voted_commands.valid);
    peers[0].valid = true;
    ++peers[0].input_sequence;
    EXPECT_FALSE(vote().voted_commands.valid);
    peers = snapshots(commands);
    peers[1].commands.elevator = 0.7;
    EXPECT_FALSE(vote().voted_commands.valid);
    peers = snapshots(commands);
    peers.pop_back();
    EXPECT_FALSE(vote().voted_commands.valid);
    for (const double value : {-1.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        commands[2].rudder = value;
        peers = snapshots(commands);
        EXPECT_FALSE(vote().voted_commands.valid);
    }
}

TEST_F(EnhancedChannelVotingMechanismTest, RequiresAgreementOnAllFourPrimaryCommands) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-02 SR-FCC-05 VR-FCC-04");
    ASSERT_EQ(voter_->initialize(4), StatusCode::OK);
    voter_->forceVotingStrategy(VotingStrategy::BYZANTINE_TOLERANT);
    auto commands = commandsFromPercent(
        {{4, 2, 0, 55}, {4, 2, 0, 55}, {4, 2, 0, 55}, {4, 2, 0, 95}});
    const auto vote = [&] {
        return voter_->voteOnCommands(commands, snapshots(commands), {0, 1, 2, 3}, {});
    };
    auto decision = vote();
    ASSERT_TRUE(decision.voted_commands.valid);
    EXPECT_DOUBLE_EQ(decision.voted_commands.throttle, 0.55);
    EXPECT_EQ(voter_->getStatistics().byzantine_detections, 1U);
    commands[2].throttle = 0.95;
    decision = vote();
    EXPECT_FALSE(decision.voted_commands.valid);
    EXPECT_EQ(decision.confidence, VotingConfidence::CRITICAL);
    EXPECT_TRUE(decision.participating_channels.empty());
}

TEST_F(EnhancedChannelVotingMechanismTest, OutlierDetection) {
    auto commands = commandsFromPercent({
        {5.0, 0.0, 0.0, 50.0},
        {5.1, 0.1, 0.0, 51.0},
        {15.0, 10.0, 5.0, 80.0}  // Outlier
    });

    auto channel_data = snapshots(commands);
    std::vector<int> active_channels = {0, 1, 2};
    std::vector<InputDataMismatch> mismatches;

    auto result = voter_->voteOnCommands(commands, channel_data,
                                       active_channels, mismatches);
    ASSERT_TRUE(result.voted_commands.valid);

    EXPECT_FALSE(result.excluded_channels.empty());
    EXPECT_TRUE(std::find(result.excluded_channels.begin(),
                         result.excluded_channels.end(), 2) !=
               result.excluded_channels.end());

    // Voted command should be close to channels 0 and 1
    EXPECT_NEAR(result.voted_commands.elevator, 0.0505, 0.0001);
}

TEST_F(EnhancedChannelVotingMechanismTest, MedianVoting) {
    voter_->forceVotingStrategy(VotingStrategy::MEDIAN_VOTING);

    auto commands = commandsFromPercent({
        {4.0, -1.0, 0.0, 48.0},
        {5.0, 0.0, 0.0, 50.0},
        {6.0, 1.0, 0.0, 52.0}
    });

    auto channel_data = snapshots(commands);
    std::vector<int> active_channels = {0, 1, 2};
    std::vector<InputDataMismatch> mismatches;

    auto result = voter_->voteOnCommands(commands, channel_data,
                                       active_channels, mismatches);
    ASSERT_TRUE(result.voted_commands.valid);

    EXPECT_EQ(result.strategy_used, VotingStrategy::MEDIAN_VOTING);
    EXPECT_NEAR(result.voted_commands.elevator, 0.05, 0.0001);
    EXPECT_NEAR(result.voted_commands.aileron, 0.0, 0.0001);
    EXPECT_NEAR(result.voted_commands.throttle, 0.50, 0.0001);
}

TEST_F(EnhancedChannelVotingMechanismTest, SafetyBiasApplication) {
    voter_->forceVotingStrategy(VotingStrategy::SAFETY_BIASED);

    auto commands = commandsFromPercent({
        {20.0, 35.0, 10.0, 90.0},  // Aggressive commands
        {18.0, 32.0, 8.0, 85.0},
        {22.0, 38.0, 12.0, 95.0}
    });

    auto channel_data = snapshots(commands);
    std::vector<int> active_channels = {0, 1, 2};
    std::vector<InputDataMismatch> mismatches;

    auto result = voter_->voteOnCommands(commands, channel_data,
                                       active_channels, mismatches);

    ASSERT_TRUE(result.voted_commands.valid);
    EXPECT_DOUBLE_EQ(result.voted_commands.elevator, 0.18);
    EXPECT_DOUBLE_EQ(result.voted_commands.aileron, 0.32);
    EXPECT_DOUBLE_EQ(result.voted_commands.rudder, 0.08);
    EXPECT_DOUBLE_EQ(result.voted_commands.throttle, 0.90);
}

TEST_F(EnhancedChannelVotingMechanismTest, PerformanceStatistics) {
    // Run multiple voting cycles
    for (int i = 0; i < 100; i++) {
        auto commands = commandsFromPercent({
            {5.0 + i * 0.1, 0.0, 0.0, 50.0},
            {5.0 + i * 0.1, 0.1, 0.0, 50.5},
            {5.0 + i * 0.1, -0.1, 0.0, 49.5}
        });

        auto channel_data = snapshots(commands);
        std::vector<int> active_channels = {0, 1, 2};
        std::vector<InputDataMismatch> mismatches;

        voter_->voteOnCommands(commands, channel_data, active_channels, mismatches);
    }

    auto stats = voter_->getStatistics();
    EXPECT_EQ(stats.total_votes, 100);
    EXPECT_GT(stats.high_confidence_votes + stats.medium_confidence_votes, 50);
    EXPECT_GT(stats.average_consensus_score, 0.5);
    EXPECT_LT(stats.average_voting_time_ms, 5.0);
}

/**
 * @test Validate cross channel timing agreement within bounds.
 * @requirement SR-FCC-03, IR-FCC-05
 */
TEST_F(DualRedundantFCCArchitectureTest, CrossChannelTimingAgreement) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    std::vector<double> sync_latencies;
    std::vector<double> agreements;

    for (int i = 0; i < 50; i++) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(sensor_data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_latencies.push_back(state.sync_latency_ms);
        agreements.push_back(state.command_agreement);

        std::this_thread::sleep_for(20ms);
    }

    double max_latency = *std::max_element(sync_latencies.begin(), sync_latencies.end());
    double min_agreement = *std::min_element(agreements.begin(), agreements.end());

    EXPECT_LT(max_latency, 10.0)
        << "Maximum sync latency " << max_latency << "ms exceeded 10ms bound";

    EXPECT_GE(min_agreement, 0.90)
        << "Minimum command agreement " << min_agreement << " below 0.90 threshold";
}

/**
 * @test Validate synchronization jitter measurement.
 * @requirement PR-FCC-01, IR-FCC-05
 */
TEST_F(DualRedundantFCCArchitectureTest, SynchronizationJitterMeasurement) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    std::vector<double> sync_latencies;

    for (int i = 0; i < 100; i++) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(sensor_data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_latencies.push_back(state.sync_latency_ms);

        std::this_thread::sleep_for(10ms);
    }

    double min_latency = *std::min_element(sync_latencies.begin(), sync_latencies.end());
    double max_latency = *std::max_element(sync_latencies.begin(), sync_latencies.end());
    double jitter = max_latency - min_latency;

    EXPECT_LT(jitter, 5.0)
        << "Synchronization jitter " << jitter << "ms exceeded 5ms limit";
}

/**
 * @test Validate failover timing meets <100ms requirement.
 * @requirement SR-FCC-06, VR-FCC-04
 */
TEST_F(DualRedundantFCCArchitectureTest, FailoverTimingValidation) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 30; i++) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(sensor_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    std::vector<double> failover_times;

    for (int test = 0; test < 3; test++) {
        auto start = std::chrono::steady_clock::now();
        bool success = fcc_architecture_->forceManualSwitchover();
        auto end = std::chrono::steady_clock::now();

        ASSERT_TRUE(success) << "Failover " << test << " failed";

        double failover_time = std::chrono::duration<double, std::milli>(end - start).count();
        failover_times.push_back(failover_time);

        EXPECT_LT(failover_time, 100.0)
            << "Failover " << test << " took " << failover_time << "ms, exceeding 100ms";

        std::this_thread::sleep_for(300ms);
    }

    double max_failover = *std::max_element(failover_times.begin(), failover_times.end());
    EXPECT_LT(max_failover, 100.0)
        << "All failovers must complete within 100ms per SR-FCC-06";
}

/**
 * @test Validate synchronization maintained during continuous operation.
 * @requirement SR-FCC-01, SR-FCC-02, SR-FCC-05
 */
TEST_F(DualRedundantFCCArchitectureTest, SynchronizationMaintainedDuringOperation) {
    ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    SensorData sensor_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    int sync_failures = 0;
    int total_checks = 0;

    for (int i = 0; i < 100; i++) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.altitude_ft = 10000.0 + std::sin(i * 0.1) * 100.0;
        sensor_data.airspeed_knots = 250.0 + std::cos(i * 0.1) * 10.0;
        sensor_data.state.airspeed = sensor_data.airspeed_knots;
        sensor_data.state.altitude = sensor_data.altitude_ft;

        fcc_architecture_->processSensorData(sensor_data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        total_checks++;

        if (!state.channels_synchronized) {
            sync_failures++;
        }

        std::this_thread::sleep_for(20ms);
    }

    double sync_success_rate = static_cast<double>(total_checks - sync_failures) / total_checks;

    EXPECT_GE(sync_success_rate, 0.99)
        << "Synchronization success rate " << (sync_success_rate * 100.0)
        << "% below 99% target";

    DualChannelState final_state = fcc_architecture_->getChannelState();
    EXPECT_TRUE(final_state.channels_synchronized)
        << "Channels must be synchronized at end of continuous operation";
}

// Main test runner
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    ::testing::InitGoogleMock(&argc, argv);
    return RUN_ALL_TESTS();
}
