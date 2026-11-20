/**
 * @file channel_synchronization_timing_validation_test.cpp
 * @brief Unit tests for cross channel timing agreement, synchronization jitter,
 *        and failover timing validation between FCC channels.
 *
 * Requirements addressed:
 *   SR-FCC-03: Input data discrepancy detection within 100ms
 *   SR-FCC-05: Healthy channels continue without transient disruptions
 *   SR-FCC-06: Detect and isolate failed channels within 200ms
 *   SR-FCC-07: No uncommanded control surface movements exceeding 2 degrees
 *   PR-FCC-01: Complete FCC iteration cycle within 20ms
 *   IR-FCC-05: Cross channel communication for redundancy voting
 *   VR-FCC-04: Fault injection demonstrates correct channel failover
 *
 * DAL: A (catastrophic failure condition)
 */

#include "gtest/gtest.h"
#include "gmock/gmock.h"
#include "dual_redundant_fcc_architecture.h"
#include "channel_synchronization.h"
#include "test_utils.h"
#include <thread>
#include <chrono>
#include <vector>
#include <cmath>
#include <numeric>
#include <algorithm>
#include <map>

namespace ap {
namespace test {

using namespace testing;
using namespace std::chrono_literals;

/**
 * @brief Test fixture for channel synchronization timing validation.
 *
 * Validates cross channel timing agreement, synchronization jitter measurement,
 * and failover timing between FCC channels per SR-FCC-03/SR-FCC-06/PR-FCC-01.
 */
class ChannelSynchronizationTimingValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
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
            TestUtils::createDualPhysicalChannelConfigurations();

        fcc_architecture_ = std::make_unique<DualRedundantFCCArchitecture>(config_);
        ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

        std::this_thread::sleep_for(200ms);
    }

    void TearDown() override {
        if (fcc_architecture_) {
            fcc_architecture_->shutdown();
        }
    }

    SensorData createTestSensorData(double altitude = 10000.0,
                                   double airspeed = 250.0,
                                   double pitch = 5.0,
                                   double roll = 0.0) {
        SensorData data;
        data.altitude_ft = altitude;
        data.airspeed_knots = airspeed;
        data.state.altitude = altitude;
        data.state.airspeed = airspeed;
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

    struct TimingStatistics {
        double min_value_ms;
        double max_value_ms;
        double mean_ms;
        double std_dev_ms;
        double jitter_ms;
        int samples_within_spec;
        int total_samples;
    };

    TimingStatistics computeTimingStatistics(const std::vector<double>& samples,
                                             double spec_limit_ms) {
        TimingStatistics stats;
        stats.total_samples = static_cast<int>(samples.size());

        if (samples.empty()) {
            stats.min_value_ms = 0.0;
            stats.max_value_ms = 0.0;
            stats.mean_ms = 0.0;
            stats.std_dev_ms = 0.0;
            stats.jitter_ms = 0.0;
            stats.samples_within_spec = 0;
            return stats;
        }

        stats.min_value_ms = *std::min_element(samples.begin(), samples.end());
        stats.max_value_ms = *std::max_element(samples.begin(), samples.end());
        stats.mean_ms = std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size();

        double variance = 0.0;
        for (double s : samples) {
            variance += (s - stats.mean_ms) * (s - stats.mean_ms);
        }
        stats.std_dev_ms = std::sqrt(variance / samples.size());

        stats.jitter_ms = stats.max_value_ms - stats.min_value_ms;

        stats.samples_within_spec = 0;
        for (double s : samples) {
            if (s <= spec_limit_ms) {
                stats.samples_within_spec++;
            }
        }

        return stats;
    }

protected:
    DualRedundantConfig config_;
    std::unique_ptr<DualRedundantFCCArchitecture> fcc_architecture_;
};

/**
 * @test Validate channels achieve synchronization within startup window.
 * @requirement SR-FCC-01, IR-FCC-05
 */
TEST_F(ChannelSynchronizationTimingValidationTest, ChannelsSynchronizeWithinStartupWindow) {
    DualChannelState state = fcc_architecture_->getChannelState();

    EXPECT_TRUE(state.channels_synchronized)
        << "Channels should be synchronized after 200ms initialization period";

    EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
    EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);
}

/**
 * @test Validate synchronization latency remains within 10ms bounds during operation.
 * @requirement SR-FCC-03, PR-FCC-01
 */
TEST_F(ChannelSynchronizationTimingValidationTest, SyncLatencyWithinBoundsDuringOperation) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    const double MAX_SYNC_LATENCY_MS = 10.0;
    std::vector<double> sync_latencies;

    for (int i = 0; i < 100; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_latencies.push_back(state.sync_latency_ms);

        std::this_thread::sleep_for(20ms);
    }

    auto stats = computeTimingStatistics(sync_latencies, MAX_SYNC_LATENCY_MS);

    EXPECT_LT(stats.max_value_ms, MAX_SYNC_LATENCY_MS)
        << "Maximum sync latency " << stats.max_value_ms
        << "ms exceeded " << MAX_SYNC_LATENCY_MS << "ms limit";

    EXPECT_LT(stats.mean_ms, MAX_SYNC_LATENCY_MS / 2.0)
        << "Mean sync latency " << stats.mean_ms
        << "ms exceeded " << (MAX_SYNC_LATENCY_MS / 2.0) << "ms target";

    EXPECT_EQ(stats.samples_within_spec, stats.total_samples)
        << "Not all samples within spec. Failed: "
        << (stats.total_samples - stats.samples_within_spec) << " of " << stats.total_samples;
}

/**
 * @test Measure and validate synchronization jitter stays within acceptable limits.
 * @requirement PR-FCC-01, IR-FCC-05
 */
TEST_F(ChannelSynchronizationTimingValidationTest, SynchronizationJitterWithinLimits) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    const double MAX_JITTER_MS = 5.0;
    std::vector<double> sync_latencies;

    for (int i = 0; i < 200; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_latencies.push_back(state.sync_latency_ms);

        std::this_thread::sleep_for(10ms);
    }

    auto stats = computeTimingStatistics(sync_latencies, 10.0);

    EXPECT_LT(stats.jitter_ms, MAX_JITTER_MS)
        << "Synchronization jitter " << stats.jitter_ms
        << "ms exceeded " << MAX_JITTER_MS << "ms limit";

    EXPECT_LT(stats.std_dev_ms, MAX_JITTER_MS / 2.0)
        << "Standard deviation " << stats.std_dev_ms
        << "ms indicates high timing variability";
}

/**
 * @test Validate cross channel timing agreement during steady state operation.
 * @requirement SR-FCC-02, SR-FCC-03, IR-FCC-05
 */
TEST_F(ChannelSynchronizationTimingValidationTest, CrossChannelTimingAgreementSteadyState) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    const double MIN_AGREEMENT = 0.95;
    std::vector<double> agreements;

    for (int i = 0; i < 100; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        data.altitude_ft = 10000.0 + std::sin(i * 0.1) * 50.0;
        data.airspeed_knots = 250.0 + std::cos(i * 0.1) * 5.0;
        data.state.airspeed = data.airspeed_knots;

        fcc_architecture_->processSensorData(data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        agreements.push_back(state.command_agreement);

        std::this_thread::sleep_for(20ms);
    }

    double min_agreement = *std::min_element(agreements.begin(), agreements.end());
    double mean_agreement = std::accumulate(agreements.begin(), agreements.end(), 0.0)
                           / agreements.size();

    EXPECT_GE(min_agreement, MIN_AGREEMENT)
        << "Minimum command agreement " << min_agreement
        << " below " << MIN_AGREEMENT << " threshold";

    EXPECT_GE(mean_agreement, 0.98)
        << "Mean command agreement " << mean_agreement
        << " below 0.98 target";

    for (size_t i = 0; i < agreements.size(); i++) {
        EXPECT_TRUE(fcc_architecture_->getChannelState().channels_synchronized)
            << "Channels lost synchronization at iteration " << i;
    }
}

/**
 * @test Validate failover timing meets <100ms requirement per SR-FCC-06.
 * @requirement SR-FCC-06, VR-FCC-04
 */
TEST_F(ChannelSynchronizationTimingValidationTest, FailoverTimingWithin100ms) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 50; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    const double MAX_FAILOVER_TIME_MS = 100.0;
    std::vector<double> failover_times;

    for (int test = 0; test < 5; test++) {
        auto failover_start = std::chrono::steady_clock::now();
        bool success = fcc_architecture_->forceManualSwitchover();
        auto failover_end = std::chrono::steady_clock::now();

        ASSERT_TRUE(success) << "Failover " << test << " failed";

        double failover_time = std::chrono::duration<double, std::milli>(
            failover_end - failover_start).count();
        failover_times.push_back(failover_time);

        EXPECT_LT(failover_time, MAX_FAILOVER_TIME_MS)
            << "Failover " << test << " took " << failover_time
            << "ms, exceeding " << MAX_FAILOVER_TIME_MS << "ms requirement";

        DualChannelState state = fcc_architecture_->getChannelState();
        EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
        EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);

        std::this_thread::sleep_for(500ms);
    }

    auto stats = computeTimingStatistics(failover_times, MAX_FAILOVER_TIME_MS);

    EXPECT_EQ(stats.samples_within_spec, stats.total_samples)
        << "All failovers must complete within " << MAX_FAILOVER_TIME_MS << "ms";

    EXPECT_LT(stats.mean_ms, 50.0)
        << "Mean failover time " << stats.mean_ms
        << "ms should be well under limit for margin";
}

/**
 * @test Validate synchronization maintained during and after failover.
 * @requirement SR-FCC-05, SR-FCC-06, VR-FCC-04
 */
TEST_F(ChannelSynchronizationTimingValidationTest, SynchronizationMaintainedThroughFailover) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 30; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    DualChannelState pre_failover_state = fcc_architecture_->getChannelState();
    ASSERT_TRUE(pre_failover_state.channels_synchronized)
        << "Channels must be synchronized before failover test";

    bool success = fcc_architecture_->forceManualSwitchover();
    ASSERT_TRUE(success);

    std::vector<bool> sync_status;
    std::vector<double> sync_latencies;

    for (int i = 0; i < 20; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_status.push_back(state.channels_synchronized);
        sync_latencies.push_back(state.sync_latency_ms);

        std::this_thread::sleep_for(20ms);
    }

    int sync_restored_at = -1;
    for (size_t i = 0; i < sync_status.size(); i++) {
        if (sync_status[i]) {
            sync_restored_at = static_cast<int>(i);
            break;
        }
    }

    double sync_restore_time_ms = sync_restored_at * 20.0;
    EXPECT_LE(sync_restore_time_ms, 100.0)
        << "Synchronization should be restored within 100ms after failover";

    EXPECT_TRUE(sync_status.back())
        << "Channels should be synchronized at end of test";

    double final_latency = sync_latencies.back();
    EXPECT_LT(final_latency, 10.0)
        << "Final sync latency " << final_latency
        << "ms should be under 10ms after failover";
}

/**
 * @test Validate timing consistency across multiple rapid failovers.
 * @requirement SR-FCC-06, SR-FCC-07, VR-FCC-04
 */
TEST_F(ChannelSynchronizationTimingValidationTest, RapidFailoverTimingConsistency) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 30; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    const int NUM_FAILOVERS = 10;
    std::vector<double> failover_times;
    std::vector<double> resync_times;

    for (int f = 0; f < NUM_FAILOVERS; f++) {
        auto start = std::chrono::steady_clock::now();
        bool success = fcc_architecture_->forceManualSwitchover();
        auto failover_done = std::chrono::steady_clock::now();

        ASSERT_TRUE(success) << "Failover " << f << " failed";

        double failover_ms = std::chrono::duration<double, std::milli>(
            failover_done - start).count();
        failover_times.push_back(failover_ms);

        auto resync_start = std::chrono::steady_clock::now();
        bool synced = false;
        while (!synced) {
            data.timestamp = std::chrono::steady_clock::now();
            fcc_architecture_->processSensorData(data, mode);
            std::this_thread::sleep_for(10ms);

            DualChannelState state = fcc_architecture_->getChannelState();
            synced = state.channels_synchronized;

            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double, std::milli>(now - resync_start).count();
            if (elapsed > 500.0) {
                FAIL() << "Resync timeout after failover " << f;
            }
        }

        auto resync_done = std::chrono::steady_clock::now();
        double resync_ms = std::chrono::duration<double, std::milli>(
            resync_done - resync_start).count();
        resync_times.push_back(resync_ms);

        std::this_thread::sleep_for(200ms);
    }

    auto failover_stats = computeTimingStatistics(failover_times, 100.0);
    auto resync_stats = computeTimingStatistics(resync_times, 100.0);

    EXPECT_EQ(failover_stats.samples_within_spec, NUM_FAILOVERS)
        << "All failovers must complete within 100ms";

    EXPECT_LT(failover_stats.std_dev_ms, 20.0)
        << "Failover timing variance " << failover_stats.std_dev_ms
        << "ms too high, indicating inconsistent behavior";

    EXPECT_LT(resync_stats.max_value_ms, 100.0)
        << "Maximum resync time " << resync_stats.max_value_ms
        << "ms exceeded 100ms limit";

    EXPECT_FALSE(fcc_architecture_->isDegraded())
        << "System should not be degraded after multiple failovers";
}

/**
 * @test Validate synchronization timing under varying load conditions.
 * @requirement PR-FCC-01, SR-FCC-03, IR-FCC-05
 */
TEST_F(ChannelSynchronizationTimingValidationTest, SyncTimingUnderVaryingLoad) {
    SensorData data = createTestSensorData();

    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::APPROACH
    };

    const double MAX_SYNC_LATENCY_MS = 10.0;
    std::map<AutopilotMode, std::vector<double>> latencies_by_mode;

    for (AutopilotMode mode : modes) {
        std::vector<double> latencies;

        for (int i = 0; i < 50; i++) {
            data.timestamp = std::chrono::steady_clock::now();
            data.altitude_ft = 5000.0 + i * 100.0;
            data.airspeed_knots = 150.0 + std::sin(i * 0.2) * 30.0;
            data.state.airspeed = data.airspeed_knots;
            data.attitude.pitch = 2.0 + std::cos(i * 0.3) * 5.0;
            data.state.attitude.pitch = data.attitude.pitch;

            fcc_architecture_->processSensorData(data, mode);

            DualChannelState state = fcc_architecture_->getChannelState();
            latencies.push_back(state.sync_latency_ms);

            std::this_thread::sleep_for(20ms);
        }

        latencies_by_mode[mode] = latencies;
    }

    for (const auto& [mode, latencies] : latencies_by_mode) {
        auto stats = computeTimingStatistics(latencies, MAX_SYNC_LATENCY_MS);

        EXPECT_LT(stats.max_value_ms, MAX_SYNC_LATENCY_MS)
            << "Mode " << static_cast<int>(mode)
            << " exceeded sync latency limit with " << stats.max_value_ms << "ms";

        EXPECT_LT(stats.jitter_ms, 5.0)
            << "Mode " << static_cast<int>(mode)
            << " had excessive jitter of " << stats.jitter_ms << "ms";
    }
}

/**
 * @test Validate command discrepancy detection timing meets 100ms requirement.
 * @requirement SR-FCC-03
 */
TEST_F(ChannelSynchronizationTimingValidationTest, DiscrepancyDetectionTimingWithin100ms) {
    SensorData valid_data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 20; i++) {
        valid_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(valid_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    const double MAX_DETECTION_TIME_MS = 100.0;
    std::vector<double> detection_times;

    for (int test = 0; test < 10; test++) {
        SensorData invalid_data = valid_data;
        invalid_data.altitude_ft = -5000.0;

        auto start = std::chrono::steady_clock::now();
        InputValidationResult result = fcc_architecture_->validateInputData(invalid_data);
        auto end = std::chrono::steady_clock::now();

        double detection_time = std::chrono::duration<double, std::milli>(end - start).count();
        detection_times.push_back(detection_time);

        EXPECT_FALSE(result.valid) << "Invalid data should be detected";
        EXPECT_LT(detection_time, MAX_DETECTION_TIME_MS)
            << "Detection took " << detection_time << "ms, exceeding 100ms requirement";

        std::this_thread::sleep_for(50ms);
    }

    auto stats = computeTimingStatistics(detection_times, MAX_DETECTION_TIME_MS);

    EXPECT_EQ(stats.samples_within_spec, stats.total_samples)
        << "All discrepancy detections must complete within 100ms";

    EXPECT_LT(stats.mean_ms, 50.0)
        << "Mean detection time " << stats.mean_ms
        << "ms should have margin under 100ms requirement";
}

/**
 * @test Validate no transient exceeds 2 degrees during timing sensitive operations.
 * @requirement SR-FCC-07
 */
TEST_F(ChannelSynchronizationTimingValidationTest, NoTransientExceeds2DegreesDuringFailover) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 50; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    ControlCommands baseline = fcc_architecture_->processSensorData(data, mode);

    const int NUM_TESTS = 5;
    const double MAX_TRANSIENT_DEG = 2.0;

    for (int test = 0; test < NUM_TESTS; test++) {
        bool success = fcc_architecture_->forceManualSwitchover();
        ASSERT_TRUE(success);

        std::vector<ControlCommands> post_failover_samples;
        for (int i = 0; i < 10; i++) {
            data.timestamp = std::chrono::steady_clock::now();
            ControlCommands cmd = fcc_architecture_->processSensorData(data, mode);
            post_failover_samples.push_back(cmd);
            std::this_thread::sleep_for(10ms);
        }

        for (size_t i = 0; i < post_failover_samples.size(); i++) {
            double elevator_delta = std::abs(post_failover_samples[i].elevator - baseline.elevator);
            double aileron_delta = std::abs(post_failover_samples[i].aileron - baseline.aileron);
            double rudder_delta = std::abs(post_failover_samples[i].rudder - baseline.rudder);

            EXPECT_LE(elevator_delta, MAX_TRANSIENT_DEG)
                << "Test " << test << " sample " << i
                << ": elevator transient " << elevator_delta
                << " deg exceeded " << MAX_TRANSIENT_DEG << " deg limit";

            EXPECT_LE(aileron_delta, MAX_TRANSIENT_DEG)
                << "Test " << test << " sample " << i
                << ": aileron transient " << aileron_delta
                << " deg exceeded " << MAX_TRANSIENT_DEG << " deg limit";

            EXPECT_LE(rudder_delta, MAX_TRANSIENT_DEG)
                << "Test " << test << " sample " << i
                << ": rudder transient " << rudder_delta
                << " deg exceeded " << MAX_TRANSIENT_DEG << " deg limit";
        }

        baseline = post_failover_samples.back();
        std::this_thread::sleep_for(200ms);
    }
}

/**
 * @test Validate cycle timing meets 20ms requirement during synchronization events.
 * @requirement PR-FCC-01
 */
TEST_F(ChannelSynchronizationTimingValidationTest, CycleTimingDuringSynchronization) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    const double MAX_CYCLE_TIME_MS = 20.0;
    std::vector<double> cycle_times;

    for (int i = 0; i < 100; i++) {
        auto cycle_start = std::chrono::steady_clock::now();

        data.timestamp = std::chrono::steady_clock::now();
        ControlCommands commands = fcc_architecture_->processSensorData(data, mode);

        auto cycle_end = std::chrono::steady_clock::now();
        double cycle_time = std::chrono::duration<double, std::milli>(
            cycle_end - cycle_start).count();

        cycle_times.push_back(cycle_time);

        EXPECT_FALSE(std::isnan(commands.elevator));
        EXPECT_FALSE(std::isnan(commands.aileron));

        if (i == 50) {
            fcc_architecture_->forceManualSwitchover();
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20 - std::min(19, static_cast<int>(cycle_time))));
    }

    auto stats = computeTimingStatistics(cycle_times, MAX_CYCLE_TIME_MS);

    EXPECT_EQ(stats.samples_within_spec, stats.total_samples)
        << "All cycles must complete within " << MAX_CYCLE_TIME_MS << "ms";

    EXPECT_LT(stats.max_value_ms, MAX_CYCLE_TIME_MS)
        << "Maximum cycle time " << stats.max_value_ms
        << "ms exceeded " << MAX_CYCLE_TIME_MS << "ms requirement";

    EXPECT_LT(stats.mean_ms, MAX_CYCLE_TIME_MS / 2.0)
        << "Mean cycle time " << stats.mean_ms
        << "ms should have margin under requirement";
}

/**
 * @test Validate synchronization quality metrics reporting.
 * @requirement IR-FCC-05, VR-FCC-01
 */
TEST_F(ChannelSynchronizationTimingValidationTest, SyncQualityMetricsReporting) {
    SensorData data = createTestSensorData();
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 100; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    std::string health_report = fcc_architecture_->getHealthReport();

    EXPECT_NE(health_report.find("Synchronization Quality"), std::string::npos)
        << "Health report must include synchronization quality section";

    EXPECT_NE(health_report.find("Max Skew"), std::string::npos)
        << "Health report must include max skew metric";

    EXPECT_NE(health_report.find("Jitter"), std::string::npos)
        << "Health report must include jitter metric";

    EXPECT_NE(health_report.find("Sync Confidence"), std::string::npos)
        << "Health report must include sync confidence metric";

    DualChannelState state = fcc_architecture_->getChannelState();
    EXPECT_TRUE(state.channels_synchronized);
    EXPECT_GE(state.command_agreement, 0.95);
}

} // namespace test
} // namespace ap

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    ::testing::InitGoogleMock(&argc, argv);
    return RUN_ALL_TESTS();
}
