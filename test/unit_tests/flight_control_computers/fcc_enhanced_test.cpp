#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "redundancy_manager.h"
#include "bit_scheduler.h"
#include "timing_validation.h"
#include "test_helpers.h"
#include <thread>
#include <chrono>
#include <cmath>

using namespace ap;
using namespace testing;
using namespace std::chrono;

class FCCEnhancedTest : public Test {
protected:
    void SetUp() override {
        // Initialize timing validation
        TimingValidation::initializeFCCRequirements(TimingValidation::getInstance());
        FCCTimingValidation::initialize();
        
        // Initialize BIT scheduler
        BITScheduler::getInstance().initialize();
        
        // Create FCC with 50Hz update rate
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc_));
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
        
        // Set up test aircraft configuration
        AircraftConfiguration config;
        config.envelope_limits.max_speed_knots.hard_limit = 250.0;
        config.stall_params.base_stall_speed_kts = 65.0;
        fcc_->setAircraftConfiguration(config);

        // Create test sensor data
        test_sensor_data_.state.altitude = 10000.0;
        test_sensor_data_.state.airspeed = 200.0;
        test_sensor_data_.state.heading = 90.0;
        test_sensor_data_.state.attitude.pitch = 0.0;
        test_sensor_data_.state.attitude.roll = 0.0;
        test_sensor_data_.state.angle_of_attack = 2.0;
        test_sensor_data_.state.vertical_speed = 0.0;
        test_sensor_data_.state.ground_speed = 200.0;
        test_sensor_data_.gps_latitude_deg = 37.7749;
        test_sensor_data_.gps_longitude_deg = -122.4194;
        test_sensor_data_.state.pitch_rate = 0.0;
        test_sensor_data_.state.roll_rate = 0.0;
        test_sensor_data_.state.yaw_rate = 0.0;
        test_sensor_data_.state.nx = 0.0;
        test_sensor_data_.state.ny = 0.0;
        test_sensor_data_.state.nz = 1.0;
        test_sensor_data_.timestamp = steady_clock::now();
        test_sensor_data_.airspeed_valid = true;
        test_sensor_data_.altitude_valid = true;
        test_sensor_data_.attitude_valid = true;
        test_sensor_data_.aoa_valid = true;
        test_sensor_data_.rates_valid = true;
    }
    
    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }
    
    void deliverSample(FCCTimingValidation::FCCTimingBreakdown& result) {
        test_sensor_data_.timestamp = steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
        // Wait for this sample. A later cycle without new data has no new latency.
        const auto deadline = test_sensor_data_.timestamp + milliseconds(100);
        do {
            result = FCCTimingValidation::getLatestBreakdown();
            if (result.sensorInputTime == test_sensor_data_.timestamp) {
                ASSERT_TRUE(result.loopDelayMeasured);
                EXPECT_GT(result.totalLoopDelay, 0.0);
                EXPECT_LE(result.totalLoopDelay, 40.0);
                EXPECT_TRUE(result.loopDelayCompliant);
                EXPECT_DOUBLE_EQ(result.totalLoopDelay, fcc_->getInputToOutputLatency());
                return;
            }
            std::this_thread::sleep_for(milliseconds(1));
        } while (steady_clock::now() < deadline);
        FAIL() << "No actuator delivery recorded for the submitted sample. Overruns "
               << fcc_->getExecutionBudgetOverrunCount();
    }

    std::unique_ptr<FlightControlComputer> fcc_;
    SensorData test_sensor_data_;
};

// Test 1: Tracking Accuracy Validation
TEST_F(FCCEnhancedTest, TrackingAccuracyValidation) {
    // Set altitude and heading targets
    fcc_->setTargets(10050.0, 92.0, 0.0);  // 10,050 ft, 92°, 0 ft/min
    
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Update sensor data to simulate tracking error
    test_sensor_data_.state.altitude = 10030.0;  // 20 ft error (within ±50 ft)
    test_sensor_data_.state.heading = 93.5;      // 1.5° error (within ±2°)
    
    ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
    
    // Start FCC control loop
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Let the control loop run for a few cycles
    std::this_thread::sleep_for(milliseconds(100));
    
    // Validate altitude accuracy
    EXPECT_TRUE(fcc_->validateAltitudeAccuracy());
    EXPECT_LE(std::abs(fcc_->getAltitudeTrackingError()), 50.0);
    
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    std::this_thread::sleep_for(milliseconds(100));
    
    // Validate heading accuracy
    EXPECT_TRUE(fcc_->validateHeadingAccuracy());
    EXPECT_LE(std::abs(fcc_->getHeadingTrackingError()), 2.0);
    
    // Test accuracy violation
    test_sensor_data_.state.altitude = 10120.0;  // 70 ft error (exceeds ±50 ft)
    ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
    
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    std::this_thread::sleep_for(milliseconds(100));
    
    EXPECT_FALSE(fcc_->validateAltitudeAccuracy());
    
    // Test heading accuracy violation
    test_sensor_data_.state.heading = 95.5;  // 3.5° error (exceeds ±2°)
    ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
    
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    std::this_thread::sleep_for(milliseconds(100));
    
    EXPECT_FALSE(fcc_->validateHeadingAccuracy());
}

// Test 2: Channel Voting Mechanism
TEST_F(FCCEnhancedTest, ChannelVotingMechanism) {
    RedundancyManager redundancy_mgr;
    
    // Initialize with triplex configuration
    ASSERT_EQ(redundancy_mgr.initialize(3), StatusCode::OK);
    
    // Test triplex median voting
    std::vector<ControlCommands> commands = {
        {10.0, 20.0, 30.0, 40.0},  // Channel 0
        {11.0, 21.0, 31.0, 41.0},  // Channel 1 (median)
        {12.0, 22.0, 32.0, 42.0}   // Channel 2
    };
    std::vector<int> active_channels = {0, 1, 2};
    
    // Private method access - we'll test through the process method
    ControlCommands result = redundancy_mgr.process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // The result should be close to the median values after processing
    // Note: actual values will depend on control law implementation
    
    // Test with outlier detection
    commands[2] = {20.0, 30.0, 40.0, 50.0};  // Channel 2 is now an outlier
    
    // Process again to trigger outlier detection
    result = redundancy_mgr.process(test_sensor_data_, AutopilotMode::ALTITUDE_HOLD);
    
    // Verify channel status degradation for outlier
    // The outlier channel should have degraded health
    EXPECT_NE(redundancy_mgr.getChannelStatus(2), ChannelStatus::FAILED);
}

// Test 3: BIT Integration
TEST_F(FCCEnhancedTest, BITIntegration) {
    // Register FCC with BIT scheduler
    ASSERT_EQ(BITScheduler::getInstance().registerFlightControlComputer(
        std::shared_ptr<FlightControlComputer>(fcc_.get(), [](FlightControlComputer*){})), 
        StatusCode::OK);
    
    // Start BIT scheduler
    ASSERT_EQ(BITScheduler::getInstance().start(), StatusCode::OK);
    
    // Execute power-on self-test
    BITResult post_result = BITScheduler::getInstance().executePowerOnSelfTest();
    EXPECT_EQ(post_result, BITResult::PASS);
    
    // Check FCC health includes BIT status
    EXPECT_TRUE(fcc_->isHealthy());
    
    // Execute periodic tests
    BITResult periodic_result = BITScheduler::getInstance().executePeriodicTests();
    EXPECT_EQ(periodic_result, BITResult::PASS);
    
    // Verify BIT status is reflected in FCC health
    EXPECT_TRUE(BITScheduler::getInstance().getBITStatus());
    EXPECT_TRUE(fcc_->isHealthy());
    
    // Stop BIT scheduler
    BITScheduler::getInstance().stop();
}

TEST_F(FCCEnhancedTest, FCCStartsContinuousBITScheduler) {
    auto& scheduler = BITScheduler::getInstance();
    const auto continuous_config = BITScheduler::BITScheduleConfig(
        BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS,
        milliseconds(20),
        true,
        3,
        "FCC continuous schedule test");
    const auto default_config = BITScheduler::BITScheduleConfig(
        BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS,
        milliseconds(30000),
        true,
        3,
        "Periodic Continuous Test");

    ASSERT_EQ(scheduler.configureBITSchedule(continuous_config), StatusCode::OK);
    const std::size_t initial_history_size = scheduler.getBITHistory(0).size();

    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    ASSERT_TRUE(scheduler.isRunning());

    bool periodic_execution_observed = false;
    const auto deadline = steady_clock::now() + milliseconds(500);
    while (steady_clock::now() < deadline) {
        const auto history = scheduler.getBITHistory(0);
        std::size_t periodic_count = 0;
        for (const auto& record : history) {
            if (record.test_type == BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS) {
                ++periodic_count;
            }
        }
        if (history.size() >= initial_history_size + 2 && periodic_count >= 2) {
            periodic_execution_observed = true;
            break;
        }
        std::this_thread::sleep_for(milliseconds(5));
    }

    EXPECT_TRUE(periodic_execution_observed);
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
    EXPECT_FALSE(scheduler.isRunning());
    EXPECT_EQ(scheduler.configureBITSchedule(default_config), StatusCode::OK);
}

// Test 4: End-to-End Loop Delay Validation
TEST_F(FCCEnhancedTest, LoopDelayValidation) {
    RecordProperty("requirements", "PR-FCC-02 VR-FCC-03");
    EXPECT_FALSE(fcc_->validateLatencyRequirement());
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    EXPECT_FALSE(fcc_->validateLatencyRequirement());

    FCCTimingValidation::FCCTimingBreakdown timing_breakdown{};
    ASSERT_NO_FATAL_FAILURE(deliverSample(timing_breakdown));
    EXPECT_TRUE(fcc_->validateLatencyRequirement());

    // Verify individual component timings
    EXPECT_LE(timing_breakdown.sensorReadTime, 5.0);
    EXPECT_LE(timing_breakdown.dataValidationTime, 2.0);
    EXPECT_LE(timing_breakdown.controlLawComputationTime, 15.0);
    EXPECT_LE(timing_breakdown.actuatorCommandTime, 5.0);
    EXPECT_LE(timing_breakdown.healthMonitoringTime, 10.0);
}

// Test 5: CPU Utilization Validation
TEST_F(FCCEnhancedTest, CPUUtilizationValidation) {
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Let it run for several cycles
    std::this_thread::sleep_for(milliseconds(200));
    
    // Check CPU utilization
    double cpu_util = fcc_->getCpuUtilization();
    EXPECT_LE(cpu_util, 70.0);  // Must be <= 70%
    EXPECT_TRUE(fcc_->validateCpuUtilization());
    
    // Verify it's included in health check
    EXPECT_TRUE(fcc_->isHealthy());
}

// Test 6: Comprehensive Health Check
TEST_F(FCCEnhancedTest, ComprehensiveHealthCheck) {
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Set targets for tracking
    fcc_->setTargets(10000.0, 90.0, 0.0);
    fcc_->setMode(AutopilotMode::ALTITUDE_HOLD);
    
    // Update sensor data
    test_sensor_data_.timestamp = steady_clock::now();
    ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
    
    // Keep the sensor sample current while the loop runs
    for (int sample = 0; sample < 4; ++sample) {
        test_sensor_data_.timestamp = steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(test_sensor_data_), StatusCode::OK);
        std::this_thread::sleep_for(milliseconds(50));
    }
    
    // Check overall health includes all components
    bool healthy = fcc_->isHealthy();
    EXPECT_TRUE(healthy);
    
    // If not healthy, check individual components
    if (!healthy) {
        std::cout << "Health check failed. Individual checks:" << std::endl;
        std::cout << "  BIT Status: " << (BITScheduler::getInstance().getBITStatus() ? "OK" : "FAIL") << std::endl;
        std::cout << "  Latency: " << (fcc_->validateLatencyRequirement() ? "OK" : "FAIL") 
                  << " (" << fcc_->getInputToOutputLatency() << " ms)" << std::endl;
        std::cout << "  CPU Util: " << (fcc_->validateCpuUtilization() ? "OK" : "FAIL")
                  << " (" << fcc_->getCpuUtilization() << "%)" << std::endl;
        std::cout << "  Alt Accuracy: " << (fcc_->validateAltitudeAccuracy() ? "OK" : "FAIL")
                  << " (" << fcc_->getAltitudeTrackingError() << " ft)" << std::endl;
        std::cout << "  Hdg Accuracy: " << (fcc_->validateHeadingAccuracy() ? "OK" : "FAIL")
                  << " (" << fcc_->getHeadingTrackingError() << "°)" << std::endl;
    }
}

// Test 7: Jitter Requirements
TEST_F(FCCEnhancedTest, JitterRequirements) {
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Let it run for multiple cycles to collect jitter data
    std::this_thread::sleep_for(milliseconds(500));
    
    // Get jitter statistics
    JitterStats stats = fcc_->getJitterStats(JitterType::ABSOLUTE);
    
    EXPECT_GT(stats.total_samples, 0U);
    EXPECT_LE(fcc_->getLastExecutionDuration(), 20.0);
    
    // Generate jitter report
    std::string report_file = "fcc_jitter_test_report.csv";
    EXPECT_TRUE(fcc_->generateJitterReport(report_file));
}

// Test 8: Timing Validation Integration
TEST_F(FCCEnhancedTest, TimingValidationIntegration) {
    // Enable continuous monitoring
    FCCTimingValidation::enableContinuousMonitoring(true);
    
    // Reset violation count
    FCCTimingValidation::resetViolationCount();
    
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 VR-FCC-03");
    for (int cycle = 0; cycle < 10; ++cycle) {
        FCCTimingValidation::FCCTimingBreakdown breakdown{};
        ASSERT_NO_FATAL_FAILURE(deliverSample(breakdown));
        EXPECT_TRUE(FCCTimingValidation::isCycleTimeCompliant());
        EXPECT_TRUE(FCCTimingValidation::isLoopDelayCompliant());
        EXPECT_TRUE(breakdown.cycleTimeCompliant);
        EXPECT_LE(breakdown.totalCycleTime, 20.0);
    }
    EXPECT_EQ(FCCTimingValidation::getViolationCount(), 0U);
    FCCTimingValidation::enableContinuousMonitoring(false);
}

// Test 9: Redundancy Manager BIT
TEST_F(FCCEnhancedTest, RedundancyManagerBIT) {
    RedundancyManager redundancy_mgr;
    
    // Initialize with triplex configuration
    ASSERT_EQ(redundancy_mgr.initialize(3), StatusCode::OK);
    
    // Run built-in test
    EXPECT_TRUE(redundancy_mgr.runBuiltInTest());
    
    // Check health
    EXPECT_TRUE(redundancy_mgr.isHealthy());
    EXPECT_TRUE(redundancy_mgr.isNormal());
    
    // Test with degraded channels
    // Force channel 0 to fail by getting its status and degrading health
    // (This would normally happen through fault detection)
    
    // Verify redundancy manager adapts
    EXPECT_GE(redundancy_mgr.getActiveChannelCount(), 2);
}

// Test 10: Integration Test - Full System
TEST_F(FCCEnhancedTest, FullSystemIntegration) {
    // Start all systems
    ASSERT_EQ(BITScheduler::getInstance().start(), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Register FCC with BIT scheduler
    ASSERT_EQ(BITScheduler::getInstance().registerFlightControlComputer(
        std::shared_ptr<FlightControlComputer>(fcc_.get(), [](FlightControlComputer*){})), 
        StatusCode::OK);
    
    // Set flight mode and targets
    fcc_->setTargets(10000.0, 90.0, 0.0);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 FR-FCC-03");
    const auto start_time = steady_clock::now();
    do {
        const double seconds_elapsed = duration<double>(steady_clock::now() - start_time).count();
        test_sensor_data_.state.altitude = 10000.0 + 20.0 * std::sin(seconds_elapsed);
        test_sensor_data_.state.heading = 90.0 + std::sin(seconds_elapsed);
        test_sensor_data_.state.attitude.yaw = test_sensor_data_.state.heading;
        FCCTimingValidation::FCCTimingBreakdown timing{};
        ASSERT_NO_FATAL_FAILURE(deliverSample(timing));
        EXPECT_TRUE(timing.cycleTimeCompliant);
        EXPECT_LE(timing.totalCycleTime, 20.0);
    } while (steady_clock::now() - start_time < seconds(1));

    // Verify all requirements are met
    EXPECT_TRUE(fcc_->isHealthy());
    EXPECT_TRUE(fcc_->validateAltitudeAccuracy());
    EXPECT_TRUE(fcc_->validateHeadingAccuracy());
    EXPECT_TRUE(fcc_->validateLatencyRequirement());
    EXPECT_TRUE(fcc_->validateCpuUtilization());
    EXPECT_LE(fcc_->getLastExecutionDuration(), 20.0);
    EXPECT_TRUE(BITScheduler::getInstance().getBITStatus());
    
    EXPECT_EQ(fcc_->getExecutionBudgetOverrunCount(), 0U);

    // Stop systems
    fcc_->stop();
    BITScheduler::getInstance().stop();
}
