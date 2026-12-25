#include "time_synchronization.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class TimeSynchronizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        sync_manager_ = std::make_unique<TimeSynchronizationManager>();
        ASSERT_EQ(StatusCode::OK, sync_manager_->initialize());
    }

    void TearDown() override {
        sync_manager_.reset();
    }

    TimestampedSensorData createTestSensorData(const std::string& sensor_id, 
                                              std::chrono::steady_clock::time_point timestamp,
                                              bool valid = true) {
        TimestampedSensorData data;
        data.sensor_id = sensor_id;
        data.timestamp = timestamp;
        data.is_valid = valid;
        
        // Fill with realistic test data
        data.data.state.airspeed = 150.0;  // knots
        data.data.state.altitude = 10000.0;  // feet
        data.data.state.attitude.pitch = 5.0;  // degrees
        data.data.state.attitude.roll = 2.0;   // degrees
        data.data.state.attitude.yaw = 270.0;  // degrees
        data.data.state.angle_of_attack = 4.0; // degrees
        data.data.state.sideslip_angle = 0.5;  // degrees
        data.data.state.pitch_rate = 0.1;      // deg/s
        data.data.state.roll_rate = 0.05;      // deg/s
        data.data.state.yaw_rate = 0.02;       // deg/s
        data.data.state.nx = 0.1;              // g
        data.data.state.ny = 0.05;             // g
        data.data.state.nz = 1.0;              // g
        
        // Set validity flags
        data.data.airspeed_valid = true;
        data.data.altitude_valid = true;
        data.data.attitude_valid = true;
        data.data.aoa_valid = true;
        data.data.rates_valid = true;
        
        return data;
    }

    std::unique_ptr<TimeSynchronizationManager> sync_manager_;
};

// Test basic initialization and sensor registration
TEST_F(TimeSynchronizationTest, InitializationAndRegistration) {
    // Test sensor registration
    EXPECT_EQ(StatusCode::OK, sync_manager_->registerSensor("air_data_1", 40.0));
    EXPECT_EQ(StatusCode::OK, sync_manager_->registerSensor("inertial_1", 50.0));
    
    // Test duplicate registration
    EXPECT_EQ(StatusCode::ERROR_ALREADY_EXISTS, sync_manager_->registerSensor("air_data_1", 40.0));
    
    // Test invalid parameters
    EXPECT_EQ(StatusCode::ERROR_INVALID_PARAMETER, sync_manager_->registerSensor("", 40.0));
    EXPECT_EQ(StatusCode::ERROR_INVALID_PARAMETER, sync_manager_->registerSensor("test", -10.0));
}

// Test basic sensor data addition and synchronization
TEST_F(TimeSynchronizationTest, BasicSensorDataSynchronization) {
    // Register sensors
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("air_data_1", 40.0));
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("inertial_1", 50.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Add sensor data
    TimestampedSensorData air_data = createTestSensorData("air_data_1", base_time);
    TimestampedSensorData inertial_data = createTestSensorData("inertial_1", 
                                                              base_time + std::chrono::milliseconds(5));
    
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(air_data));
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(inertial_data));
    
    // Get synchronized data
    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(base_time);
    
    EXPECT_TRUE(sync_data.sync_quality_acceptable);
    EXPECT_EQ(2, sync_data.contributing_sensors.size());
    EXPECT_LE(sync_data.max_time_offset_ms, 25.0);  // Within sync window
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE,
              sync_data.fused_data.origin);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE,
              sync_data.fused_data.state.origin);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE,
              sync_data.fused_data.fusion_metadata.origin);
}

// Test timing requirements compliance (40Hz, <50ms latency)
TEST_F(TimeSynchronizationTest, TimingRequirementsCompliance) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("test_sensor", 40.0));
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Simulate 40Hz sensor updates for 1 second
    const int num_updates = 40;
    const auto update_interval = std::chrono::milliseconds(25);  // 40Hz
    
    for (int i = 0; i < num_updates; ++i) {
        auto timestamp = start_time + i * update_interval;
        TimestampedSensorData data = createTestSensorData("test_sensor", timestamp);
        
        auto add_start = std::chrono::steady_clock::now();
        EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data));
        auto add_end = std::chrono::steady_clock::now();
        
        // Check that adding data doesn't exceed latency requirements
        auto latency_ms = std::chrono::duration<double, std::milli>(add_end - add_start).count();
        EXPECT_LT(latency_ms, 10.0);  // Should be much faster than 50ms requirement
        
        // Get synchronized data and check timing
        auto sync_start = std::chrono::steady_clock::now();
        SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(timestamp);
        auto sync_end = std::chrono::steady_clock::now();
        
        auto sync_latency_ms = std::chrono::duration<double, std::milli>(sync_end - sync_start).count();
        EXPECT_LT(sync_latency_ms, 50.0);  // Must meet 50ms requirement
    }
    
    // Check performance metrics
    auto metrics = sync_manager_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_LT(metrics.avg_sync_latency_ms, 50.0);
    EXPECT_LT(metrics.max_sync_latency_ms, 50.0);
}

// Test clock drift detection
TEST_F(TimeSynchronizationTest, ClockDriftDetection) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("drifting_sensor", 40.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Simulate sensor with gradually increasing drift
    for (int i = 0; i < 50; ++i) {
        // Simulate increasing delay (drift)
        auto drift_ms = std::chrono::milliseconds(i / 10);  // Gradual drift
        auto timestamp = base_time + std::chrono::milliseconds(i * 25) + drift_ms;
        
        TimestampedSensorData data = createTestSensorData("drifting_sensor", timestamp);
        EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data));
        
        // Add small delay to simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    
    // Check that drift was detected
    auto metrics = sync_manager_->getPerformanceMetrics();
    EXPECT_GT(metrics.clock_drift_detections, 0);
    EXPECT_TRUE(metrics.sensor_drift_ms.find("drifting_sensor") != metrics.sensor_drift_ms.end());
}

// Test synchronization window limits
TEST_F(TimeSynchronizationTest, SynchronizationWindowLimits) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("test_sensor", 40.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Add data outside synchronization window
    auto old_data = createTestSensorData("test_sensor", 
                                        base_time - std::chrono::milliseconds(100));  // 100ms old
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(old_data));
    
    // Try to synchronize with recent time
    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(base_time);
    
    // Should not include old data due to sync window limits
    EXPECT_TRUE(sync_data.contributing_sensors.empty() || 
                sync_data.max_time_offset_ms > TimeSynchronizationManager::MAX_SYNC_WINDOW_MS);
}

// Test multiple sensor synchronization with different rates
TEST_F(TimeSynchronizationTest, MultipleSensorDifferentRates) {
    // Register sensors with different rates
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("fast_sensor", 100.0));   // 100Hz
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("slow_sensor", 20.0));    // 20Hz
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("medium_sensor", 50.0));  // 50Hz
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Add data from different sensors at different times
    TimestampedSensorData fast_data = createTestSensorData("fast_sensor", base_time);
    TimestampedSensorData slow_data = createTestSensorData("slow_sensor", 
                                                          base_time + std::chrono::milliseconds(10));
    TimestampedSensorData medium_data = createTestSensorData("medium_sensor", 
                                                            base_time + std::chrono::milliseconds(5));
    
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(fast_data));
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(slow_data));
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(medium_data));
    
    // Get synchronized data
    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(
        base_time + std::chrono::milliseconds(7));  // Target time in middle
    
    EXPECT_TRUE(sync_data.sync_quality_acceptable);
    EXPECT_EQ(3, sync_data.contributing_sensors.size());
    EXPECT_LE(sync_data.max_time_offset_ms, TimeSynchronizationManager::MAX_SYNC_WINDOW_MS);
}

// Test data combination and weighting
TEST_F(TimeSynchronizationTest, DataCombinationWeighting) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("sensor_1", 40.0));
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("sensor_2", 40.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Create sensor data with different values
    TimestampedSensorData data1 = createTestSensorData("sensor_1", base_time);
    data1.data.state.airspeed = 100.0;  // Different airspeed
    
    TimestampedSensorData data2 = createTestSensorData("sensor_2", 
                                                      base_time + std::chrono::milliseconds(1));
    data2.data.state.airspeed = 200.0;  // Different airspeed
    
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data1));
    EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data2));
    
    // Get synchronized data
    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(base_time);
    
    EXPECT_TRUE(sync_data.sync_quality_acceptable);
    // Fused airspeed should be between the two values (weighted average)
    EXPECT_GT(sync_data.fused_data.state.airspeed, 100.0);
    EXPECT_LT(sync_data.fused_data.state.airspeed, 200.0);
    EXPECT_TRUE(sync_data.fused_data.fusion_metadata.valid);
    EXPECT_GT(sync_data.fused_data.fusion_metadata.quality_factor, 0.0);
    EXPECT_NE(std::find(sync_data.fused_data.fusion_metadata.contributing_sources.begin(),
                        sync_data.fused_data.fusion_metadata.contributing_sources.end(),
                        "sensor_1"),
              sync_data.fused_data.fusion_metadata.contributing_sources.end());
    EXPECT_NE(std::find(sync_data.fused_data.fusion_metadata.contributing_sources.begin(),
                        sync_data.fused_data.fusion_metadata.contributing_sources.end(),
                        "sensor_2"),
              sync_data.fused_data.fusion_metadata.contributing_sources.end());
}

TEST_F(TimeSynchronizationTest, PreservesTheOldestSelectedAcquisitionTime) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-05");
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("air_data_1", 40.0));
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("inertial_1", 50.0));

    const auto base_time = std::chrono::steady_clock::now();
    auto air_data = createTestSensorData("air_data_1", base_time);
    air_data.data.state.oldest_contributing_sample =
        base_time - std::chrono::milliseconds(15);
    auto inertial_data = createTestSensorData(
        "inertial_1", base_time + std::chrono::milliseconds(5));

    ASSERT_EQ(StatusCode::OK, sync_manager_->addSensorData(air_data));
    ASSERT_EQ(StatusCode::OK, sync_manager_->addSensorData(inertial_data));
    const auto synchronized = sync_manager_->getSynchronizedData(base_time);

    ASSERT_TRUE(synchronized.sync_quality_acceptable);
    EXPECT_EQ(synchronized.fused_data.timestamp,
              base_time + std::chrono::milliseconds(5));
    EXPECT_EQ(synchronized.fused_data.state.oldest_contributing_sample,
              base_time - std::chrono::milliseconds(15));
}

TEST_F(TimeSynchronizationTest, CircularYawFusionAtWrapBoundary) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("sensor_1", 40.0));
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("sensor_2", 40.0));

    auto base_time = std::chrono::steady_clock::now();
    TimestampedSensorData data1 = createTestSensorData("sensor_1", base_time);
    TimestampedSensorData data2 = createTestSensorData("sensor_2", base_time);
    data1.data.state.attitude.yaw = 359.0;
    data2.data.state.attitude.yaw = 1.0;
    data1.data.state.heading = 359.0;
    data2.data.state.heading = 1.0;

    ASSERT_EQ(StatusCode::OK, sync_manager_->addSensorData(data1));
    ASSERT_EQ(StatusCode::OK, sync_manager_->addSensorData(data2));

    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData(base_time);

    ASSERT_TRUE(sync_data.sync_quality_acceptable);
    const double fused_yaw = sync_data.fused_data.state.attitude.yaw;
    EXPECT_TRUE(fused_yaw <= 2.0 || fused_yaw >= 358.0);
    const double fused_heading = sync_data.fused_data.state.heading;
    EXPECT_TRUE(fused_heading <= 2.0 || fused_heading >= 358.0);
}

// Test memory management and old data cleanup
TEST_F(TimeSynchronizationTest, MemoryManagementCleanup) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("test_sensor", 40.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Add many data points to test buffer limits
    for (int i = 0; i < TimeSynchronizationManager::MAX_BUFFER_SIZE + 50; ++i) {
        auto timestamp = base_time + std::chrono::milliseconds(i * 10);
        TimestampedSensorData data = createTestSensorData("test_sensor", timestamp);
        EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data));
    }
    
    // Test old data cleanup
    sync_manager_->clearOldData(100.0);  // Clear data older than 100ms
    
    // Should still be able to get synchronized data
    SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData();
    // Recent data should still be available
}

// Test error handling and edge cases
TEST_F(TimeSynchronizationTest, ErrorHandlingEdgeCases) {
    // Test adding data for unregistered sensor
    TimestampedSensorData invalid_data = createTestSensorData("unregistered_sensor", 
                                                             std::chrono::steady_clock::now());
    EXPECT_EQ(StatusCode::ERROR_NOT_FOUND, sync_manager_->addSensorData(invalid_data));
    
    // Test invalid sensor data
    TimestampedSensorData invalid_sensor_data;
    invalid_sensor_data.sensor_id = "";  // Empty sensor ID
    invalid_sensor_data.is_valid = false;
    EXPECT_EQ(StatusCode::ERROR_INVALID_PARAMETER, sync_manager_->addSensorData(invalid_sensor_data));
    
    // Test synchronization with no data
    SynchronizedSensorData empty_sync = sync_manager_->getSynchronizedData();
    EXPECT_FALSE(empty_sync.sync_quality_acceptable);
    EXPECT_TRUE(empty_sync.contributing_sensors.empty());
}

// Test performance metrics collection
TEST_F(TimeSynchronizationTest, PerformanceMetricsCollection) {
    ASSERT_EQ(StatusCode::OK, sync_manager_->registerSensor("test_sensor", 40.0));
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Perform several synchronization operations
    for (int i = 0; i < 10; ++i) {
        TimestampedSensorData data = createTestSensorData("test_sensor", 
                                                         base_time + std::chrono::milliseconds(i * 25));
        EXPECT_EQ(StatusCode::OK, sync_manager_->addSensorData(data));
        
        SynchronizedSensorData sync_data = sync_manager_->getSynchronizedData();
    }
    
    // Check metrics
    auto metrics = sync_manager_->getPerformanceMetrics();
    EXPECT_GT(metrics.total_sync_operations, 0);
    EXPECT_GE(metrics.sync_success_rate, 0.0);
    EXPECT_LE(metrics.sync_success_rate, 1.0);
    EXPECT_GE(metrics.avg_sync_latency_ms, 0.0);
    EXPECT_GE(metrics.max_sync_latency_ms, metrics.min_sync_latency_ms);
}

// Test ClockDriftDetector separately
TEST_F(TimeSynchronizationTest, ClockDriftDetectorStandalone) {
    ClockDriftDetector drift_detector("test_sensor");
    
    auto base_time = std::chrono::steady_clock::now();
    
    // Add measurements with consistent timing (no drift)
    for (int i = 0; i < 20; ++i) {
        auto measurement_time = base_time + std::chrono::milliseconds(i * 25);
        auto arrival_time = measurement_time + std::chrono::milliseconds(1);  // 1ms consistent delay
        
        drift_detector.addTimingMeasurement(measurement_time, arrival_time);
    }
    
    EXPECT_TRUE(drift_detector.isDriftAcceptable());
    EXPECT_LT(std::abs(drift_detector.getEstimatedDrift()), 10.0);  // Should be small
    
    // Test reset
    drift_detector.reset();
    EXPECT_EQ(0.0, drift_detector.getEstimatedDrift());
}

} // namespace test
} // namespace ap
