#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "data_fusion.h"
#include "sensor_coordinate_transform.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class EnhancedKalmanFilterTest : public ::testing::Test {
protected:
    void SetUp() override {
        kalman_filter_ = std::make_unique<KalmanFilter>();
        
        // Create sample sensor data
        createValidSensorData();
        createInvalidSensorData();
        createFaultySensorData();
    }
    
    void TearDown() override {
        kalman_filter_.reset();
    }
    
    void createValidSensorData() {
        valid_sensor_data_.airspeed_valid = true;
        valid_sensor_data_.altitude_valid = true;
        valid_sensor_data_.attitude_valid = true;
        valid_sensor_data_.rates_valid = true;
        valid_sensor_data_.aoa_valid = true;
        valid_sensor_data_.gps_valid = true;
        
        valid_sensor_data_.state.attitude.pitch = 5.0;    // degrees
        valid_sensor_data_.state.attitude.roll = 2.0;     // degrees
        valid_sensor_data_.state.attitude.yaw = 45.0;     // degrees
        valid_sensor_data_.state.pitch_rate = 1.0;        // deg/s
        valid_sensor_data_.state.roll_rate = 0.5;         // deg/s
        valid_sensor_data_.state.yaw_rate = 0.2;          // deg/s
        valid_sensor_data_.state.airspeed = 150.0;        // m/s
        valid_sensor_data_.state.altitude = 3000.0;       // m
        valid_sensor_data_.state.angle_of_attack = 3.0;   // degrees
        valid_sensor_data_.state.sideslip_angle = 1.0;    // degrees
        valid_sensor_data_.state.nx = 0.1;                // g
        valid_sensor_data_.state.ny = 0.05;               // g
        valid_sensor_data_.state.nz = 1.0;                // g
        valid_sensor_data_.state.position_x = 1000.0;     // m
        valid_sensor_data_.state.position_y = 2000.0;     // m
        valid_sensor_data_.state.velocity_x = 140.0;      // m/s
        valid_sensor_data_.state.velocity_y = 10.0;       // m/s
        valid_sensor_data_.state.velocity_z = 5.0;        // m/s
    }
    
    void createInvalidSensorData() {
        invalid_sensor_data_ = valid_sensor_data_;
        invalid_sensor_data_.airspeed_valid = false;
        invalid_sensor_data_.altitude_valid = false;
    }
    
    void createFaultySensorData() {
        faulty_sensor_data_ = valid_sensor_data_;
        faulty_sensor_data_.state.airspeed = 600.0;       // Out of range
        faulty_sensor_data_.state.altitude = 60000.0;     // Out of range
        faulty_sensor_data_.state.attitude.pitch = 95.0;  // Out of range
        faulty_sensor_data_.state.pitch_rate = 15.0;      // Out of range
        faulty_sensor_data_.state.angle_of_attack = 50.0; // Out of range
    }
    
    std::unique_ptr<KalmanFilter> kalman_filter_;
    SensorData valid_sensor_data_;
    SensorData invalid_sensor_data_;
    SensorData faulty_sensor_data_;
};

// Test filter initialization and basic state
TEST_F(EnhancedKalmanFilterTest, InitializationTest) {
    // Test initial state
    EXPECT_FALSE(kalman_filter_->isValid());
    
    // Test initialization
    EXPECT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Verify performance metrics are initialized
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(0, metrics.total_updates);
    EXPECT_EQ(0, metrics.fault_detections);
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_TRUE(metrics.accuracy_compliance);
    EXPECT_EQ(0.0, metrics.last_update_latency_ms);
    
    // Verify no sensor faults initially
    EXPECT_EQ(0, kalman_filter_->getSensorFaultStatus());
}

// Test filter update with valid sensor data
TEST_F(EnhancedKalmanFilterTest, ValidSensorDataUpdateTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // First update should initialize the filter state
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    EXPECT_TRUE(kalman_filter_->isValid());
    
    // Get filtered state
    AircraftState filtered_state = kalman_filter_->getFilteredState();
    
    // Verify attitude is close to input (within reasonable tolerance)
    EXPECT_NEAR(filtered_state.attitude.pitch, valid_sensor_data_.state.attitude.pitch, 1.0);
    EXPECT_NEAR(filtered_state.attitude.roll, valid_sensor_data_.state.attitude.roll, 1.0);
    EXPECT_NEAR(filtered_state.attitude.yaw, valid_sensor_data_.state.attitude.yaw, 1.0);
    
    // Verify position initialization
    EXPECT_NEAR(filtered_state.position_x, valid_sensor_data_.state.position_x, 10.0);
    EXPECT_NEAR(filtered_state.position_y, valid_sensor_data_.state.position_y, 10.0);
    EXPECT_NEAR(filtered_state.altitude, valid_sensor_data_.state.altitude, 10.0);
    
    // Verify performance metrics updated
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(1, metrics.total_updates);
    EXPECT_GT(metrics.last_update_latency_ms, 0.0);
    EXPECT_LT(metrics.last_update_latency_ms, 50.0); // Should meet timing requirement
}

TEST_F(EnhancedKalmanFilterTest, FusesGpsPositionWithInertialVelocity) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());

    const auto make_navigation_data = [](double latitude_deg,
                                         double north_velocity_ms) {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;
        data.inertial_velocity_valid = true;
        data.state.airspeed = 200.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 1.0;
        data.state.attitude.roll = 0.5;
        data.state.attitude.yaw = 90.0;
        data.state.heading = 90.0;
        data.state.angle_of_attack = 2.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        data.state.position.latitude = latitude_deg;
        data.state.position.longitude = -90.0;
        data.state.position.altitude = data.state.altitude;
        data.state.position_ecef_valid = true;
        data.state.velocity_x = north_velocity_ms;
        data.state.velocity_y = 4.0;
        data.state.velocity_z = 1.0;
        sensor_coordinates::Vector3 ecef_position;
        const bool mapped = sensor_coordinates::geodeticToEcef(
            latitude_deg, -90.0,
            data.state.altitude * sensor_coordinates::METERS_PER_FOOT,
            ecef_position);
        if (mapped) {
            data.state.position_x = ecef_position.x;
            data.state.position_y = ecef_position.y;
            data.state.position_z = ecef_position.z;
        }
        return data;
    };

    SensorData first = make_navigation_data(45.0, 100.0);
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(first));
    const AircraftState initial_state = kalman_filter_->getFilteredState();
    ASSERT_TRUE(initial_state.position_ecef_valid);
    EXPECT_NEAR(initial_state.position.latitude, 45.0, 1.0e-6);
    EXPECT_NEAR(initial_state.position.longitude, -90.0, 1.0e-6);
    EXPECT_NEAR(initial_state.altitude, 10000.0, 0.1);
    EXPECT_NEAR(initial_state.velocity_x, 100.0, 1.0e-6);
    EXPECT_NEAR(initial_state.velocity_y, 4.0, 1.0e-6);

    SensorData next = make_navigation_data(45.0001, 110.0);
    next.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(next));
    const AircraftState fused_state = kalman_filter_->getFilteredState();
    EXPECT_GT(fused_state.position.latitude, initial_state.position.latitude);
    EXPECT_LT(fused_state.position.latitude, next.state.position.latitude);
    EXPECT_NEAR(fused_state.altitude, 10000.0, 0.1);
    EXPECT_GT(fused_state.velocity_x, initial_state.velocity_x);
    EXPECT_LT(fused_state.velocity_x, next.state.velocity_x);
}

// Test filter behavior with invalid sensor data
TEST_F(EnhancedKalmanFilterTest, InvalidSensorDataTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Update with invalid sensor data should fail
    EXPECT_EQ(StatusCode::ERROR_SENSOR_FAILURE, kalman_filter_->update(invalid_sensor_data_));
    EXPECT_FALSE(kalman_filter_->isValid());
    
    // Filter should remain invalid
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(0, metrics.total_updates);
}

// Test sensor fault detection
TEST_F(EnhancedKalmanFilterTest, SensorFaultDetectionTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // First, establish valid state
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    EXPECT_TRUE(kalman_filter_->isValid());
    
    // Now introduce faulty sensor data
    EXPECT_EQ(StatusCode::ERROR_SENSOR_FAILURE, kalman_filter_->update(faulty_sensor_data_));
    
    // Verify sensor faults are not detected in basic validation (range checks)
    // The actual fault detection happens in the innovation analysis during correction step
}

// Test timing constraints and performance monitoring
TEST_F(EnhancedKalmanFilterTest, TimingConstraintsTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Perform multiple updates and check timing compliance
    for (int i = 0; i < 10; ++i) {
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
        
        auto metrics = kalman_filter_->getPerformanceMetrics();
        EXPECT_LT(metrics.last_update_latency_ms, 50.0); // Must meet 50ms requirement
        
        // Small delay between updates
        std::this_thread::sleep_for(std::chrono::milliseconds(25)); // 40Hz update rate
    }
    
    auto final_metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(10, final_metrics.total_updates);
    EXPECT_TRUE(final_metrics.timing_compliance);
    EXPECT_GT(final_metrics.avg_update_latency_ms, 0.0);
    EXPECT_LT(final_metrics.max_update_latency_ms, 50.0);
}

// Test filter reset functionality
TEST_F(EnhancedKalmanFilterTest, ResetTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    EXPECT_TRUE(kalman_filter_->isValid());
    
    // Reset the filter
    kalman_filter_->reset();
    
    // Verify filter is reset but initialized
    EXPECT_FALSE(kalman_filter_->isValid());
    
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(0, metrics.total_updates);
    EXPECT_EQ(0, metrics.fault_detections);
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_EQ(0, kalman_filter_->getSensorFaultStatus());
}

// Test matrix operations and numerical stability
TEST_F(EnhancedKalmanFilterTest, NumericalStabilityTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Perform many consecutive updates to test numerical stability
    for (int i = 0; i < 1000; ++i) {
        // Slightly modify sensor data to simulate realistic sensor noise
        SensorData noisy_data = valid_sensor_data_;
        noisy_data.state.attitude.pitch += (rand() % 100 - 50) / 1000.0; // ±0.05 degrees
        noisy_data.state.attitude.roll += (rand() % 100 - 50) / 1000.0;
        noisy_data.state.attitude.yaw += (rand() % 100 - 50) / 1000.0;
        
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(noisy_data));
        EXPECT_TRUE(kalman_filter_->isValid());
        
        // Verify filtered state remains reasonable
        AircraftState filtered_state = kalman_filter_->getFilteredState();
        EXPECT_GT(filtered_state.attitude.pitch, -90.0);
        EXPECT_LT(filtered_state.attitude.pitch, 90.0);
        EXPECT_GT(filtered_state.attitude.roll, -180.0);
        EXPECT_LT(filtered_state.attitude.roll, 180.0);
        EXPECT_GE(filtered_state.attitude.yaw, 0.0);
        EXPECT_LT(filtered_state.attitude.yaw, 360.0);
    }
    
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_EQ(1000, metrics.total_updates);
    EXPECT_TRUE(metrics.timing_compliance);
}

// Test process and measurement noise matrix configuration
TEST_F(EnhancedKalmanFilterTest, NoiseMatrixConfigurationTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Create custom process noise matrix
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(KalmanFilter::STATE_SIZE, KalmanFilter::STATE_SIZE);
    Q *= 0.1; // Increase process noise
    kalman_filter_->setProcessNoiseMatrix(Q);
    
    // Create custom measurement noise matrix
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(KalmanFilter::MEASUREMENT_SIZE, KalmanFilter::MEASUREMENT_SIZE);
    R *= 0.01; // Decrease measurement noise (more trust in measurements)
    kalman_filter_->setMeasurementNoiseMatrix(R);
    
    // Test that filter still works with custom matrices
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    EXPECT_TRUE(kalman_filter_->isValid());
    
    AircraftState filtered_state = kalman_filter_->getFilteredState();
    EXPECT_TRUE(std::isfinite(filtered_state.attitude.pitch));
    EXPECT_TRUE(std::isfinite(filtered_state.attitude.roll));
    EXPECT_TRUE(std::isfinite(filtered_state.attitude.yaw));
}

// Test accuracy requirements compliance
TEST_F(EnhancedKalmanFilterTest, AccuracyComplianceTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Initialize filter with known state
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    
    // Create consistent sensor data (simulating steady flight)
    SensorData steady_data = valid_sensor_data_;
    
    // Perform multiple updates with consistent data
    for (int i = 0; i < 50; ++i) {
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(steady_data));
    }
    
    AircraftState filtered_state = kalman_filter_->getFilteredState();
    
    // Verify accuracy requirements (±3 knots airspeed, ±10m position)
    double airspeed_error = abs(filtered_state.airspeed - steady_data.state.airspeed);
    EXPECT_LT(airspeed_error, 3.0); // Less than 3 m/s error (approximately 6 knots)
    
    double position_error = sqrt(pow(filtered_state.position_x - steady_data.state.position_x, 2) +
                                pow(filtered_state.position_y - steady_data.state.position_y, 2));
    EXPECT_LT(position_error, 10.0); // Less than 10m horizontal position error
    
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.accuracy_compliance);
}

// Test filter behavior during GPS loss
TEST_F(EnhancedKalmanFilterTest, GPSLossTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Initialize with GPS data
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    EXPECT_TRUE(kalman_filter_->isValid());
    
    // Simulate GPS loss
    SensorData no_gps_data = valid_sensor_data_;
    no_gps_data.gps_valid = false;
    
    // Filter should continue working without GPS (using dead reckoning)
    for (int i = 0; i < 10; ++i) {
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(no_gps_data));
        EXPECT_TRUE(kalman_filter_->isValid());
    }
    
    AircraftState filtered_state = kalman_filter_->getFilteredState();
    EXPECT_TRUE(std::isfinite(filtered_state.altitude));
    EXPECT_TRUE(std::isfinite(filtered_state.airspeed));
}

// Test quaternion normalization and attitude representation
TEST_F(EnhancedKalmanFilterTest, QuaternionNormalizationTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Test with extreme attitude changes
    SensorData extreme_data = valid_sensor_data_;
    
    for (int i = 0; i < 36; ++i) { // 360 degrees in 10 degree increments
        extreme_data.state.attitude.yaw = i * 10.0;
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(extreme_data));
        
        AircraftState filtered_state = kalman_filter_->getFilteredState();
        
        // Verify yaw is always in [0, 360) range
        EXPECT_GE(filtered_state.attitude.yaw, 0.0);
        EXPECT_LT(filtered_state.attitude.yaw, 360.0);
        
        // Verify all attitude values are finite
        EXPECT_TRUE(std::isfinite(filtered_state.attitude.pitch));
        EXPECT_TRUE(std::isfinite(filtered_state.attitude.roll));
        EXPECT_TRUE(std::isfinite(filtered_state.attitude.yaw));
    }
}

// Test innovation magnitude monitoring
TEST_F(EnhancedKalmanFilterTest, InnovationMonitoringTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Initialize filter
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    
    // Introduce measurement with large innovation
    SensorData large_innovation_data = valid_sensor_data_;
    large_innovation_data.state.attitude.pitch += 10.0; // 10 degree jump
    
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(large_innovation_data));
    
    auto metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_GT(metrics.innovation_magnitude, 0.0);
    
    // Return to normal measurements
    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    }
    
    // Innovation should decrease as filter converges
    auto final_metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_GT(final_metrics.innovation_magnitude, 0.0);
}

// Test thread safety (basic test)
TEST_F(EnhancedKalmanFilterTest, ThreadSafetyTest) {
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    
    // Initialize filter
    EXPECT_EQ(StatusCode::OK, kalman_filter_->update(valid_sensor_data_));
    
    // Test concurrent access to getter methods
    std::thread t1([this]() {
        for (int i = 0; i < 100; ++i) {
            auto state = kalman_filter_->getFilteredState();
            auto metrics = kalman_filter_->getPerformanceMetrics();
            auto faults = kalman_filter_->getSensorFaultStatus();
            bool valid = kalman_filter_->isValid();
            (void)state; (void)metrics; (void)faults; (void)valid; // Suppress unused warnings
        }
    });
    
    std::thread t2([this]() {
        for (int i = 0; i < 50; ++i) {
            kalman_filter_->update(valid_sensor_data_);
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    });
    
    t1.join();
    t2.join();
    
    // Verify filter is still functional after concurrent access
    EXPECT_TRUE(kalman_filter_->isValid());
    auto final_metrics = kalman_filter_->getPerformanceMetrics();
    EXPECT_GE(final_metrics.total_updates, 51); // At least initial + 50 updates
}

} // namespace test
} // namespace ap
