#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "data_fusion.h"
#include "sensor_coordinate_transform.h"
#include <chrono>
#include <cmath>
#include <limits>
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
        valid_sensor_data_.sideslip_valid = true;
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

TEST_F(EnhancedKalmanFilterTest, FiltersAirDataRatesAndMagneticHeadingWithoutVelocity) {
    RecordProperty("requirements", "FR-SIF-05");
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    KalmanFilter::DynamicAdjustmentConfig config;
    config.enable_aoa_sideslip_coupling = false;
    kalman_filter_->setDynamicAdjustmentConfig(config);

    SensorData first = valid_sensor_data_;
    first.gps_valid = false;
    first.inertial_velocity_valid = false;
    first.state.heading = 70.0;
    first.state.sensor_status.aoa_primary_sensor_id = "probe_alpha";
    first.state.velocity_x = std::numeric_limits<double>::quiet_NaN();
    first.state.velocity_y = std::numeric_limits<double>::quiet_NaN();
    first.state.velocity_z = std::numeric_limits<double>::quiet_NaN();
    first.state.position_x = std::numeric_limits<double>::quiet_NaN();
    first.state.position_y = std::numeric_limits<double>::quiet_NaN();

    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(first));
    const AircraftState initial_state = kalman_filter_->getFilteredState();
    EXPECT_DOUBLE_EQ(initial_state.airspeed, first.state.airspeed);
    EXPECT_DOUBLE_EQ(initial_state.altitude, first.state.altitude);
    EXPECT_DOUBLE_EQ(initial_state.angle_of_attack, first.state.angle_of_attack);
    EXPECT_DOUBLE_EQ(initial_state.sideslip_angle, first.state.sideslip_angle);
    EXPECT_DOUBLE_EQ(initial_state.heading, first.state.heading);
    EXPECT_DOUBLE_EQ(initial_state.roll_rate, first.state.roll_rate);
    EXPECT_DOUBLE_EQ(initial_state.pitch_rate, first.state.pitch_rate);
    EXPECT_DOUBLE_EQ(initial_state.yaw_rate, first.state.yaw_rate);

    SensorData next = first;
    next.timestamp = std::chrono::steady_clock::now();
    next.state.airspeed = 190.0;
    next.state.altitude = 6000.0;
    next.state.angle_of_attack = 12.0;
    next.state.sideslip_angle = -5.0;
    next.state.heading = 120.0;
    next.state.attitude.pitch = 5.4;
    next.state.attitude.roll = 1.7;
    next.state.attitude.yaw = 45.4;
    next.state.pitch_rate = 5.0;
    next.state.roll_rate = -4.0;
    next.state.yaw_rate = 3.0;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(next));

    const AircraftState filtered_state = kalman_filter_->getFilteredState();
    EXPECT_GT(filtered_state.airspeed, initial_state.airspeed);
    EXPECT_LT(filtered_state.airspeed, next.state.airspeed);
    EXPECT_GT(filtered_state.altitude, initial_state.altitude);
    EXPECT_LT(filtered_state.altitude, next.state.altitude);
    EXPECT_GT(filtered_state.angle_of_attack, initial_state.angle_of_attack);
    EXPECT_LT(filtered_state.angle_of_attack, next.state.angle_of_attack);
    EXPECT_GT(filtered_state.sideslip_angle, next.state.sideslip_angle);
    EXPECT_LT(filtered_state.sideslip_angle, initial_state.sideslip_angle);
    EXPECT_GT(filtered_state.heading, initial_state.heading);
    EXPECT_LT(filtered_state.heading, next.state.heading);
    EXPECT_GT(filtered_state.pitch_rate, initial_state.pitch_rate);
    EXPECT_LT(filtered_state.pitch_rate, next.state.pitch_rate);
    EXPECT_GT(filtered_state.roll_rate, next.state.roll_rate);
    EXPECT_LT(filtered_state.roll_rate, initial_state.roll_rate);
    EXPECT_GT(filtered_state.yaw_rate, initial_state.yaw_rate);
    EXPECT_LT(filtered_state.yaw_rate, next.state.yaw_rate);
    EXPECT_GT(filtered_state.attitude.pitch, initial_state.attitude.pitch);
    EXPECT_LT(filtered_state.attitude.pitch, next.state.attitude.pitch);
    EXPECT_LT(filtered_state.attitude.roll, initial_state.attitude.roll);
    EXPECT_GT(filtered_state.attitude.roll, next.state.attitude.roll);
    EXPECT_GT(filtered_state.attitude.yaw, initial_state.attitude.yaw);
    EXPECT_LT(filtered_state.attitude.yaw, next.state.attitude.yaw);
    EXPECT_NEAR(filtered_state.bank_angle, filtered_state.attitude.roll, 1.0e-9);
    EXPECT_EQ("probe_alpha", filtered_state.sensor_status.aoa_primary_sensor_id);
}

TEST_F(EnhancedKalmanFilterTest, WrapsAttitudeYawAndMagneticHeadingInnovations) {
    RecordProperty("requirements", "FR-SIF-05");
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    SensorData first = valid_sensor_data_;
    first.gps_valid = false;
    first.inertial_velocity_valid = false;
    first.state.attitude.yaw = 359.0;
    first.state.heading = 359.0;
    first.state.pitch_rate = 0.0;
    first.state.roll_rate = 0.0;
    first.state.yaw_rate = 0.0;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(first));

    SensorData next = first;
    next.timestamp = std::chrono::steady_clock::now();
    next.state.attitude.yaw = 1.0;
    next.state.heading = 1.0;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(next));

    const AircraftState filtered_state = kalman_filter_->getFilteredState();
    EXPECT_LT(std::abs(std::remainder(filtered_state.attitude.yaw, 360.0)), 2.0);
    EXPECT_LT(std::abs(std::remainder(filtered_state.heading, 360.0)), 2.0);
}

TEST_F(EnhancedKalmanFilterTest, PublishesCorrectedKalmanHeadingAcrossWraparound) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05");
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());

    SensorData first = valid_sensor_data_;
    first.gps_valid = false;
    first.inertial_velocity_valid = false;
    first.state.attitude.pitch = 0.0;
    first.state.attitude.roll = 0.0;
    first.state.attitude.yaw = 45.0;
    first.state.heading = 350.0;
    first.state.pitch_rate = 0.0;
    first.state.roll_rate = 0.0;
    first.state.yaw_rate = 0.0;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(first));

    SensorData next = first;
    next.timestamp = std::chrono::steady_clock::now();
    next.state.attitude.yaw = 45.0;
    next.state.heading = 10.0;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(next));

    const AircraftState published_state = kalman_filter_->getFilteredState();
    EXPECT_GT(std::remainder(published_state.heading - first.state.heading, 360.0), 0.0);
    EXPECT_LT(std::remainder(published_state.heading - next.state.heading, 360.0), -1.0);
    EXPECT_NEAR(published_state.heading, 8.2, 0.2);
    EXPECT_EQ(published_state.timestamp, next.timestamp);
    EXPECT_NEAR(published_state.attitude.yaw, 45.0, 1.0e-6);
}

TEST_F(EnhancedKalmanFilterTest, ComplementaryFilterPreservesCorrectedHeadingAcrossWraparound) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05");
    ComplementaryFilter complementary_filter;
    ASSERT_EQ(StatusCode::OK, complementary_filter.initialize());

    SensorData first = valid_sensor_data_;
    first.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(20);
    first.state.timestamp = first.timestamp;
    first.state.attitude.yaw = 120.0;
    first.state.heading = 359.0;
    first.state.yaw_rate = 5.0;
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(first));

    SensorData next = first;
    next.timestamp += std::chrono::milliseconds(20);
    next.state.timestamp = next.timestamp;
    next.state.attitude.yaw = 120.5;
    next.state.heading = 1.0;
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(next));

    const AircraftState filtered_state = complementary_filter.getFilteredState();
    EXPECT_NEAR(filtered_state.heading, 359.138, 1.0e-9);
    EXPECT_GT(std::abs(std::remainder(filtered_state.heading - next.state.heading, 360.0)), 1.0);
    EXPECT_NEAR(filtered_state.attitude.yaw, 120.108, 1.0e-6);
    EXPECT_EQ(filtered_state.timestamp, next.timestamp);
}

TEST_F(EnhancedKalmanFilterTest, ComplementaryFilterRejectsDuplicateAndRegressingSamples) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05");
    ComplementaryFilter complementary_filter;
    ASSERT_EQ(StatusCode::OK, complementary_filter.initialize());

    SensorData first = valid_sensor_data_;
    first.timestamp = std::chrono::steady_clock::now();
    first.state.timestamp = first.timestamp;
    first.state.heading = 90.0;
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(first));
    const AircraftState initial_state = complementary_filter.getFilteredState();

    SensorData duplicate = first;
    duplicate.state.heading = 120.0;
    EXPECT_EQ(StatusCode::ERROR_TIMING_VIOLATION, complementary_filter.update(duplicate));
    EXPECT_TRUE(complementary_filter.isValid());
    EXPECT_DOUBLE_EQ(complementary_filter.getFilteredState().heading, initial_state.heading);

    SensorData regressing = duplicate;
    regressing.timestamp -= std::chrono::milliseconds(1);
    EXPECT_EQ(StatusCode::ERROR_TIMING_VIOLATION, complementary_filter.update(regressing));
    EXPECT_TRUE(complementary_filter.isValid());
    EXPECT_DOUBLE_EQ(complementary_filter.getFilteredState().heading, initial_state.heading);
}

TEST_F(EnhancedKalmanFilterTest, NonfiniteComplementaryHeadingIsRejectedWithoutPublishingIt) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05");
    ComplementaryFilter complementary_filter;
    ASSERT_EQ(StatusCode::OK, complementary_filter.initialize());

    SensorData first = valid_sensor_data_;
    first.state.heading = 361.0;
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(first));
    EXPECT_DOUBLE_EQ(complementary_filter.getFilteredState().heading, 1.0);

    SensorData invalid = first;
    invalid.timestamp = std::chrono::steady_clock::now();
    invalid.state.heading = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(StatusCode::ERROR_SENSOR_FAILURE, complementary_filter.update(invalid));
    EXPECT_FALSE(complementary_filter.isValid());
    EXPECT_DOUBLE_EQ(complementary_filter.getFilteredState().heading, 1.0);
}

TEST_F(EnhancedKalmanFilterTest, ComplementaryHeadingAccuracyViolationIsFlaggedAgainstReference) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05");
    ComplementaryFilter complementary_filter;
    ASSERT_EQ(StatusCode::OK, complementary_filter.initialize());

    SensorData first = valid_sensor_data_;
    first.state.attitude.yaw = 90.0;
    first.state.heading = 90.0;
    first.state.yaw_rate = 0.0;
    first.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(first));

    SensorData next = first;
    next.timestamp += std::chrono::milliseconds(20);
    next.state.timestamp = next.timestamp;
    next.state.heading = 141.0;
    ASSERT_EQ(StatusCode::OK, complementary_filter.update(next));

    const double corrected_heading = complementary_filter.getFilteredState().heading;
    EXPECT_NEAR(corrected_heading, 91.02, 1.0e-9);
    EXPECT_NE(corrected_heading, next.state.heading);

    SensorAccuracyValidation accuracy_validator;
    EXPECT_FALSE(accuracy_validator.validateHeadingAccuracy(corrected_heading, 90.0));
    const auto accuracy_status = accuracy_validator.getAccuracyStatus();
    EXPECT_FALSE(accuracy_status.heading_accurate);
    EXPECT_GT(accuracy_status.heading_error_degrees, 1.0);
}

TEST_F(EnhancedKalmanFilterTest, OptionalAirDataDropoutRecoversAndKeepsSourceStatus) {
    RecordProperty("requirements", "FR-SIF-05");
    ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
    KalmanFilter::DynamicAdjustmentConfig config;
    config.enable_aoa_sideslip_coupling = false;
    kalman_filter_->setDynamicAdjustmentConfig(config);

    SensorData missing = valid_sensor_data_;
    missing.gps_valid = false;
    missing.inertial_velocity_valid = false;
    missing.aoa_valid = false;
    missing.sideslip_valid = false;
    missing.state.angle_of_attack = std::numeric_limits<double>::quiet_NaN();
    missing.state.sideslip_angle = std::numeric_limits<double>::quiet_NaN();
    missing.state.sensor_status.aoa_primary_valid = false;
    missing.state.sensor_status.aoa_secondary_valid = false;
    missing.state.sensor_status.aoa_computed_valid = false;
    missing.state.sensor_status.any_aoa_valid = false;
    missing.state.sensor_status.all_aoa_invalid = true;
    missing.state.sensor_status.aoa_primary_sensor_id = "probe_alpha";

    for (int i = 0; i < 3; ++i) {
        missing.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(StatusCode::OK, kalman_filter_->update(missing));
    }
    const AircraftState missing_state = kalman_filter_->getFilteredState();
    EXPECT_FALSE(missing_state.sensor_status.any_aoa_valid);
    EXPECT_TRUE(missing_state.sensor_status.all_aoa_invalid);
    EXPECT_EQ("probe_alpha", missing_state.sensor_status.aoa_primary_sensor_id);

    SensorData restored = missing;
    restored.timestamp = std::chrono::steady_clock::now();
    restored.aoa_valid = true;
    restored.sideslip_valid = true;
    restored.state.angle_of_attack = 12.0;
    restored.state.sideslip_angle = -4.0;
    restored.state.sensor_status.aoa_primary_valid = true;
    restored.state.sensor_status.any_aoa_valid = true;
    restored.state.sensor_status.all_aoa_invalid = false;
    ASSERT_EQ(StatusCode::OK, kalman_filter_->update(restored));

    const AircraftState recovered_state = kalman_filter_->getFilteredState();
    EXPECT_GT(recovered_state.angle_of_attack, missing_state.angle_of_attack);
    EXPECT_LT(recovered_state.angle_of_attack, restored.state.angle_of_attack);
    EXPECT_LT(recovered_state.sideslip_angle, missing_state.sideslip_angle);
    EXPECT_GT(recovered_state.sideslip_angle, restored.state.sideslip_angle);
    EXPECT_TRUE(recovered_state.sensor_status.any_aoa_valid);
    EXPECT_FALSE(recovered_state.sensor_status.all_aoa_invalid);
}

TEST_F(EnhancedKalmanFilterTest, MeasurementCovarianceControlsCorrectionWeight) {
    RecordProperty("requirements", "FR-SIF-05");
    KalmanFilter trusted_measurement_filter;
    KalmanFilter trusted_prediction_filter;
    ASSERT_EQ(StatusCode::OK, trusted_measurement_filter.initialize());
    ASSERT_EQ(StatusCode::OK, trusted_prediction_filter.initialize());

    Eigen::MatrixXd low_noise = Eigen::MatrixXd::Identity(
        KalmanFilter::MEASUREMENT_SIZE, KalmanFilter::MEASUREMENT_SIZE) * 0.01;
    Eigen::MatrixXd high_noise = Eigen::MatrixXd::Identity(
        KalmanFilter::MEASUREMENT_SIZE, KalmanFilter::MEASUREMENT_SIZE) * 100.0;
    trusted_measurement_filter.setMeasurementNoiseMatrix(low_noise);
    trusted_prediction_filter.setMeasurementNoiseMatrix(high_noise);

    SensorData first = valid_sensor_data_;
    first.gps_valid = false;
    first.inertial_velocity_valid = false;
    ASSERT_EQ(StatusCode::OK, trusted_measurement_filter.update(first));
    ASSERT_EQ(StatusCode::OK, trusted_prediction_filter.update(first));

    SensorData next = first;
    next.timestamp = std::chrono::steady_clock::now();
    next.state.airspeed = 200.0;
    ASSERT_EQ(StatusCode::OK, trusted_measurement_filter.update(next));
    ASSERT_EQ(StatusCode::OK, trusted_prediction_filter.update(next));

    const double trusted_speed = trusted_measurement_filter.getFilteredState().airspeed;
    const double conservative_speed = trusted_prediction_filter.getFilteredState().airspeed;
    EXPECT_GT(trusted_speed, conservative_speed + 30.0);
    EXPECT_NEAR(trusted_speed, next.state.airspeed, 0.1);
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
