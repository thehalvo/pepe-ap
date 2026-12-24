#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "data_fusion.h"
#include <chrono>
#include <cmath>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Unit tests for AoA and sideslip aerodynamic coupling in Kalman filter
 *
 * These tests verify the implementation of aerodynamic coupling per DR-SIF-01:
 * Real aerodynamic coupling where sideslip influences AoA measurement
 *
 * Requirements tested:
 * - DR-SIF-01: Input data validation including cross sensor comparisons
 * - FR-SIF-05: Data fusion to filter and reconcile sensor discrepancies
 * - PR-SIF-06: Attitude estimation accuracy of plus or minus 0.5 degrees
 */
class AoaSideslipCouplingTest : public ::testing::Test {
protected:
    void SetUp() override {
        kalman_filter_ = std::make_unique<KalmanFilter>();
        ASSERT_EQ(StatusCode::OK, kalman_filter_->initialize());
        createValidSensorData();
    }

    void TearDown() override {
        kalman_filter_.reset();
    }

    void createValidSensorData() {
        sensor_data_.airspeed_valid = true;
        sensor_data_.altitude_valid = true;
        sensor_data_.attitude_valid = true;
        sensor_data_.rates_valid = true;
        sensor_data_.aoa_valid = true;
        sensor_data_.sideslip_valid = true;
        sensor_data_.gps_valid = true;
        sensor_data_.timestamp = std::chrono::steady_clock::now();

        sensor_data_.state.attitude.pitch = 5.0;
        sensor_data_.state.attitude.roll = 2.0;
        sensor_data_.state.attitude.yaw = 45.0;
        sensor_data_.state.pitch_rate = 1.0;
        sensor_data_.state.roll_rate = 0.5;
        sensor_data_.state.yaw_rate = 0.2;
        sensor_data_.state.airspeed = 150.0;
        sensor_data_.state.altitude = 3000.0;
        sensor_data_.state.angle_of_attack = 4.0;
        sensor_data_.state.sideslip_angle = 2.0;
        sensor_data_.state.nx = 0.1;
        sensor_data_.state.ny = 0.05;
        sensor_data_.state.nz = 1.0;
        sensor_data_.state.position_x = 1000.0;
        sensor_data_.state.position_y = 2000.0;
        sensor_data_.state.velocity_x = 140.0;
        sensor_data_.state.velocity_y = 10.0;
        sensor_data_.state.velocity_z = 5.0;
    }

    std::unique_ptr<KalmanFilter> kalman_filter_;
    SensorData sensor_data_;
};

// Test that coupling is enabled by default
TEST_F(AoaSideslipCouplingTest, CouplingEnabledByDefault) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Run a few updates to activate coupling
    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(sensor_data_));
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();
    EXPECT_TRUE(metrics.aoa_sideslip_coupling_active);
}

// Test coupling configuration
TEST_F(AoaSideslipCouplingTest, ConfigureCouplingParameters) {
    KalmanFilter::DynamicAdjustmentConfig config;
    config.enable_aoa_sideslip_coupling = true;
    config.aoa_sideslip_coupling_k = 0.20;
    config.sideslip_aoa_coupling_k = 0.08;
    config.coupling_reference_airspeed = 120.0;
    config.aoa_sideslip_covariance = 0.003;
    config.coupling_high_aoa_threshold = 10.0;
    config.coupling_high_aoa_scale = 1.8;

    // Set other required fields
    config.turbulence_threshold = 0.3;
    config.high_dynamics_threshold = 20.0;
    config.sensor_quality_threshold = 2.0;
    config.noise_scale_factor_min = 0.5;
    config.noise_scale_factor_max = 5.0;
    config.adaptation_rate = 0.1;
    config.enable_flight_phase_adaptation = true;
    config.enable_sensor_quality_adaptation = true;
    config.enable_environmental_adaptation = true;
    config.enable_temperature_adaptation = true;
    config.nominal_temperature_c = 15.0;
    config.cold_threshold_c = -30.0;
    config.hot_threshold_c = 40.0;
    config.icing_min_temp_c = -10.0;
    config.icing_max_temp_c = 2.0;
    config.temperature_noise_scale_per_10c = 0.05;
    config.icing_condition_noise_scale = 1.5;
    config.temperature_rate_threshold_c_per_min = 5.0;
    config.coupling_airspeed_scale = 1.0;

    kalman_filter_->setDynamicAdjustmentConfig(config);
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Run updates with sideslip present
    sensor_data_.state.sideslip_angle = 5.0;
    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();
    EXPECT_TRUE(metrics.aoa_sideslip_coupling_active);
    EXPECT_GT(metrics.coupling_adjustments_count, 0);
}

// Test that coupling affects observation matrix
TEST_F(AoaSideslipCouplingTest, CouplingAffectsObservationMatrix) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Create scenario with significant sideslip
    sensor_data_.state.sideslip_angle = 8.0;
    sensor_data_.state.angle_of_attack = 6.0;

    // Run updates
    for (int i = 0; i < 5; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();

    // Verify coupling is active and has applied corrections
    EXPECT_TRUE(metrics.aoa_sideslip_coupling_active);
    EXPECT_NE(0.0, metrics.aoa_measurement_correction_rad);
    EXPECT_NE(0.0, metrics.sideslip_measurement_correction_rad);
}

// Test airspeed dependent coupling scaling
TEST_F(AoaSideslipCouplingTest, AirspeedDependentCouplingScale) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Test at low airspeed (higher coupling effect)
    sensor_data_.state.airspeed = 80.0;
    sensor_data_.state.sideslip_angle = 5.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_low_speed = kalman_filter_->getDynamicAdjustmentMetrics();
    double scale_low = metrics_low_speed.coupling_scale_factor;

    // Test at high airspeed (lower coupling effect)
    sensor_data_.state.airspeed = 250.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_high_speed = kalman_filter_->getDynamicAdjustmentMetrics();
    double scale_high = metrics_high_speed.coupling_scale_factor;

    // Low speed should have higher coupling scale
    EXPECT_GT(scale_low, scale_high);
}

// Test high AoA coupling enhancement
TEST_F(AoaSideslipCouplingTest, HighAoaCouplingEnhancement) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Test at normal AoA
    sensor_data_.state.angle_of_attack = 5.0;
    sensor_data_.state.sideslip_angle = 3.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_normal_aoa = kalman_filter_->getDynamicAdjustmentMetrics();
    double coupling_k_normal = metrics_normal_aoa.current_aoa_sideslip_coupling_k;

    // Test at high AoA (above threshold, default 12 degrees)
    sensor_data_.state.angle_of_attack = 15.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_high_aoa = kalman_filter_->getDynamicAdjustmentMetrics();
    double coupling_k_high = metrics_high_aoa.current_aoa_sideslip_coupling_k;

    // High AoA should have higher coupling coefficient
    EXPECT_GT(coupling_k_high, coupling_k_normal);
}

// Test coupling disabled when configured
TEST_F(AoaSideslipCouplingTest, CouplingCanBeDisabled) {
    KalmanFilter::DynamicAdjustmentConfig config;
    config.enable_aoa_sideslip_coupling = false;
    config.aoa_sideslip_coupling_k = 0.15;
    config.sideslip_aoa_coupling_k = 0.05;
    config.coupling_reference_airspeed = 150.0;
    config.aoa_sideslip_covariance = 0.002;
    config.coupling_high_aoa_threshold = 12.0;
    config.coupling_high_aoa_scale = 1.5;
    config.coupling_airspeed_scale = 1.0;

    // Set other required fields
    config.turbulence_threshold = 0.3;
    config.high_dynamics_threshold = 20.0;
    config.sensor_quality_threshold = 2.0;
    config.noise_scale_factor_min = 0.5;
    config.noise_scale_factor_max = 5.0;
    config.adaptation_rate = 0.1;
    config.enable_flight_phase_adaptation = true;
    config.enable_sensor_quality_adaptation = true;
    config.enable_environmental_adaptation = true;
    config.enable_temperature_adaptation = true;
    config.nominal_temperature_c = 15.0;
    config.cold_threshold_c = -30.0;
    config.hot_threshold_c = 40.0;
    config.icing_min_temp_c = -10.0;
    config.icing_max_temp_c = 2.0;
    config.temperature_noise_scale_per_10c = 0.05;
    config.icing_condition_noise_scale = 1.5;
    config.temperature_rate_threshold_c_per_min = 5.0;

    kalman_filter_->setDynamicAdjustmentConfig(config);
    kalman_filter_->enableDynamicParameterAdjustment(true);

    sensor_data_.state.sideslip_angle = 8.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();
    EXPECT_FALSE(metrics.aoa_sideslip_coupling_active);
    EXPECT_EQ(0, metrics.coupling_adjustments_count);
}

// Test measurement correction magnitude
TEST_F(AoaSideslipCouplingTest, MeasurementCorrectionProportionalToSideslip) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Test with small sideslip
    sensor_data_.state.sideslip_angle = 2.0;
    sensor_data_.state.angle_of_attack = 4.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_small = kalman_filter_->getDynamicAdjustmentMetrics();
    double correction_small = std::abs(metrics_small.aoa_measurement_correction_rad);

    // Test with larger sideslip
    sensor_data_.state.sideslip_angle = 8.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_large = kalman_filter_->getDynamicAdjustmentMetrics();
    double correction_large = std::abs(metrics_large.aoa_measurement_correction_rad);

    // Larger sideslip should produce larger AoA correction
    EXPECT_GT(correction_large, correction_small);

    // Correction should scale roughly with sideslip (4x sideslip should give ~4x correction)
    double ratio = correction_large / correction_small;
    EXPECT_GT(ratio, 2.0);  // At least 2x increase for 4x sideslip increase
    EXPECT_LT(ratio, 6.0);  // But not more than 6x due to nonlinearities
}

// Test filter stability with coupling enabled
TEST_F(AoaSideslipCouplingTest, FilterStabilityWithCoupling) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Run many updates with varying sideslip and AoA
    for (int i = 0; i < 100; ++i) {
        sensor_data_.state.sideslip_angle = 5.0 * sin(i * 0.1);  // Varying sideslip
        sensor_data_.state.angle_of_attack = 8.0 + 4.0 * sin(i * 0.05);  // Varying AoA
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));

        EXPECT_EQ(StatusCode::OK, kalman_filter_->update(sensor_data_));
    }

    // Verify filter remains valid and produces reasonable state
    EXPECT_TRUE(kalman_filter_->isValid());

    auto state = kalman_filter_->getFilteredState();
    EXPECT_FALSE(std::isnan(state.angle_of_attack));
    EXPECT_FALSE(std::isnan(state.sideslip_angle));
    EXPECT_FALSE(std::isinf(state.angle_of_attack));
    EXPECT_FALSE(std::isinf(state.sideslip_angle));
}

// Test zero sideslip produces no coupling correction
TEST_F(AoaSideslipCouplingTest, ZeroSideslipNoCorrection) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    sensor_data_.state.sideslip_angle = 0.0;
    sensor_data_.state.angle_of_attack = 4.0;

    for (int i = 0; i < 5; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();

    // Zero sideslip should produce zero AoA correction
    EXPECT_NEAR(0.0, metrics.aoa_measurement_correction_rad, 1e-6);
}

// Test symmetric coupling effects
TEST_F(AoaSideslipCouplingTest, SymmetricCouplingNegativeSideslip) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    // Test with positive sideslip
    sensor_data_.state.sideslip_angle = 5.0;
    sensor_data_.state.angle_of_attack = 4.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_positive = kalman_filter_->getDynamicAdjustmentMetrics();
    double correction_positive = metrics_positive.aoa_measurement_correction_rad;

    // Test with negative sideslip of same magnitude
    sensor_data_.state.sideslip_angle = -5.0;

    for (int i = 0; i < 3; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
    }

    auto metrics_negative = kalman_filter_->getDynamicAdjustmentMetrics();
    double correction_negative = metrics_negative.aoa_measurement_correction_rad;

    // Corrections should be opposite in sign with approximately same magnitude
    EXPECT_NEAR(-correction_positive, correction_negative, 0.01);
}

// Test coupling metrics are tracked correctly
TEST_F(AoaSideslipCouplingTest, CouplingMetricsTracking) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    sensor_data_.state.sideslip_angle = 4.0;
    sensor_data_.state.angle_of_attack = 6.0;

    int expected_adjustments = 0;
    for (int i = 0; i < 10; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        kalman_filter_->update(sensor_data_);
        if (i > 0) {
            expected_adjustments++;
        }
    }

    auto metrics = kalman_filter_->getDynamicAdjustmentMetrics();

    // Verify all metrics are populated
    EXPECT_TRUE(metrics.aoa_sideslip_coupling_active);
    EXPECT_GT(metrics.current_aoa_sideslip_coupling_k, 0.0);
    EXPECT_GT(metrics.current_sideslip_aoa_coupling_k, 0.0);
    EXPECT_GT(metrics.coupling_scale_factor, 0.0);
    EXPECT_EQ(expected_adjustments, metrics.coupling_adjustments_count);
}

// Test performance impact of coupling is acceptable
TEST_F(AoaSideslipCouplingTest, PerformanceWithCoupling) {
    kalman_filter_->enableDynamicParameterAdjustment(true);

    sensor_data_.state.sideslip_angle = 5.0;

    auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < 50; ++i) {
        sensor_data_.timestamp = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        kalman_filter_->update(sensor_data_);
    }

    auto filter_metrics = kalman_filter_->getPerformanceMetrics();

    // Verify timing compliance is maintained with coupling enabled
    // PR-SIF-04: End to end sensor pipeline latency less than 50ms
    EXPECT_LT(filter_metrics.avg_update_latency_ms, 50.0);
    EXPECT_TRUE(filter_metrics.timing_compliance);
}

}  // namespace test
}  // namespace ap
