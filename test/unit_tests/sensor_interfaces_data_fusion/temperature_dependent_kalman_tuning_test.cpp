/**
 * @file temperature_dependent_kalman_tuning_test.cpp
 * @brief Unit tests for temperature dependent Kalman covariance tuning per DR-SIF-01
 *
 * Tests verify that the Kalman filter properly adjusts process and measurement
 * noise covariance based on temperature conditions including:
 *   Temperature tracking and history management
 *   Temperature noise scale factor calculation
 *   Icing condition detection from temperature
 *   Temperature rate of change calculation
 *   Targeted covariance adjustment for icing conditions
 *
 * @requirement [DR-SIF-01] Input data validation including range checks, rate of change
 *              checks, and cross sensor comparisons. Temperature dependent covariance
 *              tuning is required to maintain sensor fusion accuracy across the full
 *              operational temperature envelope (-55C to +50C).
 */

#include "data_fusion.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <cmath>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class TemperatureDependentKalmanTuningTest : public ::testing::Test {
protected:
    void SetUp() override {
        filter_ = std::make_unique<KalmanFilter>();
        filter_->initialize();
        filter_->enableDynamicParameterAdjustment(true);
    }

    void TearDown() override {
        filter_.reset();
    }

    SensorData createValidSensorData(double temperature_c = 15.0) {
        SensorData data;
        data.state.temperature_c = temperature_c;
        data.state.airspeed = 250.0;
        data.state.altitude = 35000.0;
        data.state.attitude.pitch = 2.0;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 90.0;
        data.state.pitch_rate = 0.1;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.angle_of_attack = 3.0;
        data.state.sideslip_angle = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        data.state.velocity_x = 128.6;  // ~250 knots in m/s
        data.state.velocity_y = 0.0;
        data.state.velocity_z = 0.0;
        data.state.icing_detected = false;
        data.state.heavy_rain = false;
        data.state.sensor_degradation = 0.0;

        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;
        data.temperature_valid = true;
        data.timestamp = std::chrono::steady_clock::now();

        return data;
    }

    std::unique_ptr<KalmanFilter> filter_;
};

// Test: Verify temperature tracking initialization
TEST_F(TemperatureDependentKalmanTuningTest, TemperatureTrackingInitialization) {
    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Initial temperature should be ISA standard day
    EXPECT_DOUBLE_EQ(metrics.current_temperature_c, 15.0);
    EXPECT_DOUBLE_EQ(metrics.temperature_noise_scale_factor, 1.0);
    EXPECT_DOUBLE_EQ(metrics.temperature_rate_c_per_min, 0.0);
    EXPECT_FALSE(metrics.icing_conditions_detected);
    EXPECT_FALSE(metrics.temperature_adaptation_active);
    EXPECT_EQ(metrics.temperature_adjustments_count, 0);
}

// Test: Verify temperature tracking updates with sensor data
TEST_F(TemperatureDependentKalmanTuningTest, TemperatureTrackingUpdates) {
    // Process sensor data with specific temperature
    SensorData data = createValidSensorData(20.0);

    // Need multiple updates to get past initial state
    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    EXPECT_NEAR(metrics.current_temperature_c, 20.0, 0.1);
    EXPECT_TRUE(metrics.temperature_adaptation_active);
}

// Test: Verify noise scale factor at nominal temperature
TEST_F(TemperatureDependentKalmanTuningTest, NominalTemperatureNoiseScale) {
    // At nominal temperature (15C), noise scale should be close to 1.0
    SensorData data = createValidSensorData(15.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // At nominal temperature, scale factor should be very close to 1.0
    EXPECT_NEAR(metrics.temperature_noise_scale_factor, 1.0, 0.1);
}

// Test: Verify increased noise scale at cold temperatures
TEST_F(TemperatureDependentKalmanTuningTest, ColdTemperatureIncreasesNoise) {
    // At very cold temperatures, noise scale should increase
    SensorData data = createValidSensorData(-40.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // At -40C (55C deviation from nominal 15C), scale should be > 1.0
    EXPECT_GT(metrics.temperature_noise_scale_factor, 1.0);
}

// Test: Verify increased noise scale at hot temperatures
TEST_F(TemperatureDependentKalmanTuningTest, HotTemperatureIncreasesNoise) {
    // At hot temperatures, noise scale should increase
    SensorData data = createValidSensorData(45.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // At 45C (30C deviation from nominal 15C), scale should be > 1.0
    EXPECT_GT(metrics.temperature_noise_scale_factor, 1.0);
}

// Test: Verify icing detection at appropriate temperature range
TEST_F(TemperatureDependentKalmanTuningTest, IcingDetectionInTemperatureRange) {
    // At 0C with moisture, icing should be detected
    SensorData data = createValidSensorData(0.0);
    data.state.icing_detected = true;  // Moisture present

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    EXPECT_TRUE(metrics.icing_conditions_detected);
    EXPECT_EQ(metrics.current_environment, EnvironmentalCondition::ICING);
}

// Test: Verify no icing detection outside temperature range
TEST_F(TemperatureDependentKalmanTuningTest, NoIcingOutsideTemperatureRange) {
    // At 25C, even with moisture indicator, no icing should be detected
    SensorData data = createValidSensorData(25.0);
    data.state.icing_detected = true;  // Moisture indicator set

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // At 25C, icing should not be detected even with moisture
    EXPECT_FALSE(metrics.icing_conditions_detected);
    EXPECT_NE(metrics.current_environment, EnvironmentalCondition::ICING);
}

// Test: Verify no icing without moisture in icing temperature range
TEST_F(TemperatureDependentKalmanTuningTest, NoIcingWithoutMoisture) {
    // At 0C without moisture, icing should not be detected
    SensorData data = createValidSensorData(0.0);
    data.state.icing_detected = false;
    data.state.heavy_rain = false;
    data.state.sensor_degradation = 0.0;

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Without moisture, icing should not be detected
    EXPECT_FALSE(metrics.icing_conditions_detected);
}

// Test: Verify temperature rate of change calculation
TEST_F(TemperatureDependentKalmanTuningTest, TemperatureRateOfChangeCalculation) {
    // Process sensor data with increasing temperature to create rate of change
    for (int i = 0; i < 10; ++i) {
        // Temperature increases by 1C every 30ms
        double temp = 15.0 + (i * 1.0);
        SensorData data = createValidSensorData(temp);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Rate should be positive (temperature increasing)
    // Note: exact rate depends on timing, so just verify it is calculated
    EXPECT_NE(metrics.temperature_rate_c_per_min, 0.0);
}

// Test: Verify covariance adjustment count increments for icing
TEST_F(TemperatureDependentKalmanTuningTest, IcingCovarianceAdjustmentCount) {
    SensorData data = createValidSensorData(-2.0);  // Temperature in icing range
    data.state.icing_detected = true;

    auto initial_metrics = filter_->getDynamicAdjustmentMetrics();
    int initial_count = initial_metrics.temperature_adjustments_count;

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Adjustment count should have increased
    EXPECT_GT(metrics.temperature_adjustments_count, initial_count);
}

// Test: Verify extreme cold temperature scaling
TEST_F(TemperatureDependentKalmanTuningTest, ExtremeColdTemperatureScaling) {
    // At -50C (extreme cold), noise scale should be significantly higher
    SensorData data = createValidSensorData(-50.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics_cold = filter_->getDynamicAdjustmentMetrics();

    // Reset and test moderate cold
    filter_->reset();
    filter_->enableDynamicParameterAdjustment(true);

    SensorData data_moderate = createValidSensorData(-20.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data_moderate.timestamp = std::chrono::steady_clock::now();
        filter_->update(data_moderate);
    }

    auto metrics_moderate = filter_->getDynamicAdjustmentMetrics();

    // Extreme cold should have higher noise scale than moderate cold
    EXPECT_GT(metrics_cold.temperature_noise_scale_factor, metrics_moderate.temperature_noise_scale_factor);
}

// Test: Verify configuration of temperature parameters
TEST_F(TemperatureDependentKalmanTuningTest, TemperatureConfigurationParameters) {
    KalmanFilter::DynamicAdjustmentConfig config;

    // Set custom temperature configuration
    config.turbulence_threshold = 0.3;
    config.high_dynamics_threshold = 20.0;
    config.sensor_quality_threshold = 2.0;
    config.noise_scale_factor_min = 0.5;
    config.noise_scale_factor_max = 5.0;
    config.adaptation_rate = 0.1;
    config.enable_flight_phase_adaptation = true;
    config.enable_sensor_quality_adaptation = true;
    config.enable_environmental_adaptation = true;

    // Temperature specific configuration
    config.enable_temperature_adaptation = true;
    config.nominal_temperature_c = 20.0;  // Different from default
    config.cold_threshold_c = -25.0;
    config.hot_threshold_c = 35.0;
    config.icing_min_temp_c = -8.0;
    config.icing_max_temp_c = 5.0;
    config.temperature_noise_scale_per_10c = 0.08;
    config.icing_condition_noise_scale = 2.0;
    config.temperature_rate_threshold_c_per_min = 8.0;

    filter_->setDynamicAdjustmentConfig(config);

    // Verify configuration applied by testing behavior
    SensorData data = createValidSensorData(20.0);  // At configured nominal

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // At configured nominal temperature, scale should be close to 1.0
    EXPECT_NEAR(metrics.temperature_noise_scale_factor, 1.0, 0.1);
}

// Test: Verify temperature adaptation can be disabled
TEST_F(TemperatureDependentKalmanTuningTest, TemperatureAdaptationDisabled) {
    KalmanFilter::DynamicAdjustmentConfig config;
    config.turbulence_threshold = 0.3;
    config.high_dynamics_threshold = 20.0;
    config.sensor_quality_threshold = 2.0;
    config.noise_scale_factor_min = 0.5;
    config.noise_scale_factor_max = 5.0;
    config.adaptation_rate = 0.1;
    config.enable_flight_phase_adaptation = false;
    config.enable_sensor_quality_adaptation = false;
    config.enable_environmental_adaptation = false;
    config.enable_temperature_adaptation = false;  // Disable temperature adaptation

    // Initialize temperature config to valid values
    config.nominal_temperature_c = 15.0;
    config.cold_threshold_c = -30.0;
    config.hot_threshold_c = 40.0;
    config.icing_min_temp_c = -10.0;
    config.icing_max_temp_c = 2.0;
    config.temperature_noise_scale_per_10c = 0.05;
    config.icing_condition_noise_scale = 1.5;
    config.temperature_rate_threshold_c_per_min = 5.0;

    filter_->setDynamicAdjustmentConfig(config);

    // Process extreme temperature data
    SensorData data = createValidSensorData(-50.0);

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // With adaptation disabled, temperature scale should remain at default
    EXPECT_FALSE(metrics.temperature_adaptation_active);
}

// Test: Verify DR-SIF-01 compliance across operational envelope
TEST_F(TemperatureDependentKalmanTuningTest, DR_SIF_01_OperationalEnvelopeCompliance) {
    // Test temperatures across full operational envelope: -55C to +50C
    std::vector<double> test_temperatures = {-55.0, -40.0, -20.0, 0.0, 15.0, 30.0, 45.0, 50.0};

    for (double temp : test_temperatures) {
        filter_->reset();
        filter_->enableDynamicParameterAdjustment(true);

        SensorData data = createValidSensorData(temp);

        for (int i = 0; i < 5; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            data.timestamp = std::chrono::steady_clock::now();
            StatusCode status = filter_->update(data);

            // Verify filter continues to function across temperature range
            EXPECT_EQ(status, StatusCode::OK) << "Failed at temperature: " << temp << "C";
        }

        auto metrics = filter_->getDynamicAdjustmentMetrics();

        // Verify temperature tracking is functioning
        EXPECT_NEAR(metrics.current_temperature_c, temp, 1.0)
            << "Temperature tracking failed at: " << temp << "C";

        // Verify noise scale is within reasonable bounds (0.5 to 3.0)
        EXPECT_GE(metrics.temperature_noise_scale_factor, 0.5)
            << "Noise scale too low at: " << temp << "C";
        EXPECT_LE(metrics.temperature_noise_scale_factor, 3.0)
            << "Noise scale too high at: " << temp << "C";
    }
}

// Test: Verify supercooled icing detection
TEST_F(TemperatureDependentKalmanTuningTest, SupercooledIcingDetection) {
    // At -25C with moisture, supercooled icing should be detected
    SensorData data = createValidSensorData(-25.0);
    data.state.icing_detected = true;  // Supercooled droplets present

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Supercooled icing should be detected
    EXPECT_TRUE(metrics.icing_conditions_detected);
}

// Test: Verify no icing below -40C (ice crystals, not liquid)
TEST_F(TemperatureDependentKalmanTuningTest, NoLiquidIcingBelowMinus40C) {
    // At -45C, water is ice crystals, not supercooled liquid
    // Ice crystals cause less ice accretion on aircraft
    SensorData data = createValidSensorData(-45.0);
    data.state.heavy_rain = true;  // Precipitation present but is ice crystals

    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        data.timestamp = std::chrono::steady_clock::now();
        filter_->update(data);
    }

    auto metrics = filter_->getDynamicAdjustmentMetrics();

    // Below -40C, icing from liquid water should not be detected
    // (though ice crystal icing is possible, it is less severe)
    EXPECT_FALSE(metrics.icing_conditions_detected);
}

}  // namespace test
}  // namespace ap
