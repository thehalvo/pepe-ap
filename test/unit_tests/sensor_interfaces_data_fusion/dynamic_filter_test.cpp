#include <gtest/gtest.h>
#include <cmath>
#include <gmock/gmock.h>
#include "data_fusion.h"
#include <chrono>
#include <numeric>
#include <thread>

namespace ap {
namespace test {

class DynamicFilterTest : public ::testing::Test {
protected:
    void SetUp() override {
        filter_ = std::make_unique<KalmanFilter>();
        filter_->initialize();
        
        // Setup test sensor data
        sensor_data_.state.altitude = 5000.0;
        sensor_data_.state.airspeed = 200.0;
        sensor_data_.state.attitude.pitch = 0.0;
        sensor_data_.state.attitude.roll = 0.0;
        sensor_data_.state.attitude.yaw = 0.0;
        sensor_data_.state.pitch_rate = 0.0;
        sensor_data_.state.roll_rate = 0.0;
        sensor_data_.state.yaw_rate = 0.0;
        sensor_data_.state.nx = 0.0;
        sensor_data_.state.ny = 0.0;
        sensor_data_.state.nz = 1.0;  // 1g normal
        sensor_data_.state.angle_of_attack = 0.0;
        sensor_data_.state.sideslip_angle = 0.0;
        sensor_data_.state.position_x = 0.0;
        sensor_data_.state.position_y = 0.0;
        sensor_data_.state.position_z = 0.0;
        sensor_data_.state.velocity_x = 100.0;  // ~200 knots
        sensor_data_.state.velocity_y = 0.0;
        sensor_data_.state.velocity_z = 0.0;
        
        sensor_data_.airspeed_valid = true;
        sensor_data_.altitude_valid = true;
        sensor_data_.attitude_valid = true;
        sensor_data_.aoa_valid = true;
        sensor_data_.sideslip_valid = true;
        sensor_data_.rates_valid = true;
        sensor_data_.gps_valid = true;
    }

    std::unique_ptr<KalmanFilter> filter_;
    SensorData sensor_data_;
};

TEST_F(DynamicFilterTest, PartialConfigurationPreservesSensorModelDefaults) {
    RecordProperty("requirements", "FR-SIF-05 DR-SIF-01 DR-SIF-03");
    KalmanFilter::DynamicAdjustmentConfig config;
    config.adaptation_rate = 0.2;
    EXPECT_TRUE(config.enable_flight_phase_adaptation);
    EXPECT_TRUE(config.enable_sensor_quality_adaptation);
    EXPECT_TRUE(config.enable_environmental_adaptation);
    EXPECT_TRUE(config.enable_temperature_adaptation);
    EXPECT_TRUE(config.enable_aoa_sideslip_coupling);
    EXPECT_DOUBLE_EQ(config.nominal_temperature_c, 15.0);
    EXPECT_DOUBLE_EQ(config.aoa_sideslip_coupling_k, 0.15);
    EXPECT_DOUBLE_EQ(config.sideslip_aoa_coupling_k, 0.05);
    EXPECT_DOUBLE_EQ(config.coupling_reference_airspeed, 150.0);

    filter_->setDynamicAdjustmentConfig(config);
    filter_->enableDynamicParameterAdjustment(true);
    sensor_data_.state.temperature_c = -35.0;
    sensor_data_.state.angle_of_attack = 4.0;
    sensor_data_.state.sideslip_angle = 2.0;
    ASSERT_EQ(filter_->update(sensor_data_), StatusCode::OK);
    ASSERT_EQ(filter_->update(sensor_data_), StatusCode::OK);
    const auto metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_TRUE(metrics.temperature_adaptation_active);
    EXPECT_TRUE(metrics.aoa_sideslip_coupling_active);
    EXPECT_GT(metrics.coupling_adjustments_count, 0);
    EXPECT_TRUE(std::isfinite(metrics.measurement_noise_scale_factor));
}

/**
 * @brief Test basic dynamic parameter adjustment functionality
 * 
 * Verification Requirements:
 * - DO-178C DAL B compliance for dynamic adjustment
 * - Parameter bounds checking (0.1x to 10x nominal values)
 * - 40Hz update rate capability with <50ms latency
 */
TEST_F(DynamicFilterTest, BasicDynamicAdjustment) {
    // Enable dynamic adjustment
    filter_->enableDynamicParameterAdjustment(true);
    
    // Verify dynamic adjustment is enabled
    auto metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_TRUE(metrics.dynamic_adjustment_active);
    EXPECT_EQ(metrics.process_noise_scale_factor, 1.0);
    EXPECT_EQ(metrics.measurement_noise_scale_factor, 1.0);
    
    // Update filter multiple times to allow adjustment
    for (int i = 0; i < 20; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        StatusCode result = filter_->update(sensor_data_);
        EXPECT_EQ(result, StatusCode::OK);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        EXPECT_LT(latency, 50.0);  // Verify 50ms timing requirement
        
        // Simulate 40Hz update rate
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    
    // Verify performance metrics
    auto perf_metrics = filter_->getPerformanceMetrics();
    EXPECT_TRUE(perf_metrics.timing_compliance);
    EXPECT_GT(perf_metrics.total_updates, 0);
}

/**
 * @brief Test flight phase detection and adaptation
 * 
 * Verification Requirements:
 * - Accurate flight phase detection
 * - Appropriate parameter scaling for different phases
 * - Safety bounds enforcement
 */
TEST_F(DynamicFilterTest, FlightPhaseAdaptation) {
    filter_->enableDynamicParameterAdjustment(true);
    
    // Test takeoff phase - low altitude, moderate speed
    sensor_data_.state.altitude = 50.0;
    sensor_data_.state.airspeed = 80.0;
    sensor_data_.state.velocity_z = -5.08;  // Climbing at 1000 feet per minute
    
    for (int i = 0; i < 15; ++i) {
        filter_->update(sensor_data_);
    }
    
    auto metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics.current_flight_phase, FlightPhase::INITIAL_CLIMB);
    EXPECT_GT(metrics.process_noise_scale_factor, 1.0);  // Increased process noise for dynamic phase
    
    // Test cruise phase - high altitude, stable conditions
    sensor_data_.state.altitude = 35000.0;
    sensor_data_.state.airspeed = 450.0;
    sensor_data_.state.velocity_z = 0.0;  // Level flight
    
    for (int i = 0; i < 15; ++i) {
        filter_->update(sensor_data_);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics.current_flight_phase, FlightPhase::CRUISE);
    
    // Test approach phase - descending, moderate altitude
    sensor_data_.state.altitude = 1000.0;
    sensor_data_.state.velocity_z = 3.048;  // Descending at 600 feet per minute
    
    for (int i = 0; i < 15; ++i) {
        filter_->update(sensor_data_);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics.current_flight_phase, FlightPhase::APPROACH);
    EXPECT_LT(metrics.measurement_noise_scale_factor, 1.0);  // Trust sensors more during approach
}

/**
 * @brief Test turbulence detection and environmental adaptation
 * 
 * Verification Requirements:
 * - Turbulence level calculation based on acceleration variations
 * - Environmental condition classification
 * - Appropriate parameter adjustment for turbulent conditions
 */
TEST_F(DynamicFilterTest, TurbulenceAdaptation) {
    filter_->enableDynamicParameterAdjustment(true);
    
    // Simulate calm conditions first
    for (int i = 0; i < 20; ++i) {
        sensor_data_.state.nx = 0.05 * sin(i * 0.1);  // Small variations
        sensor_data_.state.ny = 0.03 * cos(i * 0.1);
        sensor_data_.state.nz = 1.0 + 0.02 * sin(i * 0.2);
        filter_->update(sensor_data_);
    }
    
    auto metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics.current_environment, EnvironmentalCondition::CALM);
    double calm_process_scale = metrics.process_noise_scale_factor;
    
    // Simulate moderate turbulence
    for (int i = 0; i < 30; ++i) {
        sensor_data_.state.nx = 0.4 * sin(i * 0.5) + 0.2 * cos(i * 0.3);  // Larger variations
        sensor_data_.state.ny = 0.3 * cos(i * 0.4) + 0.15 * sin(i * 0.7);
        sensor_data_.state.nz = 1.0 + 0.35 * sin(i * 0.6);
        filter_->update(sensor_data_);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_NE(metrics.current_environment, EnvironmentalCondition::CALM);
    EXPECT_GT(metrics.process_noise_scale_factor, calm_process_scale);  // Should increase in turbulence
    
    // Simulate severe turbulence
    for (int i = 0; i < 30; ++i) {
        sensor_data_.state.nx = 0.8 * sin(i * 0.8) + 0.5 * cos(i * 0.6);  // Very large variations
        sensor_data_.state.ny = 0.7 * cos(i * 0.7) + 0.4 * sin(i * 0.9);
        sensor_data_.state.nz = 1.0 + 0.6 * sin(i * 1.1);
        filter_->update(sensor_data_);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics.current_environment, EnvironmentalCondition::SEVERE_TURBULENCE);
    EXPECT_GT(metrics.process_noise_scale_factor, 1.5);  // Significant increase for severe turbulence
    EXPECT_GT(metrics.measurement_noise_scale_factor, 1.0);  // Reduced sensor trust in severe conditions
}

/**
 * @brief Test sensor quality adaptation
 * 
 * Verification Requirements:
 * - Innovation-based sensor quality assessment
 * - Dynamic measurement noise adjustment based on quality
 * - Graceful degradation with poor sensor quality
 */
TEST_F(DynamicFilterTest, SensorQualityAdaptation) {
    filter_->enableDynamicParameterAdjustment(true);
    
    // Simulate good sensor quality with low innovation
    for (int i = 0; i < 25; ++i) {
        filter_->update(sensor_data_);
    }
    
    auto metrics = filter_->getDynamicAdjustmentMetrics();
    double good_quality_measurement_scale = metrics.measurement_noise_scale_factor;
    double good_sensor_quality = metrics.sensor_quality_factor;
    EXPECT_GT(good_sensor_quality, 0.7);  // Should indicate good quality
    
    // Simulate poor sensor quality by introducing inconsistent data
    SensorData noisy_data = sensor_data_;
    for (int i = 0; i < 30; ++i) {
        // Add significant noise to create large innovations
        noisy_data.state.attitude.pitch = sensor_data_.state.attitude.pitch + 10.0 * sin(i * 0.3);
        noisy_data.state.attitude.roll = sensor_data_.state.attitude.roll + 8.0 * cos(i * 0.4);
        noisy_data.state.airspeed = sensor_data_.state.airspeed + 50.0 * sin(i * 0.2);
        filter_->update(noisy_data);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_LT(metrics.sensor_quality_factor, good_sensor_quality);  // Quality should degrade
    EXPECT_GT(metrics.measurement_noise_scale_factor, good_quality_measurement_scale);  // Should increase measurement noise
}

/**
 * @brief Test parameter bounds and safety limits
 * 
 * Verification Requirements:
 * - Parameter scaling remains within safety bounds (0.1x to 10x)
 * - Rate limiting prevents rapid parameter changes
 * - Configuration validation and clamping
 */
TEST_F(DynamicFilterTest, ParameterBoundsAndSafety) {
    filter_->enableDynamicParameterAdjustment(true);
    
    // Test configuration validation
    KalmanFilter::DynamicAdjustmentConfig config;
    config.noise_scale_factor_min = -1.0;  // Invalid (negative)
    config.noise_scale_factor_max = 20.0;  // Invalid (too high)
    config.adaptation_rate = 2.0;          // Invalid (too high)
    config.turbulence_threshold = -0.5;    // Invalid (negative)
    
    filter_->setDynamicAdjustmentConfig(config);
    
    // Verify bounds are enforced
    auto metrics = filter_->getDynamicAdjustmentMetrics();
    filter_->update(sensor_data_);
    
    // Create extreme conditions to test bounds
    for (int i = 0; i < 50; ++i) {
        sensor_data_.state.nx = 2.0 * sin(i);     // Extreme acceleration
        sensor_data_.state.ny = 2.0 * cos(i);
        sensor_data_.state.nz = 3.0;
        sensor_data_.state.pitch_rate = 100.0;   // Extreme angular rates
        sensor_data_.state.roll_rate = 100.0;
        filter_->update(sensor_data_);
    }
    
    metrics = filter_->getDynamicAdjustmentMetrics();
    
    // Verify scaling factors remain within reasonable bounds
    EXPECT_GE(metrics.process_noise_scale_factor, 0.1);
    EXPECT_LE(metrics.process_noise_scale_factor, 10.0);
    EXPECT_GE(metrics.measurement_noise_scale_factor, 0.1);
    EXPECT_LE(metrics.measurement_noise_scale_factor, 10.0);
}

/**
 * @brief Test timing compliance during dynamic adjustment
 * 
 * Verification Requirements:
 * - 40Hz update rate capability (25ms nominal)
 * - <50ms latency including dynamic parameter computation
 * - Performance metrics tracking
 */
TEST_F(DynamicFilterTest, TimingCompliance) {
    filter_->enableDynamicParameterAdjustment(true);
    
    const int NUM_UPDATES = 200;  // 5 seconds at 40Hz
    std::vector<double> latencies;
    
    auto test_start = std::chrono::steady_clock::now();
    
    for (int i = 0; i < NUM_UPDATES; ++i) {
        auto update_start = std::chrono::steady_clock::now();
        
        // Vary conditions to trigger dynamic adjustments
        sensor_data_.state.nx = 0.5 * sin(i * 0.1);
        sensor_data_.state.altitude = 5000.0 + 1000.0 * sin(i * 0.05);
        
        StatusCode result = filter_->update(sensor_data_);
        EXPECT_EQ(result, StatusCode::OK);
        
        auto update_end = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(update_end - update_start).count();
        latencies.push_back(latency);
        
        // Maintain a fixed 40Hz schedule
        const auto next_sample_time =
            test_start + std::chrono::milliseconds(25 * (i + 1));
        std::this_thread::sleep_until(next_sample_time);
    }
    
    auto test_end = std::chrono::steady_clock::now();
    double total_time = std::chrono::duration<double>(test_end - test_start).count();
    
    // Verify timing requirements
    double max_latency = *std::max_element(latencies.begin(), latencies.end());
    double avg_latency = std::accumulate(latencies.begin(), latencies.end(), 0.0) / latencies.size();
    
    EXPECT_LT(max_latency, 50.0);     // Maximum latency requirement
    EXPECT_LT(avg_latency, 25.0);     // Average should be well below limit
    EXPECT_LT(total_time, 6.0);       // Should complete in reasonable time
    
    // Verify performance metrics are tracking correctly
    auto perf_metrics = filter_->getPerformanceMetrics();
    EXPECT_TRUE(perf_metrics.timing_compliance);
    EXPECT_EQ(perf_metrics.total_updates, NUM_UPDATES);
    EXPECT_GT(perf_metrics.avg_update_latency_ms, 0.0);
    EXPECT_LT(perf_metrics.max_update_latency_ms, 50.0);
}

TEST_F(DynamicFilterTest, StartupDelayDoesNotInvalidateTiming) {
    filter_->enableDynamicParameterAdjustment(true);

    std::this_thread::sleep_for(std::chrono::milliseconds(125));

    EXPECT_EQ(filter_->update(sensor_data_), StatusCode::OK);
    const auto perf_metrics = filter_->getPerformanceMetrics();
    EXPECT_TRUE(perf_metrics.timing_compliance);
    EXPECT_EQ(perf_metrics.total_updates, 1);
}

/**
 * @brief Test enable/disable functionality
 * 
 * Verification Requirements:
 * - Clean enable/disable of dynamic adjustment
 * - Reset to base parameters when disabled
 * - No impact on filter performance when disabled
 */
TEST_F(DynamicFilterTest, EnableDisableFunctionality) {
    // Start with dynamic adjustment disabled
    EXPECT_FALSE(filter_->getDynamicAdjustmentMetrics().dynamic_adjustment_active);
    
    // Update with turbulent conditions
    for (int i = 0; i < 20; ++i) {
        sensor_data_.state.nx = 0.5 * sin(i);
        filter_->update(sensor_data_);
    }
    
    auto metrics_disabled = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(metrics_disabled.process_noise_scale_factor, 1.0);
    EXPECT_EQ(metrics_disabled.measurement_noise_scale_factor, 1.0);
    
    // Enable dynamic adjustment
    filter_->enableDynamicParameterAdjustment(true);
    EXPECT_TRUE(filter_->getDynamicAdjustmentMetrics().dynamic_adjustment_active);
    
    // Continue with turbulent conditions
    for (int i = 0; i < 30; ++i) {
        sensor_data_.state.nx = 0.5 * sin(i);
        filter_->update(sensor_data_);
    }
    
    auto metrics_enabled = filter_->getDynamicAdjustmentMetrics();
    EXPECT_GT(metrics_enabled.parameter_adjustments_count, 0);
    
    // Disable again
    filter_->enableDynamicParameterAdjustment(false);
    auto metrics_redisabled = filter_->getDynamicAdjustmentMetrics();
    EXPECT_FALSE(metrics_redisabled.dynamic_adjustment_active);
    EXPECT_EQ(metrics_redisabled.process_noise_scale_factor, 1.0);
    EXPECT_EQ(metrics_redisabled.measurement_noise_scale_factor, 1.0);
}

/**
 * @brief Test integration with existing fault detection
 * 
 * Verification Requirements:
 * - Dynamic adjustment works with sensor fault detection
 * - Appropriate response to sensor faults
 * - Maintains filter stability during faults
 */
TEST_F(DynamicFilterTest, FaultDetectionIntegration) {
    filter_->enableDynamicParameterAdjustment(true);
    
    // Establish baseline
    for (int i = 0; i < 15; ++i) {
        filter_->update(sensor_data_);
    }
    
    auto initial_metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_EQ(filter_->getSensorFaultStatus(), 0);  // No faults initially
    
    // Introduce sensor fault (extreme values)
    SensorData faulty_data = sensor_data_;
    faulty_data.state.airspeed = 1000.0;  // Unrealistic airspeed
    faulty_data.state.attitude.pitch = 95.0;  // Unrealistic pitch
    
    for (int i = 0; i < 10; ++i) {
        filter_->update(faulty_data);
    }
    
    // Should detect faults and adjust parameters accordingly
    uint32_t fault_status = filter_->getSensorFaultStatus();
    EXPECT_NE(fault_status, 0);  // Should have detected faults
    
    auto fault_metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_LT(fault_metrics.sensor_quality_factor, 0.5);  // Poor sensor quality
    EXPECT_GT(fault_metrics.measurement_noise_scale_factor, 1.5);  // Increased measurement noise
    
    // Return to good data
    for (int i = 0; i < 25; ++i) {
        filter_->update(sensor_data_);
    }
    
    // Should recover
    auto recovery_metrics = filter_->getDynamicAdjustmentMetrics();
    EXPECT_GT(recovery_metrics.sensor_quality_factor, fault_metrics.sensor_quality_factor);
}

} // namespace test
} // namespace ap
