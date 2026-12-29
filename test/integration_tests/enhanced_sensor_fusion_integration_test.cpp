/**
 * @file enhanced_sensor_fusion_integration_test.cpp
 * @brief Integration Tests for Sensor Fusion Accuracy per DO-178C VR-SIF-03
 *
 * DO-178C Verification Requirement Traceability:
 * - [VR-SIF-03]: Acceptance testing shall verify fused attitude and airspeed remain within
 *                specified tolerances of reference instrumentation across the test flight envelope
 *
 * Related Requirements:
 * - [FR-SIF-05]: System shall implement data fusion to filter and reconcile sensor discrepancies
 * - [FR-SIF-08]: System shall provide fused state estimates including attitude and air data
 * - [PR-SIF-02]: System shall maintain airspeed measurement accuracy of +/- 3 knots
 * - [PR-SIF-04]: System shall maintain sensor pipeline latency < 50ms
 * - [PR-SIF-06]: System shall maintain attitude estimation accuracy of +/- 0.5 degrees
 * - [PR-SIF-07]: System shall maintain heading estimation accuracy of +/- 1 degree
 * - [DR-SIF-03]: System shall implement configurable sensor weighting for fusion algorithms
 *
 * Test Coverage:
 * - Realistic flight scenario accuracy validation
 * - Sensor fault handling and recovery validation
 * - Redundancy cross-validation testing
 * - Dynamic parameter adjustment integration
 * - State continuity and smoothness validation
 */

#include <gtest/gtest.h>
#include "data_fusion.h"
#include "sensor_fusion_metadata.h"
#include "sensor_interface.h"
#include <array>
#include <chrono>
#include <cmath>
#include <thread>
#include <random>

namespace ap {
namespace test {

class EnhancedSensorFusionIntegrationTest : public ::testing::Test {
protected:
    void acquireSample(SensorData& sample) {
        constexpr auto update_period = std::chrono::milliseconds(20);
        if (last_acquisition_ != TimePoint{}) {
            std::this_thread::sleep_until(last_acquisition_ + update_period);
        }
        sample.timestamp = last_acquisition_ = std::chrono::steady_clock::now();
        sample.state.timestamp = sample.timestamp;
    }

    void SetUp() override {
        // Create sensor interface
        sensor_interface_ = std::make_unique<SensorInterface>();
        ASSERT_EQ(StatusCode::OK, sensor_interface_->initialize());
        
        // Create data fusion manager
        fusion_manager_ = std::make_unique<DataFusionManager>();
        
        // Add multiple Kalman filters for redundancy
        auto kalman1 = std::make_unique<KalmanFilter>();
        auto kalman2 = std::make_unique<KalmanFilter>();
        
        // Enable dynamic parameter adjustment on one filter for testing
        kalman1->enableDynamicParameterAdjustment(true);
        
        // Store reference to first filter for dynamic adjustment testing
        dynamic_filter_ = kalman1.get();
        
        ASSERT_EQ(StatusCode::OK, fusion_manager_->addFilter(std::move(kalman1)));
        ASSERT_EQ(StatusCode::OK, fusion_manager_->addFilter(std::move(kalman2)));
        
        ASSERT_EQ(StatusCode::OK, fusion_manager_->initialize());
        
        random_engine_.seed(42);
    }
    
    void TearDown() override {
        sensor_interface_.reset();
        fusion_manager_.reset();
    }
    
    // Correlate adjacent readings while preserving the specified noise variance.
    double correlatedNoise(double& previous, double noise) const {
        constexpr double persistence = 0.99;
        previous = last_acquisition_ == TimePoint{} ? noise :
            persistence * previous + std::sqrt(1.0 - persistence * persistence) * noise;
        return previous;
    }

    SensorData generateRealisticSensorData(double time_sec) {
        SensorData sensor_data;
        
        // Simulate realistic flight scenario - gentle banking turn
        double bank_angle = 15.0 * sin(time_sec * 0.1);  // Gentle oscillating bank
        double pitch_angle = 5.0 + 2.0 * sin(time_sec * 0.05); // Slight pitch variation
        double yaw_rate = bank_angle / 57.3;  // Coordinated turn relationship
        
        // Add realistic sensor noise
        std::normal_distribution<double> attitude_noise(0.0, 0.1);
        std::normal_distribution<double> rate_noise(0.0, 0.05);
        std::normal_distribution<double> airspeed_noise(0.0, 0.5);
        std::normal_distribution<double> altitude_noise(0.0, 1.0);
        
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.attitude_valid = true;
        sensor_data.rates_valid = true;
        sensor_data.aoa_valid = true;
        sensor_data.sideslip_valid = true;
        sensor_data.gps_valid = true;
        
        sensor_data.state.attitude.pitch = pitch_angle +
            correlatedNoise(attitude_error_.pitch, attitude_noise(random_engine_));
        sensor_data.state.attitude.roll = bank_angle +
            correlatedNoise(attitude_error_.roll, attitude_noise(random_engine_));
        const double yaw = time_sec * 5.0 +
            correlatedNoise(attitude_error_.yaw, attitude_noise(random_engine_));
        sensor_data.state.attitude.yaw = std::fmod(yaw + 360.0, 360.0);

        sensor_data.state.pitch_rate = 0.5 * cos(time_sec * 0.1) +
            correlatedNoise(rate_error_.pitch, rate_noise(random_engine_));
        sensor_data.state.roll_rate = 1.5 * cos(time_sec * 0.1) +
            correlatedNoise(rate_error_.roll, rate_noise(random_engine_));
        sensor_data.state.yaw_rate = yaw_rate +
            correlatedNoise(rate_error_.yaw, rate_noise(random_engine_));

        // Air data with noise
        // Correlate consecutive probe readings while retaining 0.5 knot noise.
        airspeed_error_ = 0.96 * airspeed_error_ + 0.28 * airspeed_noise(random_engine_);
        sensor_data.state.airspeed = 150.0 + airspeed_error_;
        sensor_data.state.altitude = 3000.0 + 100.0 * sin(time_sec * 0.02) + altitude_noise(random_engine_);
        
        // Flow angles with noise
        sensor_data.state.angle_of_attack = 3.0 + sin(time_sec * 0.03) +
            correlatedNoise(aoa_error_, attitude_noise(random_engine_));
        sensor_data.state.sideslip_angle = 0.5 * bank_angle / 15.0 + attitude_noise(random_engine_);
        
        // Accelerations (simplified)
        sensor_data.state.nx = 0.1 + attitude_noise(random_engine_);
        sensor_data.state.ny = bank_angle / 57.3 + attitude_noise(random_engine_); // Lateral acceleration in turn
        sensor_data.state.nz = 1.0 + attitude_noise(random_engine_);
        
        // Position and velocity (GPS)
        sensor_data.state.position_x = 1000.0 + time_sec * 140.0; // Flying east
        sensor_data.state.position_y = 2000.0 + time_sec * 10.0;  // Slight north component
        sensor_data.state.velocity_x = 140.0 + airspeed_noise(random_engine_);
        sensor_data.state.velocity_y = 10.0 + airspeed_noise(random_engine_);
        sensor_data.state.velocity_z = 5.0 * sin(time_sec * 0.02) + airspeed_noise(random_engine_);
        
        return sensor_data;
    }
    
    std::unique_ptr<SensorInterface> sensor_interface_;
    std::unique_ptr<DataFusionManager> fusion_manager_;
    KalmanFilter* dynamic_filter_;  // Reference to filter with dynamic adjustment enabled
    std::default_random_engine random_engine_;
    double airspeed_error_{0.0};
    double aoa_error_{0.0};
    Attitude attitude_error_{};
    Attitude rate_error_{};
    TimePoint last_acquisition_{};
};

/**
 * @brief Test sensor fusion with realistic flight data per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed remain
 *              within specified tolerances across the entire test flight envelope
 * @requirement [PR-SIF-04] System shall maintain sensor pipeline latency < 50ms
 * @requirement [PR-SIF-06] System shall maintain attitude estimation accuracy of +/- 0.5 degrees
 *
 * Tests complete sensor fusion pipeline with realistic flight data including:
 * - State continuity and smoothness validation
 * - Timing performance under realistic conditions
 * - Fused state validity throughout flight envelope
 */
TEST_F(EnhancedSensorFusionIntegrationTest, RealisticFlightScenario) {
    const int NUM_UPDATES = 200;
    const double UPDATE_INTERVAL = 0.025; // 40Hz update rate
    
    std::vector<double> timing_measurements;
    std::vector<AircraftState> fused_states;
    
    for (int i = 0; i < NUM_UPDATES; ++i) {
        double time_sec = i * UPDATE_INTERVAL;
        
        // Generate realistic sensor data
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        // Measure update timing
        acquireSample(sensor_data);
        auto start_time = std::chrono::steady_clock::now();
        
        // Update sensor interface
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        
        // Get sensor data from interface
        SensorData processed_data = sensor_interface_->getSensorData();
        
        // Update data fusion
        StatusCode fusion_result = fusion_manager_->update(processed_data);
        ASSERT_TRUE(fusion_result == StatusCode::OK || fusion_result == StatusCode::ERROR_TIMING_VIOLATION);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        timing_measurements.push_back(latency);
        
        // Verify fusion manager has valid data
        EXPECT_TRUE(fusion_manager_->isValid());
        EXPECT_GE(fusion_manager_->getValidFilterCount(), 1);
        
        // Store fused state for analysis
        if (fusion_manager_->isValid()) {
            fused_states.push_back(fusion_manager_->getFusedState());
        }
        
    }
    
    // Analyze timing performance
    double avg_latency = std::accumulate(timing_measurements.begin(), timing_measurements.end(), 0.0) / timing_measurements.size();
    double max_latency = *std::max_element(timing_measurements.begin(), timing_measurements.end());
    
    std::cout << "Timing Performance Analysis:" << std::endl;
    std::cout << "  Average latency: " << avg_latency << " ms" << std::endl;
    std::cout << "  Maximum latency: " << max_latency << " ms" << std::endl;
    std::cout << "  Updates processed: " << NUM_UPDATES << std::endl;
    
    // Verify timing requirements (50ms end-to-end)
    EXPECT_LT(avg_latency, 50.0);
    EXPECT_LT(max_latency, 50.0);
    
    // Verify we have sufficient valid states
    EXPECT_GE(fused_states.size(), NUM_UPDATES * 0.95); // At least 95% valid
    
    // Analyze state continuity and smoothness
    if (fused_states.size() > 10) {
        double max_attitude_jump = 0.0;
        double max_altitude_jump = 0.0;
        
        for (size_t i = 1; i < fused_states.size(); ++i) {
            double pitch_jump = abs(fused_states[i].attitude.pitch - fused_states[i-1].attitude.pitch);
            double roll_jump = abs(fused_states[i].attitude.roll - fused_states[i-1].attitude.roll);
            double yaw_jump = abs(fused_states[i].attitude.yaw - fused_states[i-1].attitude.yaw);
            if (yaw_jump > 180.0) yaw_jump = 360.0 - yaw_jump; // Handle wrap-around
            
            max_attitude_jump = std::max(max_attitude_jump, std::max({pitch_jump, roll_jump, yaw_jump}));
            
            double altitude_jump = abs(fused_states[i].altitude - fused_states[i-1].altitude);
            max_altitude_jump = std::max(max_altitude_jump, altitude_jump);
        }
        
        std::cout << "State Continuity Analysis:" << std::endl;
        std::cout << "  Max attitude jump: " << max_attitude_jump << " degrees" << std::endl;
        std::cout << "  Max altitude jump: " << max_altitude_jump << " meters" << std::endl;
        
        // Verify smooth state transitions (no large jumps)
        EXPECT_LT(max_attitude_jump, 5.0);  // No more than 5 degree jumps
        EXPECT_LT(max_altitude_jump, 50.0); // No more than 50 meter jumps
    }
}

/**
 * @brief Test sensor fault handling during fusion per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed accuracy
 * @requirement [FR-SIF-07] System shall trigger fallback data sources when invalid data detected
 *
 * Tests sensor fault detection and handling to maintain fused state accuracy
 * during normal operation, fault injection, and recovery phases.
 */
TEST_F(EnhancedSensorFusionIntegrationTest, SensorFaultHandling) {
    const int NUM_NORMAL_UPDATES = 50;
    const int NUM_FAULT_UPDATES = 20;
    const int NUM_RECOVERY_UPDATES = 30;
    
    // Phase 1: Normal operation
    for (int i = 0; i < NUM_NORMAL_UPDATES; ++i) {
        double time_sec = i * 0.025;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        acquireSample(sensor_data);
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        SensorData processed_data = sensor_interface_->getSensorData();
        
        StatusCode result = fusion_manager_->update(processed_data);
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
    }
    
    // Verify normal operation
    EXPECT_TRUE(fusion_manager_->isValid());
    auto cross_val_metrics = fusion_manager_->getCrossValidationMetrics();
    EXPECT_TRUE(cross_val_metrics.filters_consistent);
    
    // Phase 2: Introduce sensor faults
    const auto last_good = sensor_interface_->getSensorData();
    const auto delivered = sensor_interface_->getPerformanceMetrics().rate_monitor.total_updates;
    int expired = 0;
    int published_fallbacks = 0;
    for (int i = 0; i < NUM_FAULT_UPDATES; ++i) {
        double time_sec = (NUM_NORMAL_UPDATES + i) * 0.025;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        // Introduce faults
        sensor_data.state.airspeed = 600.0; // Out of range
        sensor_data.state.attitude.pitch = 95.0; // Out of range
        
        acquireSample(sensor_data);
        SensorInterface::InputValidationResult decision;
        const auto status = sensor_interface_->update(sensor_data, &decision);
        EXPECT_FALSE(decision.current_control_inputs_accepted);
        EXPECT_FALSE(decision.current_airspeed_accepted);
        EXPECT_EQ(sensor_interface_->getPerformanceMetrics().rate_monitor.total_updates, delivered);
        if (status == StatusCode::ERROR_TIMING_VIOLATION) {
            EXPECT_GE(std::chrono::steady_clock::now() - last_good.timestamp,
                      SensorInterface::MAX_RATE_SAMPLE_AGE);
            ++expired;
            continue;
        }
        ASSERT_EQ(status, StatusCode::OK);
        EXPECT_EQ(decision.data.state.oldest_contributing_sample, last_good.timestamp);
        EXPECT_LT(sensor_data.timestamp - last_good.timestamp, SensorInterface::MAX_RATE_SAMPLE_AGE);
        EXPECT_DOUBLE_EQ(decision.data.state.airspeed, last_good.state.airspeed);
        const auto before = fusion_manager_->getLatestPublishedState();
        ASSERT_TRUE(before);
        const auto result = fusion_manager_->update(decision.data);
        const auto completed = std::chrono::steady_clock::now();
        const auto after = fusion_manager_->getLatestPublishedState();
        ASSERT_TRUE(after);
        // A fallback can expire between input validation and publication.
        if (result == StatusCode::ERROR_TIMING_VIOLATION) {
            EXPECT_GE(completed - last_good.timestamp, SensorInterface::MAX_RATE_SAMPLE_AGE);
            EXPECT_EQ(after->sequence_number, before->sequence_number);
            ++expired;
            continue;
        }
        ASSERT_EQ(result, StatusCode::OK);
        EXPECT_GT(after->sequence_number, before->sequence_number);
        EXPECT_EQ(after->state.oldest_contributing_sample, last_good.timestamp);
        EXPECT_LT(after->published_at - last_good.timestamp, SensorInterface::MAX_RATE_SAMPLE_AGE);
        ++published_fallbacks;
    }
    EXPECT_GT(published_fallbacks, 0);
    EXPECT_GT(expired, 0);
    EXPECT_DOUBLE_EQ(sensor_interface_->getPerformanceMetrics().current_update_rate_hz, 0.0);
    
    // Phase 3: Recovery
    for (int i = 0; i < NUM_RECOVERY_UPDATES; ++i) {
        double time_sec = (NUM_NORMAL_UPDATES + NUM_FAULT_UPDATES + i) * 0.025;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        acquireSample(sensor_data);
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        SensorData processed_data = sensor_interface_->getSensorData();
        
        StatusCode result = fusion_manager_->update(processed_data);
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
    }
    
    // Verify recovery
    EXPECT_TRUE(fusion_manager_->isValid());
    EXPECT_GT(sensor_interface_->getPerformanceMetrics().rate_monitor.total_updates, delivered);
    std::cout << "Sensor fault handling test completed successfully" << std::endl;
}

/**
 * @brief Test redundancy and cross-validation per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused state tolerances
 * @requirement [FR-SIF-04] System shall provide at least two independent sources for critical sensors
 * @requirement [DR-SIF-02] System shall maintain separate processing paths for redundant channels
 *
 * Tests redundancy and cross-validation to ensure consistent fused state
 * with multiple redundant filter implementations.
 */
TEST_F(EnhancedSensorFusionIntegrationTest, RedundancyCrossValidation) {
    // Add a third filter for enhanced redundancy
    auto kalman3 = std::make_unique<KalmanFilter>();
    ASSERT_EQ(StatusCode::OK, fusion_manager_->addFilter(std::move(kalman3)));
    
    const int NUM_UPDATES = 100;
    
    for (int i = 0; i < NUM_UPDATES; ++i) {
        double time_sec = i * 0.025;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        acquireSample(sensor_data);
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        SensorData processed_data = sensor_interface_->getSensorData();
        
        StatusCode result = fusion_manager_->update(processed_data);
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
        // Check cross-validation metrics
        auto cross_val = fusion_manager_->getCrossValidationMetrics();
        EXPECT_GE(cross_val.num_valid_filters, 2); // At least 2 filters should be valid
        
        if (i > 10) { // Allow initial convergence
            EXPECT_LT(cross_val.max_attitude_disagreement, 10.0); // Reasonable disagreement
            EXPECT_LT(cross_val.max_position_disagreement, 100.0);
            EXPECT_LT(cross_val.max_velocity_disagreement, 20.0);
        }
        
    }
    
    // Verify final state
    EXPECT_EQ(3, fusion_manager_->getValidFilterCount());
    auto final_cross_val = fusion_manager_->getCrossValidationMetrics();
    EXPECT_TRUE(final_cross_val.filters_consistent);
    
    std::cout << "Redundancy cross-validation test completed:" << std::endl;
    std::cout << "  Valid filters: " << final_cross_val.num_valid_filters << std::endl;
    std::cout << "  Max attitude disagreement: " << final_cross_val.max_attitude_disagreement << " deg" << std::endl;
    std::cout << "  Max position disagreement: " << final_cross_val.max_position_disagreement << " m" << std::endl;
    std::cout << "  Filters consistent: " << (final_cross_val.filters_consistent ? "Yes" : "No") << std::endl;
}

/**
 * @brief Test accuracy requirements per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed remain
 *              within specified tolerances of reference instrumentation
 * @requirement [PR-SIF-02] System shall maintain airspeed measurement accuracy of +/- 3 knots
 * @requirement [PR-SIF-06] System shall maintain attitude estimation accuracy of +/- 0.5 degrees
 *
 * Tests accuracy requirements under various conditions to validate that
 * fused state meets DO-178C specified tolerances per VR-SIF-03.
 */
TEST_F(EnhancedSensorFusionIntegrationTest, AccuracyRequirements) {
    RecordProperty("requirements", "VR-SIF-03 PR-SIF-02 PR-SIF-06 PR-SIF-07");
    struct EnvelopeCondition {
        double airspeed_knots;
        double roll_degrees;
        double pitch_degrees;
        double heading_degrees;
    };
    const std::array<EnvelopeCondition, 4> envelope{{
        {70.0, -4.0, 9.0, 350.0},
        {150.0, 0.0, 3.0, 45.0},
        {240.0, 20.0, 12.0, 180.0},
        {110.0, -18.0, -3.0, 2.0}}};
    constexpr int SAMPLES_PER_CONDITION = 20;
    std::normal_distribution<double> attitude_noise(0.0, 0.1);
    std::normal_distribution<double> airspeed_noise(0.0, 0.5);

    for (const auto& condition : envelope) {
        auto scenario_fusion = std::make_unique<DataFusionManager>();
        ASSERT_EQ(StatusCode::OK,
                  scenario_fusion->addFilter(std::make_unique<KalmanFilter>()));
        ASSERT_EQ(StatusCode::OK,
                  scenario_fusion->addFilter(std::make_unique<KalmanFilter>()));
        ASSERT_EQ(StatusCode::OK, scenario_fusion->initialize());

        for (int sample_index = 0; sample_index < SAMPLES_PER_CONDITION; ++sample_index) {
            SensorData sensor_data;
            sensor_data.airspeed_valid = true;
            sensor_data.altitude_valid = true;
            sensor_data.attitude_valid = true;
            sensor_data.aoa_valid = true;
            sensor_data.sideslip_valid = true;
            sensor_data.rates_valid = true;
            sensor_data.state.airspeed = condition.airspeed_knots +
                airspeed_noise(random_engine_);
            sensor_data.state.altitude = 10000.0;
            sensor_data.state.attitude.roll = condition.roll_degrees +
                attitude_noise(random_engine_);
            sensor_data.state.attitude.pitch = condition.pitch_degrees +
                attitude_noise(random_engine_);
            sensor_data.state.attitude.yaw = condition.heading_degrees +
                attitude_noise(random_engine_);
            sensor_data.state.heading = condition.heading_degrees +
                attitude_noise(random_engine_);
            sensor_data.state.angle_of_attack = 3.0;
            sensor_data.state.nz = 1.0;
            acquireSample(sensor_data);
            prepareSensorFusionMetadata(sensor_data, "FLIGHT_TEST_SENSOR_SUITE");

            SensorData instrument;
            instrument.airspeed_valid = true;
            instrument.altitude_valid = true;
            instrument.attitude_valid = true;
            instrument.timestamp = instrument.state.timestamp = sensor_data.timestamp;
            instrument.state.airspeed = instrument.airspeed_knots =
                condition.airspeed_knots;
            instrument.state.altitude = instrument.altitude_ft = 10000.0;
            instrument.state.attitude.roll = condition.roll_degrees;
            instrument.state.attitude.pitch = condition.pitch_degrees;
            instrument.state.attitude.yaw = condition.heading_degrees;
            instrument.attitude = instrument.state.attitude;
            instrument.state.heading = condition.heading_degrees;
            prepareSensorFusionMetadata(instrument, "FLIGHT_TEST_REFERENCE");

            ASSERT_EQ(StatusCode::OK,
                      scenario_fusion->update(sensor_data, &instrument))
                << "Envelope condition at " << condition.airspeed_knots
                << " knots, sample " << sample_index;
            const auto airspeed_accuracy =
                scenario_fusion->getAirspeedAccuracyMetrics();
            ASSERT_EQ(airspeed_accuracy.status,
                      DataFusionManager::AirspeedAccuracyStatus::WITHIN_TOLERANCE);
            ASSERT_TRUE(airspeed_accuracy.absolute_error_knots.has_value());

            const AircraftState fused_state = scenario_fusion->getFusedState();
            const double roll_error = std::abs(std::remainder(
                fused_state.attitude.roll - instrument.state.attitude.roll, 360.0));
            const double pitch_error = std::abs(
                fused_state.attitude.pitch - instrument.state.attitude.pitch);
            const double heading_error = std::abs(std::remainder(
                fused_state.heading - instrument.state.heading, 360.0));
            EXPECT_LE(*airspeed_accuracy.absolute_error_knots, 3.0)
                << "Airspeed sample error at " << condition.airspeed_knots
                << " knots, sample " << sample_index;
            EXPECT_LE(roll_error, 0.5)
                << "Roll sample error at " << condition.airspeed_knots
                << " knots, sample " << sample_index;
            EXPECT_LE(pitch_error, 0.5)
                << "Pitch sample error at " << condition.airspeed_knots
                << " knots, sample " << sample_index;
            EXPECT_LE(heading_error, 1.0)
                << "Heading sample error at " << condition.airspeed_knots
                << " knots, sample " << sample_index;
        }
    }
}

/**
 * @brief Integration test for dynamic parameter adjustment
 * 
 * Verification Requirements:
 * - Dynamic adjustment operates correctly in realistic flight scenarios
 * - Parameter changes improve filter performance during turbulent conditions
 * - Integration with data fusion manager works seamlessly
 * - Performance requirements maintained with dynamic adjustment enabled
 */
TEST_F(EnhancedSensorFusionIntegrationTest, DynamicParameterAdjustmentIntegration) {
    const int NUM_UPDATES = 300;
    const double UPDATE_INTERVAL = 0.025; // 40Hz update rate
    
    // Verify dynamic filter is configured
    ASSERT_NE(dynamic_filter_, nullptr);
    EXPECT_TRUE(dynamic_filter_->getDynamicAdjustmentMetrics().dynamic_adjustment_active);
    
    std::vector<double> timing_measurements;
    std::vector<KalmanFilter::DynamicAdjustmentMetrics> adjustment_history;
    
    // Phase 1: Calm cruise conditions (first 100 updates)
    std::cout << "Phase 1: Calm cruise conditions" << std::endl;
    for (int i = 0; i < 100; ++i) {
        double time_sec = i * UPDATE_INTERVAL;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        // Minimal turbulence
        sensor_data.state.nx += 0.05 * sin(i * 0.1);
        sensor_data.state.ny += 0.03 * cos(i * 0.1);
        sensor_data.state.nz = 1.0 + 0.02 * sin(i * 0.2);
        
        acquireSample(sensor_data);
        auto start_time = std::chrono::steady_clock::now();
        
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        StatusCode result = fusion_manager_->update(sensor_interface_->getSensorData());
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        timing_measurements.push_back(latency);
        
        // Record dynamic adjustment metrics
        adjustment_history.push_back(dynamic_filter_->getDynamicAdjustmentMetrics());
        
    }
    
    auto calm_metrics = dynamic_filter_->getDynamicAdjustmentMetrics();
    double calm_process_scale = calm_metrics.process_noise_scale_factor;
    
    // Phase 2: Moderate turbulence (next 100 updates)
    std::cout << "Phase 2: Moderate turbulence" << std::endl;
    for (int i = 100; i < 200; ++i) {
        double time_sec = i * UPDATE_INTERVAL;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        // Add moderate turbulence
        sensor_data.state.nx += 0.3 * sin(i * 0.3) + 0.2 * cos(i * 0.4);
        sensor_data.state.ny += 0.25 * cos(i * 0.5) + 0.15 * sin(i * 0.6);
        sensor_data.state.nz = 1.0 + 0.3 * sin(i * 0.7);
        
        acquireSample(sensor_data);
        auto start_time = std::chrono::steady_clock::now();
        
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        StatusCode result = fusion_manager_->update(sensor_interface_->getSensorData());
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        timing_measurements.push_back(latency);
        
        adjustment_history.push_back(dynamic_filter_->getDynamicAdjustmentMetrics());
        
    }
    
    auto turbulent_metrics = dynamic_filter_->getDynamicAdjustmentMetrics();
    
    // Phase 3: Approach phase with changing conditions (final 100 updates)
    std::cout << "Phase 3: Approach phase" << std::endl;
    const auto approach_start = sensor_interface_->getSensorData().state;
    constexpr double descent_fpm = 300.0;
    for (int i = 200; i < NUM_UPDATES; ++i) {
        double time_sec = i * UPDATE_INTERVAL;
        SensorData sensor_data = generateRealisticSensorData(time_sec);
        
        const double elapsed_seconds = (i - 199) * UPDATE_INTERVAL;
        sensor_data.state.altitude = approach_start.altitude - descent_fpm * elapsed_seconds / 60.0;
        sensor_data.state.airspeed = approach_start.airspeed - elapsed_seconds;
        sensor_data.state.vertical_speed = -descent_fpm;
        sensor_data.state.velocity_z = descent_fpm * 0.3048 / 60.0;
        
        acquireSample(sensor_data);
        auto start_time = std::chrono::steady_clock::now();
        
        ASSERT_EQ(StatusCode::OK, sensor_interface_->update(sensor_data));
        StatusCode result = fusion_manager_->update(sensor_interface_->getSensorData());
        ASSERT_TRUE(result == StatusCode::OK || result == StatusCode::ERROR_TIMING_VIOLATION);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        timing_measurements.push_back(latency);
        
        adjustment_history.push_back(dynamic_filter_->getDynamicAdjustmentMetrics());
        
    }
    
    auto approach_metrics = dynamic_filter_->getDynamicAdjustmentMetrics();
    
    // Analyze results
    std::cout << "\nDynamic Adjustment Analysis:" << std::endl;
    std::cout << "Calm conditions - Process scale: " << calm_process_scale << std::endl;
    std::cout << "Turbulent conditions - Process scale: " << turbulent_metrics.process_noise_scale_factor << std::endl;
    std::cout << "Approach phase - Measurement scale: " << approach_metrics.measurement_noise_scale_factor << std::endl;
    std::cout << "Total parameter adjustments: " << approach_metrics.parameter_adjustments_count << std::endl;
    
    // Verify dynamic behavior
    EXPECT_GT(turbulent_metrics.process_noise_scale_factor, calm_process_scale);  // Should increase in turbulence
    EXPECT_GT(approach_metrics.parameter_adjustments_count, 0);  // Should have made adjustments
    EXPECT_EQ(approach_metrics.current_flight_phase, FlightPhase::APPROACH);  // Should detect approach
    
    // Verify timing performance with dynamic adjustment
    double max_latency = *std::max_element(timing_measurements.begin(), timing_measurements.end());
    double avg_latency = std::accumulate(timing_measurements.begin(), timing_measurements.end(), 0.0) / timing_measurements.size();
    
    std::cout << "Timing Performance with Dynamic Adjustment:" << std::endl;
    std::cout << "  Max latency: " << max_latency << " ms" << std::endl;
    std::cout << "  Avg latency: " << avg_latency << " ms" << std::endl;
    
    EXPECT_LT(max_latency, 50.0);  // Must maintain timing requirements
    EXPECT_LT(avg_latency, 30.0);  // Should be well under limit even with dynamic adjustment
    
    // Verify cross-validation metrics remain good
    auto cross_val_metrics = fusion_manager_->getCrossValidationMetrics();
    EXPECT_TRUE(cross_val_metrics.filters_consistent);
    EXPECT_GE(cross_val_metrics.num_valid_filters, 2);
    
    // Verify filter performance metrics
    auto perf_metrics = dynamic_filter_->getPerformanceMetrics();
    EXPECT_TRUE(perf_metrics.timing_compliance);
    EXPECT_EQ(perf_metrics.total_updates, NUM_UPDATES);
}

} // namespace test
} // namespace ap
