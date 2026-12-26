#include "sensor_interface.h"
#include "data_fusion.h"
#include "time_synchronization.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Mock air data sensor for testing time synchronization
 */
class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor(const std::string& name, double update_rate_hz) 
        : name_(name), update_rate_hz_(update_rate_hz), valid_(true) {
        // Initialize with realistic values
        airspeed_ = 150.0;
        altitude_ = 10000.0;
        angle_of_attack_ = 4.0;
        sideslip_angle_ = 0.5;
        last_update_time_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
        
        // Simulate asynchronous sensor updates with some timing variation
        auto now = std::chrono::steady_clock::now();
        auto expected_interval = std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate_hz_));
        auto actual_interval = now - last_update_time_;
        
        // Only update if enough time has passed (simulate real sensor timing)
        if (actual_interval >= expected_interval * 0.8) {  // Allow 20% timing variation
            // Keep each independent probe near the same flight condition as it samples.
            const double phase = 0.05 * ++sample_count_;
            airspeed_ = 150.0 + std::sin(phase);
            altitude_ = 10000.0 + 10.0 * std::sin(0.5 * phase);
            angle_of_attack_ = 4.0 + 0.1 * std::sin(phase);

            last_update_time_ = now;
        }
        
        return StatusCode::OK;
    }
    
    bool isValid() const override { return valid_ && initialized_; }
    std::string getName() const override { return name_; }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override { return last_update_time_; }
    
    Knots getAirspeed() const override { return airspeed_; }
    Feet getAltitude() const override { return altitude_; }
    Degrees getAngleOfAttack() const override { return angle_of_attack_; }
    Degrees getSideslipAngle() const override { return sideslip_angle_; }

private:
    std::string name_;
    double update_rate_hz_;
    bool valid_;
    bool initialized_ = false;
    unsigned sample_count_{0};
    Knots airspeed_;
    Feet altitude_;
    Degrees angle_of_attack_;
    Degrees sideslip_angle_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Mock inertial sensor for testing time synchronization
 */
class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor(const std::string& name, double update_rate_hz) 
        : name_(name), update_rate_hz_(update_rate_hz), valid_(true) {
        // Initialize with realistic values
        attitude_ = {5.0, 2.0, 270.0};  // pitch, roll, yaw
        pitch_rate_ = 0.1;
        roll_rate_ = 0.05;
        yaw_rate_ = 0.02;
        nx_ = 0.1;
        ny_ = 0.05;
        nz_ = 1.0;
        last_update_time_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
        
        // Simulate asynchronous sensor updates with timing variation
        auto now = std::chrono::steady_clock::now();
        auto expected_interval = std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate_hz_));
        auto actual_interval = now - last_update_time_;
        
        if (actual_interval >= expected_interval * 0.8) {
            const double phase = 0.05 * ++sample_count_;
            attitude_.pitch = 5.0 + 0.1 * std::sin(phase);
            attitude_.roll = 2.0 + 0.1 * std::sin(0.5 * phase);
            attitude_.yaw = 270.0 + 0.1 * std::sin(0.2 * phase);
            pitch_rate_ = 0.1 + 0.01 * std::cos(phase);
            roll_rate_ = 0.05 + 0.01 * std::cos(0.5 * phase);
            yaw_rate_ = 0.02 + 0.01 * std::cos(0.2 * phase);

            last_update_time_ = now;
        }
        
        return StatusCode::OK;
    }
    
    bool isValid() const override { return valid_ && initialized_; }
    std::string getName() const override { return name_; }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override { return last_update_time_; }
    
    Attitude getAttitude() const override { return attitude_; }
    
    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, 
                        DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }
    
    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }

private:
    std::string name_;
    double update_rate_hz_;
    bool valid_;
    bool initialized_ = false;
    unsigned sample_count_{0};
    Attitude attitude_;
    DegreesPerSecond pitch_rate_, roll_rate_, yaw_rate_;
    double nx_, ny_, nz_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class TimeSyncIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create sensor interface
        sensor_interface_ = std::make_unique<SensorInterface>();
        
        // Create data fusion manager
        data_fusion_manager_ = std::make_unique<DataFusionManager>();
        
        // Create mock sensors with different update rates to simulate asynchronous operation
        auto air_data_1 = std::make_unique<MockAirDataSensor>("air_data_primary", 40.0);    // 40Hz
        auto air_data_2 = std::make_unique<MockAirDataSensor>("air_data_secondary", 35.0);  // 35Hz
        auto inertial_1 = std::make_unique<MockInertialSensor>("inertial_primary", 50.0);   // 50Hz
        auto inertial_2 = std::make_unique<MockInertialSensor>("inertial_secondary", 45.0); // 45Hz
        
        // Add sensors to interface
        ASSERT_EQ(StatusCode::OK, sensor_interface_->addAirDataSensor(std::move(air_data_1)));
        ASSERT_EQ(StatusCode::OK, sensor_interface_->addAirDataSensor(std::move(air_data_2)));
        ASSERT_EQ(StatusCode::OK, sensor_interface_->addInertialSensor(std::move(inertial_1)));
        ASSERT_EQ(StatusCode::OK, sensor_interface_->addInertialSensor(std::move(inertial_2)));
        
        // Initialize sensor interface
        ASSERT_EQ(StatusCode::OK, sensor_interface_->initialize());
        
        // Initialize data fusion manager
        ASSERT_EQ(StatusCode::OK, data_fusion_manager_->initialize());
        
        // Enable time synchronization
        ASSERT_EQ(StatusCode::OK, sensor_interface_->enableTimeSynchronization(true));
    }

    void TearDown() override {
        sensor_interface_.reset();
        data_fusion_manager_.reset();
    }

    std::unique_ptr<SensorInterface> sensor_interface_;
    std::unique_ptr<DataFusionManager> data_fusion_manager_;
};

// Test basic time synchronization integration
TEST_F(TimeSyncIntegrationTest, BasicTimeSynchronizationIntegration) {
    // Simulate sensor updates for a period of time
    const int simulation_duration_ms = 1000;  // 1 second
    const int update_interval_ms = 25;         // 40Hz main loop
    
    auto start_time = std::chrono::steady_clock::now();
    int successful_syncs = 0;
    int total_updates = 0;
    
    while (std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - start_time).count() < simulation_duration_ms) {
        
        // Update sensors (simulates asynchronous sensor reads)
        EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
        
        // Get synchronized sensor data
        SynchronizedSensorData sync_data = sensor_interface_->getSynchronizedSensorData();
        
        if (sync_data.sync_quality_acceptable) {
            successful_syncs++;
            
            // Verify synchronization quality
            EXPECT_LE(sync_data.max_time_offset_ms, 25.0);  // Within sync window
            EXPECT_FALSE(sync_data.contributing_sensors.empty());
            
            // Test integration with data fusion
            StatusCode fusion_result = data_fusion_manager_->updateWithSynchronizedData(sync_data);
            EXPECT_EQ(StatusCode::OK, fusion_result);
            
            // Verify fused state is reasonable
            AircraftState fused_state = data_fusion_manager_->getFusedState();
            EXPECT_GT(fused_state.airspeed, 100.0);  // Reasonable airspeed
            EXPECT_LT(fused_state.airspeed, 200.0);
            EXPECT_GT(fused_state.altitude, 9000.0);  // Reasonable altitude
            EXPECT_LT(fused_state.altitude, 11000.0);
        }
        
        total_updates++;
        
        // Sleep to simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(update_interval_ms));
    }
    
    // Verify synchronization performance
    EXPECT_GT(successful_syncs, total_updates * 0.8);  // At least 80% success rate
    
    // Check performance metrics
    auto metrics = sensor_interface_->getTimeSyncMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_LT(metrics.avg_sync_latency_ms, 50.0);  // Must meet latency requirement
    EXPECT_GT(metrics.sync_success_rate, 0.8);     // At least 80% success rate
}

// Test timing requirements compliance under load
TEST_F(TimeSyncIntegrationTest, TimingRequirementsUnderLoad) {
    const int rapid_updates = 100;
    std::vector<double> sync_latencies;
    std::vector<double> fusion_latencies;
    
    for (int i = 0; i < rapid_updates; ++i) {
        // Measure sensor update latency
        auto sensor_start = std::chrono::steady_clock::now();
        EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
        auto sensor_end = std::chrono::steady_clock::now();
        
        // Measure synchronization latency
        auto sync_start = std::chrono::steady_clock::now();
        SynchronizedSensorData sync_data = sensor_interface_->getSynchronizedSensorData();
        auto sync_end = std::chrono::steady_clock::now();
        
        double sync_latency = std::chrono::duration<double, std::milli>(sync_end - sync_start).count();
        sync_latencies.push_back(sync_latency);
        
        if (sync_data.sync_quality_acceptable) {
            // Measure data fusion latency
            auto fusion_start = std::chrono::steady_clock::now();
            StatusCode result = data_fusion_manager_->updateWithSynchronizedData(sync_data);
            auto fusion_end = std::chrono::steady_clock::now();
            
            EXPECT_EQ(StatusCode::OK, result);
            
            double fusion_latency = std::chrono::duration<double, std::milli>(fusion_end - fusion_start).count();
            fusion_latencies.push_back(fusion_latency);
        }
        
        // Small delay to prevent overwhelming the system
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    
    // Verify all latencies meet requirements
    for (double latency : sync_latencies) {
        EXPECT_LT(latency, 50.0) << "Synchronization latency exceeded 50ms: " << latency << "ms";
    }
    
    for (double latency : fusion_latencies) {
        EXPECT_LT(latency, 50.0) << "Data fusion latency exceeded 50ms: " << latency << "ms";
    }
    
    // Calculate and verify average latencies
    double avg_sync_latency = std::accumulate(sync_latencies.begin(), sync_latencies.end(), 0.0) / sync_latencies.size();
    double avg_fusion_latency = std::accumulate(fusion_latencies.begin(), fusion_latencies.end(), 0.0) / fusion_latencies.size();
    
    EXPECT_LT(avg_sync_latency, 25.0) << "Average synchronization latency too high: " << avg_sync_latency << "ms";
    EXPECT_LT(avg_fusion_latency, 25.0) << "Average data fusion latency too high: " << avg_fusion_latency << "ms";
}

// Test system behavior with sensor failures and recovery
TEST_F(TimeSyncIntegrationTest, SensorFailureAndRecovery) {
    // Initially all sensors should be working
    EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
    SynchronizedSensorData initial_sync = sensor_interface_->getSynchronizedSensorData();
    EXPECT_TRUE(initial_sync.sync_quality_acceptable);
    EXPECT_EQ(4, initial_sync.contributing_sensors.size());  // All 4 sensors
    
    // Simulate sensor failure by disabling time synchronization temporarily
    EXPECT_EQ(StatusCode::OK, sensor_interface_->enableTimeSynchronization(false));
    
    // System should still function but without time synchronization
    EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
    SensorData non_sync_data = sensor_interface_->getSensorData();
    EXPECT_TRUE(non_sync_data.airspeed_valid || non_sync_data.altitude_valid);
    
    // Re-enable time synchronization (simulating sensor recovery)
    EXPECT_EQ(StatusCode::OK, sensor_interface_->enableTimeSynchronization(true));
    
    // Allow some time for synchronization to re-establish
    for (int i = 0; i < 10; ++i) {
        EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    
    // Verify synchronization has recovered
    SynchronizedSensorData recovered_sync = sensor_interface_->getSynchronizedSensorData();
    EXPECT_TRUE(recovered_sync.sync_quality_acceptable);
    EXPECT_FALSE(recovered_sync.contributing_sensors.empty());
}

// Test cross-validation with time-synchronized data
TEST_F(TimeSyncIntegrationTest, CrossValidationWithTimeSynchronization) {
    // Create a complementary filter for cross-validation
    auto complementary_filter = std::make_unique<ComplementaryFilter>();
    ASSERT_EQ(StatusCode::OK, data_fusion_manager_->addFilter(std::move(complementary_filter)));
    
    // Create a Kalman filter for cross-validation
    auto kalman_filter = std::make_unique<KalmanFilter>();
    ASSERT_EQ(StatusCode::OK, data_fusion_manager_->addFilter(std::move(kalman_filter)));
    
    // Run synchronized updates and check cross-validation
    for (int i = 0; i < 20; ++i) {
        EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
        
        SynchronizedSensorData sync_data = sensor_interface_->getSynchronizedSensorData();
        if (sync_data.sync_quality_acceptable) {
            EXPECT_EQ(StatusCode::OK, data_fusion_manager_->updateWithSynchronizedData(sync_data));
            
            // Check cross-validation metrics
            auto cross_val_metrics = data_fusion_manager_->getCrossValidationMetrics();
            EXPECT_GT(cross_val_metrics.num_valid_filters, 0);
            
            // If we have multiple filters, check consistency
            if (cross_val_metrics.num_valid_filters > 1) {
                EXPECT_LT(cross_val_metrics.max_attitude_disagreement, 10.0);  // Reasonable attitude agreement
                EXPECT_LT(cross_val_metrics.max_position_disagreement, 100.0); // Reasonable position agreement
            }
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
}

} // namespace test
} // namespace ap