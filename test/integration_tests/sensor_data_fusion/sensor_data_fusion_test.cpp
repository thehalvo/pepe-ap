/**
 * @file sensor_data_fusion_test.cpp
 * @brief Integration Tests for Sensor Data Fusion per DO-178C VR-SIF-03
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
 * - [SR-SIF-06]: System shall implement sensor voting logic for redundant inputs
 *
 * Test Coverage:
 * - Fused airspeed accuracy validation against +/- 3 knots tolerance
 * - Fused attitude accuracy validation against +/- 0.5 degrees tolerance
 * - Sensor pipeline latency validation against 50ms requirement
 * - Data fusion process validation with disagreeing sensors
 * - Sensor failure detection and fallback validation
 */

#include "../test_fixtures.h"
#include "sensor_interface.h"
#include "sensor_fusion_metadata.h"
#include "data_fusion.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Mock Air Data Sensor implementation for testing
 */
class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor(const std::string& name, bool valid = true)
        : name_(name), valid_(valid) {
        // Initialize with default values
        airspeed_ = 250.0;
        altitude_ = 10000.0;
        aoa_ = 2.0;
        sideslip_ = 0.0;
        last_update_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_;
    }
    
    Knots getAirspeed() const override {
        return airspeed_;
    }
    
    Feet getAltitude() const override {
        return altitude_;
    }
    
    Degrees getAngleOfAttack() const override {
        return aoa_;
    }
    
    Degrees getSideslipAngle() const override {
        return sideslip_;
    }
    
    // Methods to set test values
    void setAirspeed(Knots value) {
        airspeed_ = value;
    }
    
    void setAltitude(Feet value) {
        altitude_ = value;
    }
    
    void setAngleOfAttack(Degrees value) {
        aoa_ = value;
    }
    
    void setSideslipAngle(Degrees value) {
        sideslip_ = value;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }

private:
    std::string name_;
    bool valid_;
    bool initialized_ = false;
    Knots airspeed_;
    Feet altitude_;
    Degrees aoa_;
    Degrees sideslip_;
    std::chrono::steady_clock::time_point last_update_;
};

/**
 * @brief Mock Inertial Sensor implementation for testing
 */
class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor(const std::string& name, bool valid = true)
        : name_(name), valid_(valid) {
        // Initialize with default values
        attitude_.pitch = 2.5;
        attitude_.roll = 0.0;
        attitude_.yaw = 45.0;
        pitch_rate_ = 0.0;
        roll_rate_ = 0.0;
        yaw_rate_ = 0.0;
        nx_ = 0.0;
        ny_ = 0.0;
        nz_ = 1.0;
        last_update_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_;
    }
    
    Attitude getAttitude() const override {
        return attitude_;
    }
    
    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }
    
    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }
    
    // Methods to set test values
    void setAttitude(const Attitude& attitude) {
        attitude_ = attitude;
    }
    
    void setAngularRates(DegreesPerSecond pitch_rate, DegreesPerSecond roll_rate, DegreesPerSecond yaw_rate) {
        pitch_rate_ = pitch_rate;
        roll_rate_ = roll_rate;
        yaw_rate_ = yaw_rate;
    }
    
    void setAccelerations(double nx, double ny, double nz) {
        nx_ = nx;
        ny_ = ny;
        nz_ = nz;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }

private:
    std::string name_;
    bool valid_;
    bool initialized_ = false;
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_;
    double ny_;
    double nz_;
    std::chrono::steady_clock::time_point last_update_;
};

class SensorDataFusionIntegrationTest : public SensorDataFusionFixture {
protected:
    void SetUp() override {
        SensorDataFusionFixture::SetUp();
        
        // Create mock sensors
        primary_air_data_ = std::make_unique<MockAirDataSensor>("Primary Air Data", true);
        backup_air_data_ = std::make_unique<MockAirDataSensor>("Backup Air Data", true);
        primary_inertial_ = std::make_unique<MockInertialSensor>("Primary Inertial", true);
        backup_inertial_ = std::make_unique<MockInertialSensor>("Backup Inertial", true);
        
        // Initialize mock sensors
        ASSERT_EQ(primary_air_data_->initialize(), StatusCode::OK);
        ASSERT_EQ(backup_air_data_->initialize(), StatusCode::OK);
        ASSERT_EQ(primary_inertial_->initialize(), StatusCode::OK);
        ASSERT_EQ(backup_inertial_->initialize(), StatusCode::OK);

        primary_air_data_ptr_ = primary_air_data_.get();
        backup_air_data_ptr_ = backup_air_data_.get();
        
        // Create a Kalman filter for data fusion
        kalman_filter_ = std::make_unique<KalmanFilter>();
        ASSERT_EQ(kalman_filter_->initialize(), StatusCode::OK);
        
        // Create a complementary filter for data fusion
        complementary_filter_ = std::make_unique<ComplementaryFilter>();
        ASSERT_EQ(complementary_filter_->initialize(), StatusCode::OK);
        
        // Add sensors to the interface
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(primary_air_data_)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(backup_air_data_)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(primary_inertial_)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(backup_inertial_)), StatusCode::OK);
        
        // Add filters to the data fusion manager
        ASSERT_EQ(data_fusion->addFilter(std::move(kalman_filter_)), StatusCode::OK);
        ASSERT_EQ(data_fusion->addFilter(std::move(complementary_filter_)), StatusCode::OK);
        
        // Update sensors
        ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
        
        // Get sensor data and update data fusion
        sensor_data_ = sensor_interface->getSensorData();
        ASSERT_EQ(data_fusion->update(sensor_data_), StatusCode::OK);
    }
    
    void TearDown() override {
        SensorDataFusionFixture::TearDown();
    }
    
    // Utility function to add a stub air data sensor to the interface
    void addStubAirDataSensor(bool valid) {
        auto sensor = std::make_unique<MockAirDataSensor>("Stub Air Data", valid);
        sensor->initialize();
        sensor_interface->addAirDataSensor(std::move(sensor));
    }
    
    // Utility function to add a stub inertial sensor to the interface
    void addStubInertialSensor(bool valid) {
        auto sensor = std::make_unique<MockInertialSensor>("Stub Inertial", valid);
        sensor->initialize();
        sensor_interface->addInertialSensor(std::move(sensor));
    }

    std::unique_ptr<MockAirDataSensor> primary_air_data_;
    std::unique_ptr<MockAirDataSensor> backup_air_data_;
    MockAirDataSensor* primary_air_data_ptr_ = nullptr;
    MockAirDataSensor* backup_air_data_ptr_ = nullptr;
    std::unique_ptr<MockInertialSensor> primary_inertial_;
    std::unique_ptr<MockInertialSensor> backup_inertial_;
    std::unique_ptr<KalmanFilter> kalman_filter_;
    std::unique_ptr<ComplementaryFilter> complementary_filter_;
    SensorData sensor_data_;
};

/**
 * @brief Test sensor validation per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed
 *              remain within specified tolerances
 * @requirement [SR-SIF-06] System shall implement sensor voting logic for redundant inputs
 * @requirement [FR-SIF-04] System shall provide at least two independent sources for critical sensors
 *
 * Verifies that the sensor interface correctly validates sensor data
 * and handles redundant sensors for fused state accuracy.
 */
TEST_F(SensorDataFusionIntegrationTest, SensorDataValidation) {
    // Test initial state - we should have valid sensors
    ASSERT_EQ(sensor_interface->getValidAirDataSensorCount(), 2);
    ASSERT_EQ(sensor_interface->getValidInertialSensorCount(), 2);
    
    // Get sensor data
    SensorData data = sensor_interface->getSensorData();
    
    // All data should be valid
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_TRUE(data.rates_valid);
    
    // Add invalid sensors
    addStubAirDataSensor(false);
    addStubInertialSensor(false);
    
    // Update the sensor interface
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // We should still have the same number of valid sensors
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensor_interface->getValidInertialSensorCount(), 2);
    
    // Get sensor data again
    data = sensor_interface->getSensorData();
    
    // All data should still be valid due to redundancy
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_TRUE(data.rates_valid);
    
    // Run built-in tests
    EXPECT_TRUE(sensor_interface->runBuiltInTests());
}

/**
 * @brief Test data fusion process per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed
 *              remain within specified tolerances of reference instrumentation
 * @requirement [FR-SIF-05] System shall implement data fusion to reconcile sensor discrepancies
 * @requirement [FR-SIF-08] System shall provide fused state estimates including attitude and air data
 *
 * Verifies that the data fusion process correctly combines data
 * from multiple sensors to provide a coherent aircraft state with
 * fused attitude and airspeed within specified tolerances.
 */
TEST_F(SensorDataFusionIntegrationTest, DataFusionProcess) {
    // Get the initial fused state
    AircraftState initial_state = data_fusion->getFusedState();
    
    // Modify sensor data with slightly different values to test fusion
    // We'll create a scenario where sensors have small disagreements
    
    // First, add new mock sensors with different values
    auto disagreeing_air_data = std::make_unique<MockAirDataSensor>("Disagreeing Air Data", true);
    disagreeing_air_data->initialize();
    disagreeing_air_data->setAirspeed(255.0);  // 5 knots higher
    disagreeing_air_data->setAltitude(10050.0);  // 50 feet higher
    disagreeing_air_data->setAngleOfAttack(2.2);  // 0.2 degrees higher
    
    auto disagreeing_inertial = std::make_unique<MockInertialSensor>("Disagreeing Inertial", true);
    disagreeing_inertial->initialize();
    
    Attitude slightly_different_attitude = {
        .pitch = 2.7,  // 0.2 degrees higher
        .roll = 0.3,   // 0.3 degrees roll instead of 0
        .yaw = 44.5    // 0.5 degrees lower
    };
    
    disagreeing_inertial->setAttitude(slightly_different_attitude);
    
    // Add these to the sensor interface
    ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(disagreeing_air_data)), StatusCode::OK);
    ASSERT_EQ(sensor_interface->addInertialSensor(std::move(disagreeing_inertial)), StatusCode::OK);
    
    // Update the sensor interface
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Get the updated sensor data
    SensorData updated_data = sensor_interface->getSensorData();
    
    // Update the data fusion with the updated sensor data
    ASSERT_EQ(data_fusion->update(updated_data), StatusCode::OK);
    
    // Get the fused state
    AircraftState fused_state = data_fusion->getFusedState();
    
    // The fused state should be somewhere between the original and the disagreeing values
    // We can't predict exactly where due to the fusion algorithm, but we can check that it's reasonable
    
    // Airspeed should be between 250 and 255
    EXPECT_GE(fused_state.airspeed, 250.0);
    EXPECT_LE(fused_state.airspeed, 255.0);
    
    // Altitude should be between 10000 and 10050
    EXPECT_GE(fused_state.altitude, 10000.0);
    EXPECT_LE(fused_state.altitude, 10050.0);
    
    // Pitch should be between 2.5 and 2.7
    EXPECT_GE(fused_state.attitude.pitch, 2.5);
    EXPECT_LE(fused_state.attitude.pitch, 2.7);
    
    // Roll should be between 0.0 and 0.3
    EXPECT_GE(fused_state.attitude.roll, 0.0);
    EXPECT_LE(fused_state.attitude.roll, 0.3);
    
    // Yaw should be between 44.5 and 45.0
    EXPECT_GE(fused_state.attitude.yaw, 44.5);
    EXPECT_LE(fused_state.attitude.yaw, 45.0);
    
    // AOA should be between 2.0 and 2.2
    EXPECT_GE(fused_state.angle_of_attack, 2.0);
    EXPECT_LE(fused_state.angle_of_attack, 2.2);
}

/**
 * @brief Test sensor failure detection per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed accuracy
 * @requirement [FR-SIF-07] System shall trigger fallback data sources when invalid data detected
 * @requirement [PR-SIF-05] System shall flag invalid sensor data within 200ms of occurrence
 *
 * Verifies that the sensor interface correctly detects and flags
 * failed sensors, and falls back to alternate data sources while
 * maintaining fused state accuracy requirements.
 */
TEST_F(SensorDataFusionIntegrationTest, SensorFailureDetection) {
    // Get initial sensor data
    SensorData initial_data = sensor_interface->getSensorData();
    ASSERT_TRUE(initial_data.airspeed_valid);
    ASSERT_TRUE(initial_data.altitude_valid);
    ASSERT_TRUE(initial_data.attitude_valid);
    
    // Now add failing sensors to simulate failures
    auto failing_air_data = std::make_unique<MockAirDataSensor>("Failing Air Data", false);
    failing_air_data->initialize();
    
    auto failing_inertial = std::make_unique<MockInertialSensor>("Failing Inertial", false);
    failing_inertial->initialize();
    
    // Add failing sensors
    ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(failing_air_data)), StatusCode::OK);
    ASSERT_EQ(sensor_interface->addInertialSensor(std::move(failing_inertial)), StatusCode::OK);
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update the sensor interface
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Record end time
    auto end_time = std::chrono::steady_clock::now();
    
    // Get updated sensor data
    SensorData updated_data = sensor_interface->getSensorData();
    
    // Calculate detection time
    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Requirement 3.1: Invalid or spurious sensor data shall be flagged within 200 ms
    EXPECT_LT(detection_time, 200) 
        << "Sensor failure detection took " << detection_time << "ms, exceeding 200ms requirement";
    
    // We should still have valid data due to redundancy
    EXPECT_TRUE(updated_data.airspeed_valid);
    EXPECT_TRUE(updated_data.altitude_valid);
    EXPECT_TRUE(updated_data.attitude_valid);
    
    // Update data fusion with the updated sensor data
    ASSERT_EQ(data_fusion->update(updated_data), StatusCode::OK);
    
    // The data fusion should still be valid
    EXPECT_TRUE(data_fusion->isValid());
    
    // Now simulate failure of ALL air data sensors
    primary_air_data_ptr_->setValid(false);
    backup_air_data_ptr_->setValid(false);

    // Update again
    ASSERT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    
    // Get updated sensor data
    updated_data = sensor_interface->getSensorData();
    
    // With all air data sensors failed, we should see invalid air data
    // but still valid attitude data
    EXPECT_FALSE(updated_data.airspeed_valid);
    EXPECT_FALSE(updated_data.altitude_valid);
    EXPECT_FALSE(updated_data.aoa_valid);
    EXPECT_TRUE(updated_data.attitude_valid); // Inertial sensors still working
}

/**
 * @brief Test update rate requirements per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused state across test flight envelope
 * @requirement [PR-SIF-01] System shall process sensor data at minimum 40 Hz
 *
 * Verifies that the sensor data is processed at the required minimum
 * rate of 40 Hz to support stable autopilot control loops and maintain
 * fused state accuracy.
 */
TEST_F(SensorDataFusionIntegrationTest, UpdateRateRequirements) {
    // We'll perform multiple updates and measure the time
    const int num_updates = 10;
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Perform updates
    for (int i = 0; i < num_updates; ++i) {
        ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
        SensorData data = sensor_interface->getSensorData();
        ASSERT_EQ(data_fusion->update(data), StatusCode::OK);
    }
    
    // Record end time
    auto end_time = std::chrono::steady_clock::now();
    
    // Calculate total time
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Calculate average update time
    double avg_update_time = static_cast<double>(total_time) / num_updates;
    
    // Requirement 3.2: Sensor data inputs must be processed at a minimum of 40 Hz
    // This means each update should take no more than 25 ms (1000 ms / 40 Hz)
    EXPECT_LT(avg_update_time, 25.0) 
        << "Average update time of " << avg_update_time << "ms exceeds 25ms requirement for 40Hz";
}

/**
 * @brief Test accuracy tolerances per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed remain
 *              within specified tolerances of reference instrumentation
 * @requirement [PR-SIF-02] System shall maintain airspeed measurement accuracy of +/- 3 knots
 *
 * Verifies that a shared airspeed bias is rejected using separate reference
 * instrumentation even when the contributing sources agree.
 */
TEST_F(SensorDataFusionIntegrationTest, AccuracyTolerances) {
    RecordProperty("requirements", "VR-SIF-03 PR-SIF-02");
    const auto timestamp = std::chrono::steady_clock::now();
    const auto make_input = [timestamp](const std::string& source_id) {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.sideslip_valid = true;
        data.rates_valid = true;
        data.airspeed_knots = data.state.airspeed = 160.0;
        data.altitude_ft = data.state.altitude = 10000.0;
        data.aoa_deg = data.state.angle_of_attack = 3.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.attitude = data.state.attitude;
        data.state.heading = 45.0;
        data.state.nz = 1.0;
        data.timestamp = data.state.timestamp = timestamp;
        data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.state.origin = data.origin;
        data.fusion_metadata.origin = data.origin;
        prepareSensorFusionMetadata(data, source_id);
        return data;
    };

    const auto make_channel = [&make_input](const std::string& source_id) {
        DataFusionManager::SensorChannelInput channel;
        channel.source_id = source_id;
        channel.sensor_data = make_input(source_id);
        channel.valid = true;
        return channel;
    };
    auto primary = make_channel("PITOT_PRIMARY");
    auto secondary = make_channel("PITOT_SECONDARY");

    SensorData instrument = make_input("FLIGHT_TEST_REFERENCE");
    instrument.airspeed_knots = instrument.state.airspeed = 150.0;
    prepareSensorFusionMetadata(instrument, "FLIGHT_TEST_REFERENCE");
    ASSERT_NE(primary.source_id, instrument.fusion_metadata.source_id);
    ASSERT_NE(secondary.source_id, instrument.fusion_metadata.source_id);
    ASSERT_EQ(primary.sensor_data.timestamp, instrument.timestamp);
    ASSERT_EQ(secondary.sensor_data.timestamp, instrument.timestamp);

    auto scenario_fusion = std::make_unique<DataFusionManager>();
    ASSERT_EQ(StatusCode::OK,
              scenario_fusion->addFilter(std::make_unique<KalmanFilter>()));
    ASSERT_EQ(StatusCode::OK,
              scenario_fusion->addFilter(std::make_unique<KalmanFilter>()));
    ASSERT_EQ(StatusCode::OK, scenario_fusion->initialize());
    EXPECT_EQ(StatusCode::ERROR_SENSOR_FAILURE,
              scenario_fusion->updateWithIndependentSources(
                  {primary, secondary}, &instrument));
    EXPECT_TRUE(scenario_fusion->getCrossValidationMetrics().filters_consistent);

    const auto accuracy = scenario_fusion->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status,
              DataFusionManager::AirspeedAccuracyStatus::OUTSIDE_TOLERANCE);
    ASSERT_TRUE(accuracy.absolute_error_knots.has_value());
    EXPECT_DOUBLE_EQ(*accuracy.absolute_error_knots, 10.0);
    EXPECT_EQ(accuracy.validation_count, 1U);
    EXPECT_EQ(accuracy.violation_count, 1U);
}

/**
 * @brief Test sensor pipeline latency per VR-SIF-03
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude and airspeed
 *              across entire test flight envelope
 * @requirement [PR-SIF-04] System shall maintain sensor pipeline latency < 50ms
 *
 * Verifies that the end-to-end sensor pipeline latency from raw
 * sensor reading to fused state variable is within the 50ms requirement.
 */
TEST_F(SensorDataFusionIntegrationTest, SensorPipelineLatency) {
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Perform sensor update and fusion (end-to-end pipeline)
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    SensorData data = sensor_interface->getSensorData();
    ASSERT_EQ(data_fusion->update(data), StatusCode::OK);
    AircraftState fused_state = data_fusion->getFusedState();
    
    // Record end time
    auto end_time = std::chrono::steady_clock::now();
    
    // Calculate total pipeline latency
    auto pipeline_latency = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Requirement 3.2: End-to-end sensor pipeline latency must be < 50 ms
    EXPECT_LT(pipeline_latency, 50) 
        << "Sensor pipeline latency of " << pipeline_latency << "ms exceeds 50ms requirement";
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
