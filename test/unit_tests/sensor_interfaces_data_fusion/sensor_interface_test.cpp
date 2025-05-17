#include "sensor_interface.h"
#include "data_fusion.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <string>

namespace ap {
namespace test {

/**
 * @brief Mock Air Data Sensor for testing
 */
class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor(const std::string& name, bool valid = true)
        : name_(name),
          valid_(valid),
          airspeed_(250.0),
          altitude_(10000.0),
          aoa_(2.0),
          sideslip_(0.0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    StatusCode initialize() override {
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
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
    
    // Test helpers to set sensor values
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setAirspeed(Knots airspeed) {
        airspeed_ = airspeed;
    }
    
    void setAltitude(Feet altitude) {
        altitude_ = altitude;
    }
    
    void setAngleOfAttack(Degrees aoa) {
        aoa_ = aoa;
    }
    
    void setSideslipAngle(Degrees sideslip) {
        sideslip_ = sideslip;
    }
    
private:
    std::string name_;
    bool valid_;
    Knots airspeed_;
    Feet altitude_;
    Degrees aoa_;
    Degrees sideslip_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Mock Inertial Sensor for testing
 */
class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor(const std::string& name, bool valid = true)
        : name_(name),
          valid_(valid),
          attitude_({2.5, 0.0, 45.0}),
          pitch_rate_(0.0),
          roll_rate_(0.0),
          yaw_rate_(0.0),
          nx_(0.0),
          ny_(0.0),
          nz_(1.0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    StatusCode initialize() override {
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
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
    
    // Test helpers to set sensor values
    void setValid(bool valid) {
        valid_ = valid;
    }
    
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
    
private:
    std::string name_;
    bool valid_;
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_;
    double ny_;
    double nz_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Mock Data Fusion Filter for testing
 */
class MockDataFusionFilter : public DataFusionFilter {
public:
    MockDataFusionFilter(bool valid = true)
        : valid_(valid),
          initialized_(false) {
        // Initialize filtered state with some values
        filtered_state_.airspeed = 250.0;
        filtered_state_.altitude = 10000.0;
        filtered_state_.attitude.pitch = 2.5;
        filtered_state_.attitude.roll = 0.0;
        filtered_state_.attitude.yaw = 45.0;
        filtered_state_.angle_of_attack = 2.0;
        filtered_state_.pitch_rate = 0.0;
        filtered_state_.roll_rate = 0.0;
        filtered_state_.yaw_rate = 0.0;
        filtered_state_.nx = 0.0;
        filtered_state_.ny = 0.0;
        filtered_state_.nz = 1.0;
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    void reset() override {
        // Reset to default values
        filtered_state_ = AircraftState();
    }
    
    StatusCode update(const SensorData& sensor_data) override {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // In a real filter, this would apply filtering logic
        // For the mock, we'll just copy the state
        if (sensor_data.attitude_valid && sensor_data.airspeed_valid && sensor_data.altitude_valid) {
            filtered_state_ = sensor_data.state;
            return StatusCode::OK;
        }
        
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    AircraftState getFilteredState() const override {
        return filtered_state_;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    // Test helpers
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setFilteredState(const AircraftState& state) {
        filtered_state_ = state;
    }
    
private:
    bool valid_;
    bool initialized_;
    AircraftState filtered_state_;
};

/**
 * Test fixture for SensorInterface tests
 */
class SensorInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create sensor interface
        sensor_interface = std::make_unique<SensorInterface>();
        ASSERT_TRUE(sensor_interface != nullptr);
        
        // Add two mock air data sensors
        auto air_data_sensor1 = std::make_unique<MockAirDataSensor>("Air Data 1", true);
        auto air_data_sensor2 = std::make_unique<MockAirDataSensor>("Air Data 2", true);
        
        // Store raw pointers for test access
        air_data_sensor1_ptr = air_data_sensor1.get();
        air_data_sensor2_ptr = air_data_sensor2.get();
        
        // Add sensors to interface
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(air_data_sensor1)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(air_data_sensor2)), StatusCode::OK);
        
        // Add two mock inertial sensors
        auto inertial_sensor1 = std::make_unique<MockInertialSensor>("Inertial 1", true);
        auto inertial_sensor2 = std::make_unique<MockInertialSensor>("Inertial 2", true);
        
        // Store raw pointers for test access
        inertial_sensor1_ptr = inertial_sensor1.get();
        inertial_sensor2_ptr = inertial_sensor2.get();
        
        // Add sensors to interface
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(inertial_sensor1)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(inertial_sensor2)), StatusCode::OK);
        
        // Initialize sensor interface
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        sensor_interface.reset();
    }
    
    std::unique_ptr<SensorInterface> sensor_interface;
    
    // Raw pointers for test access (not owned)
    MockAirDataSensor* air_data_sensor1_ptr;
    MockAirDataSensor* air_data_sensor2_ptr;
    MockInertialSensor* inertial_sensor1_ptr;
    MockInertialSensor* inertial_sensor2_ptr;
};

/**
 * Test fixture for DataFusionManager tests
 */
class DataFusionManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create data fusion manager
        data_fusion_manager = std::make_unique<DataFusionManager>();
        ASSERT_TRUE(data_fusion_manager != nullptr);
        
        // Add two mock filters
        auto filter1 = std::make_unique<MockDataFusionFilter>(true);
        auto filter2 = std::make_unique<MockDataFusionFilter>(true);
        
        // Store raw pointers for test access
        filter1_ptr = filter1.get();
        filter2_ptr = filter2.get();
        
        // Add filters to manager
        ASSERT_EQ(data_fusion_manager->addFilter(std::move(filter1)), StatusCode::OK);
        ASSERT_EQ(data_fusion_manager->addFilter(std::move(filter2)), StatusCode::OK);
        
        // Initialize data fusion manager
        ASSERT_EQ(data_fusion_manager->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        data_fusion_manager.reset();
    }
    
    // Helper to create valid sensor data
    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.angle_of_attack = 2.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        
        return data;
    }
    
    std::unique_ptr<DataFusionManager> data_fusion_manager;
    
    // Raw pointers for test access (not owned)
    MockDataFusionFilter* filter1_ptr;
    MockDataFusionFilter* filter2_ptr;
};

// Test sensor interface initialization
TEST_F(SensorInterfaceTest, Initialization) {
    // All sensors should be valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensor_interface->getValidInertialSensorCount(), 2);
    
    // Built-in tests should pass
    EXPECT_TRUE(sensor_interface->runBuiltInTests());
}

// Test sensor interface update with all sensors valid
TEST_F(SensorInterfaceTest, UpdateWithValidSensors) {
    // Update sensor interface
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Get sensor data
    SensorData data = sensor_interface->getSensorData();
    
    // All validity flags should be set
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_TRUE(data.rates_valid);
    
    // Values should be averages of the two sensors
    EXPECT_DOUBLE_EQ(data.state.airspeed, 250.0);
    EXPECT_DOUBLE_EQ(data.state.altitude, 10000.0);
    EXPECT_DOUBLE_EQ(data.state.attitude.pitch, 2.5);
    EXPECT_DOUBLE_EQ(data.state.attitude.roll, 0.0);
    EXPECT_DOUBLE_EQ(data.state.attitude.yaw, 45.0);
    EXPECT_DOUBLE_EQ(data.state.angle_of_attack, 2.0);
}

// Test sensor interface with one failed air data sensor
TEST_F(SensorInterfaceTest, UpdateWithOneFailedAirDataSensor) {
    // Make one air data sensor invalid
    air_data_sensor1_ptr->setValid(false);
    
    // Update should still succeed with one valid sensor
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Check that only one air data sensor is valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 1);
    
    // Get sensor data
    SensorData data = sensor_interface->getSensorData();
    
    // Air data should still be valid from the other sensor
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    
    // Value should come from the second sensor
    EXPECT_DOUBLE_EQ(data.state.airspeed, 250.0);
    EXPECT_DOUBLE_EQ(data.state.altitude, 10000.0);
    EXPECT_DOUBLE_EQ(data.state.angle_of_attack, 2.0);
}

// Test sensor interface with all failed sensors of one type
TEST_F(SensorInterfaceTest, UpdateWithAllFailedSensorsOfOneType) {
    // Make both air data sensors invalid
    air_data_sensor1_ptr->setValid(false);
    air_data_sensor2_ptr->setValid(false);
    
    // Update should fail with no valid air data sensors
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    
    // Check that no air data sensors are valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 0);
    
    // Built-in tests should fail
    EXPECT_FALSE(sensor_interface->runBuiltInTests());
}

// Test sensor interface validation logic
TEST_F(SensorInterfaceTest, SensorDataValidation) {
    // Set unreasonable values in one sensor
    air_data_sensor1_ptr->setAirspeed(600.0);  // Out of range (40-500 knots)
    
    // Update should fail due to validation
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    
    // Reset to valid value
    air_data_sensor1_ptr->setAirspeed(250.0);
    
    // Try another invalid value
    air_data_sensor1_ptr->setAngleOfAttack(35.0);  // Out of range (-20 to +30 degrees)
    
    // Update should fail due to validation
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
}

// Test update speed requirement (40 Hz minimum)
TEST_F(SensorInterfaceTest, UpdateSpeedRequirement) {
    // According to requirements, sensor data must be processed at 40 Hz minimum
    // This means each update should take less than 25 ms
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Perform the update
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // Update should complete in less than 25 ms
    EXPECT_LT(duration, 25) << "Sensor update took " << duration << " ms, exceeding the 25 ms limit";
}

// Test data fusion manager initialization
TEST_F(DataFusionManagerTest, Initialization) {
    // Both filters should be valid
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 2);
    
    // Manager should be valid
    EXPECT_TRUE(data_fusion_manager->isValid());
}

// Test data fusion update with valid sensor data
TEST_F(DataFusionManagerTest, UpdateWithValidData) {
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update data fusion
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Get fused state
    AircraftState fused_state = data_fusion_manager->getFusedState();
    
    // Values should match input (since mock filter just copies state)
    EXPECT_DOUBLE_EQ(fused_state.airspeed, data.state.airspeed);
    EXPECT_DOUBLE_EQ(fused_state.altitude, data.state.altitude);
    EXPECT_DOUBLE_EQ(fused_state.attitude.pitch, data.state.attitude.pitch);
    EXPECT_DOUBLE_EQ(fused_state.attitude.roll, data.state.attitude.roll);
    EXPECT_DOUBLE_EQ(fused_state.attitude.yaw, data.state.attitude.yaw);
    EXPECT_DOUBLE_EQ(fused_state.angle_of_attack, data.state.angle_of_attack);
}

// Test data fusion with one failed filter
TEST_F(DataFusionManagerTest, UpdateWithOneFailedFilter) {
    // Make one filter invalid
    filter1_ptr->setValid(false);
    
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update should still succeed with one valid filter
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Check filter count
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 1);
    
    // Manager should still be valid
    EXPECT_TRUE(data_fusion_manager->isValid());
}

// Test data fusion with all failed filters
TEST_F(DataFusionManagerTest, UpdateWithAllFailedFilters) {
    // Make both filters invalid
    filter1_ptr->setValid(false);
    filter2_ptr->setValid(false);
    
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update should fail with no valid filters
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_GENERAL);
    
    // Check filter count
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 0);
    
    // Manager should not be valid
    EXPECT_FALSE(data_fusion_manager->isValid());
}

// Test data fusion timing requirements
TEST_F(DataFusionManagerTest, TimingRequirements) {
    // According to requirements, end-to-end latency should be < 50 ms
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update data fusion
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Get fused state
    AircraftState fused_state = data_fusion_manager->getFusedState();
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // End-to-end processing should be under 50 ms
    EXPECT_LT(duration, 50) << "Data fusion latency was " << duration << " ms, exceeding the 50 ms limit";
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}