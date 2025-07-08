#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fuel_management_interface.h"
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

// Forward declare factory functions
extern std::unique_ptr<FuelQuantitySensor> createFuelQuantitySensor(FuelTankType tank_type, 
                                                                   const std::string& sensor_id,
                                                                   double max_capacity_lbs);
extern std::unique_ptr<FuelFlowSensor> createFuelFlowSensor(FuelTankType tank_type, 
                                                           const std::string& sensor_id);

/**
 * @brief Test fixture for fuel sensor testing
 */
class FuelSensorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test sensors
        quantity_sensor_ = createFuelQuantitySensor(FuelTankType::MAIN_LEFT, "TEST_QTY_001", 2000.0);
        flow_sensor_ = createFuelFlowSensor(FuelTankType::MAIN_LEFT, "TEST_FLOW_001");
    }
    
    void TearDown() override {
        quantity_sensor_.reset();
        flow_sensor_.reset();
    }
    
    std::unique_ptr<FuelQuantitySensor> quantity_sensor_;
    std::unique_ptr<FuelFlowSensor> flow_sensor_;
};

/**
 * @brief Test FuelQuantitySensor functionality
 */
TEST_F(FuelSensorTest, FuelQuantitySensorInitialization) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(quantity_sensor_->isValid());
    EXPECT_EQ(quantity_sensor_->getSensorStatus(), FuelSensorStatus::OPERATIONAL);
    EXPECT_EQ(quantity_sensor_->getSensorId(), "TEST_QTY_001");
    EXPECT_EQ(quantity_sensor_->getTankType(), FuelTankType::MAIN_LEFT);
}

TEST_F(FuelSensorTest, FuelQuantitySensorRead) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Test reading sensor data
    EXPECT_EQ(quantity_sensor_->read(), StatusCode::SUCCESS);
    
    FuelQuantityData data = quantity_sensor_->getFuelQuantityData();
    EXPECT_TRUE(data.data_valid);
    EXPECT_GE(data.fuel_quantity_lbs, 0.0);
    EXPECT_LE(data.fuel_quantity_lbs, 2000.0); // Max capacity
    EXPECT_GT(data.fuel_quantity_gallons, 0.0);
    EXPECT_NEAR(data.fuel_density_lbs_per_gal, 6.0, 0.1); // Typical Jet A density
    EXPECT_LE(data.sensor_accuracy_percent, 2.0); // Within spec
    EXPECT_EQ(data.consecutive_invalid_readings, 0);
}

TEST_F(FuelSensorTest, FuelQuantitySensorReadWithoutInitialization) {
    // Should fail if not initialized
    EXPECT_EQ(quantity_sensor_->read(), StatusCode::NOT_INITIALIZED);
    EXPECT_FALSE(quantity_sensor_->isValid());
}

TEST_F(FuelSensorTest, FuelQuantitySensorBuiltInTest) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(quantity_sensor_->runBuiltInTest(), StatusCode::SUCCESS);
    EXPECT_EQ(quantity_sensor_->getSensorStatus(), FuelSensorStatus::OPERATIONAL);
}

TEST_F(FuelSensorTest, FuelQuantitySensorCalibration) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Test calibration with valid fuel quantity
    EXPECT_EQ(quantity_sensor_->calibrate(1500.0), StatusCode::SUCCESS);
    
    // Test calibration with invalid fuel quantity
    EXPECT_EQ(quantity_sensor_->calibrate(-100.0), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(quantity_sensor_->calibrate(3000.0), StatusCode::INVALID_PARAMETER); // Exceeds capacity
}

TEST_F(FuelSensorTest, FuelQuantitySensorCalibrationWithoutInitialization) {
    EXPECT_EQ(quantity_sensor_->calibrate(1500.0), StatusCode::NOT_INITIALIZED);
}

/**
 * @brief Test FuelFlowSensor functionality
 */
TEST_F(FuelSensorTest, FuelFlowSensorInitialization) {
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(flow_sensor_->isValid());
    EXPECT_EQ(flow_sensor_->getSensorStatus(), FuelSensorStatus::OPERATIONAL);
    EXPECT_EQ(flow_sensor_->getSensorId(), "TEST_FLOW_001");
    EXPECT_EQ(flow_sensor_->getTankType(), FuelTankType::MAIN_LEFT);
}

TEST_F(FuelSensorTest, FuelFlowSensorRead) {
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Test reading sensor data
    EXPECT_EQ(flow_sensor_->read(), StatusCode::SUCCESS);
    
    FuelFlowData data = flow_sensor_->getFuelFlowData();
    EXPECT_TRUE(data.data_valid);
    EXPECT_GE(data.fuel_flow_gph, 0.0);
    EXPECT_LE(data.fuel_flow_gph, 1000.0); // Reasonable upper limit
    EXPECT_GE(data.fuel_flow_lbs_per_hour, 0.0);
    EXPECT_NEAR(data.fuel_flow_lbs_per_hour, data.fuel_flow_gph * 6.0, 1.0); // Density conversion
    EXPECT_EQ(data.consecutive_invalid_readings, 0);
}

TEST_F(FuelSensorTest, FuelFlowSensorReadWithoutInitialization) {
    // Should fail if not initialized
    EXPECT_EQ(flow_sensor_->read(), StatusCode::NOT_INITIALIZED);
    EXPECT_FALSE(flow_sensor_->isValid());
}

TEST_F(FuelSensorTest, FuelFlowSensorBuiltInTest) {
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->runBuiltInTest(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->getSensorStatus(), FuelSensorStatus::OPERATIONAL);
}

TEST_F(FuelSensorTest, FuelFlowSensorResetIntegrator) {
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->resetFlowIntegrator(), StatusCode::SUCCESS);
}

TEST_F(FuelSensorTest, FuelFlowSensorResetIntegratorWithoutInitialization) {
    EXPECT_EQ(flow_sensor_->resetFlowIntegrator(), StatusCode::NOT_INITIALIZED);
}

/**
 * @brief Test sensor timing requirements (DO-178C)
 */
TEST_F(FuelSensorTest, SensorTimingConstraints) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Test quantity sensor read timing
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(quantity_sensor_->read(), StatusCode::SUCCESS);
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LE(duration.count(), 50); // Should complete within 50ms
    
    // Test flow sensor read timing
    start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(flow_sensor_->read(), StatusCode::SUCCESS);
    end_time = std::chrono::steady_clock::now();
    
    duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LE(duration.count(), 50); // Should complete within 50ms
}

/**
 * @brief Test sensor data consistency
 */
TEST_F(FuelSensorTest, SensorDataConsistency) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Read multiple times and check for consistency
    std::vector<double> quantity_readings;
    std::vector<double> flow_readings;
    
    for (int i = 0; i < 10; ++i) {
        EXPECT_EQ(quantity_sensor_->read(), StatusCode::SUCCESS);
        EXPECT_EQ(flow_sensor_->read(), StatusCode::SUCCESS);
        
        FuelQuantityData qty_data = quantity_sensor_->getFuelQuantityData();
        FuelFlowData flow_data = flow_sensor_->getFuelFlowData();
        
        EXPECT_TRUE(qty_data.data_valid);
        EXPECT_TRUE(flow_data.data_valid);
        
        quantity_readings.push_back(qty_data.fuel_quantity_lbs);
        flow_readings.push_back(flow_data.fuel_flow_gph);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Check that readings are within reasonable range
    auto [min_qty, max_qty] = std::minmax_element(quantity_readings.begin(), quantity_readings.end());
    auto [min_flow, max_flow] = std::minmax_element(flow_readings.begin(), flow_readings.end());
    
    // Quantity should be relatively stable (within 10 lbs due to noise)
    EXPECT_LE(*max_qty - *min_qty, 10.0);
    
    // Flow should be relatively stable (within 5 GPH due to noise)
    EXPECT_LE(*max_flow - *min_flow, 5.0);
}

/**
 * @brief Test sensor accuracy requirements
 */
TEST_F(FuelSensorTest, SensorAccuracyRequirements) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Read sensor data
    EXPECT_EQ(quantity_sensor_->read(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->read(), StatusCode::SUCCESS);
    
    FuelQuantityData qty_data = quantity_sensor_->getFuelQuantityData();
    FuelFlowData flow_data = flow_sensor_->getFuelFlowData();
    
    // Check accuracy requirements per DO-178C
    EXPECT_LE(qty_data.sensor_accuracy_percent, 2.0); // ±2% accuracy for quantity
    EXPECT_TRUE(flow_data.data_valid);
    
    // Check fuel density is within expected range for Jet A
    EXPECT_GE(qty_data.fuel_density_lbs_per_gal, 5.5);
    EXPECT_LE(qty_data.fuel_density_lbs_per_gal, 6.5);
    
    // Check flow rate conversion consistency
    double calculated_lbs_per_hour = flow_data.fuel_flow_gph * qty_data.fuel_density_lbs_per_gal;
    EXPECT_NEAR(flow_data.fuel_flow_lbs_per_hour, calculated_lbs_per_hour, 5.0); // Within 5 lbs/hr
}

/**
 * @brief Test sensor update frequency
 */
TEST_F(FuelSensorTest, SensorUpdateFrequency) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    auto start_time = std::chrono::steady_clock::now();
    int update_count = 0;
    
    // Run for 1 second and count updates
    while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(1)) {
        if (quantity_sensor_->read() == StatusCode::SUCCESS) {
            update_count++;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Should achieve at least 10 Hz update rate (minimum requirement)
    EXPECT_GE(update_count, 10);
}

/**
 * @brief Test multiple tank types
 */
TEST_F(FuelSensorTest, MultipleTankTypes) {
    // Create sensors for different tank types
    auto main_right_qty = createFuelQuantitySensor(FuelTankType::MAIN_RIGHT, "QTY_MAIN_R", 2000.0);
    auto center_qty = createFuelQuantitySensor(FuelTankType::CENTER, "QTY_CENTER", 3000.0);
    auto aux_qty = createFuelQuantitySensor(FuelTankType::AUXILIARY, "QTY_AUX", 1000.0);
    
    EXPECT_EQ(main_right_qty->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(center_qty->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(aux_qty->initialize(), StatusCode::SUCCESS);
    
    // Verify tank types
    EXPECT_EQ(main_right_qty->getTankType(), FuelTankType::MAIN_RIGHT);
    EXPECT_EQ(center_qty->getTankType(), FuelTankType::CENTER);
    EXPECT_EQ(aux_qty->getTankType(), FuelTankType::AUXILIARY);
    
    // Verify sensor IDs
    EXPECT_EQ(main_right_qty->getSensorId(), "QTY_MAIN_R");
    EXPECT_EQ(center_qty->getSensorId(), "QTY_CENTER");
    EXPECT_EQ(aux_qty->getSensorId(), "QTY_AUX");
}

/**
 * @brief Test sensor data validation
 */
TEST_F(FuelSensorTest, SensorDataValidation) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    // Read data and validate
    EXPECT_EQ(quantity_sensor_->read(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->read(), StatusCode::SUCCESS);
    
    FuelQuantityData qty_data = quantity_sensor_->getFuelQuantityData();
    FuelFlowData flow_data = flow_sensor_->getFuelFlowData();
    
    // Validate quantity data
    EXPECT_TRUE(qty_data.data_valid);
    EXPECT_GE(qty_data.fuel_quantity_lbs, 0.0);
    EXPECT_LE(qty_data.fuel_quantity_lbs, 2000.0); // Max capacity
    EXPECT_GT(qty_data.fuel_quantity_gallons, 0.0);
    EXPECT_GE(qty_data.fuel_density_lbs_per_gal, 5.0);
    EXPECT_LE(qty_data.fuel_density_lbs_per_gal, 8.0);
    EXPECT_EQ(qty_data.sensor_status, FuelSensorStatus::OPERATIONAL);
    
    // Validate flow data
    EXPECT_TRUE(flow_data.data_valid);
    EXPECT_GE(flow_data.fuel_flow_gph, 0.0);
    EXPECT_LE(flow_data.fuel_flow_gph, 1000.0);
    EXPECT_GE(flow_data.fuel_flow_lbs_per_hour, 0.0);
    EXPECT_LE(flow_data.fuel_flow_lbs_per_hour, 6000.0);
    EXPECT_EQ(flow_data.sensor_status, FuelSensorStatus::OPERATIONAL);
    
    // Check timestamp validity
    auto now = std::chrono::steady_clock::now();
    auto qty_age = std::chrono::duration_cast<std::chrono::milliseconds>(now - qty_data.last_update_time);
    auto flow_age = std::chrono::duration_cast<std::chrono::milliseconds>(now - flow_data.last_update_time);
    
    EXPECT_LE(qty_age.count(), 1000); // Updated within last second
    EXPECT_LE(flow_age.count(), 1000); // Updated within last second
}

/**
 * @brief Test sensor thread safety
 */
TEST_F(FuelSensorTest, SensorThreadSafety) {
    EXPECT_EQ(quantity_sensor_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(flow_sensor_->initialize(), StatusCode::SUCCESS);
    
    std::atomic<int> success_count{0};
    std::vector<std::thread> threads;
    
    // Launch multiple threads reading sensors
    for (int i = 0; i < 3; ++i) {
        threads.emplace_back([this, &success_count]() {
            for (int j = 0; j < 20; ++j) {
                if (quantity_sensor_->read() == StatusCode::SUCCESS &&
                    flow_sensor_->read() == StatusCode::SUCCESS) {
                    success_count++;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }
    
    // Wait for all threads
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Most operations should succeed
    EXPECT_GT(success_count.load(), 50); // At least 50 out of 60 operations
}

} // namespace test
} // namespace ap