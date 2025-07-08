#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fuel_management_interface.h"
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Mock FuelQuantitySensor for testing
 */
class MockFuelQuantitySensor : public FuelQuantitySensor {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, read, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getSensorId, (), (const, override));
    MOCK_METHOD(FuelSensorStatus, getSensorStatus, (), (const, override));
    MOCK_METHOD(std::chrono::steady_clock::time_point, getLastUpdateTime, (), (const, override));
    MOCK_METHOD(StatusCode, runBuiltInTest, (), (override));
    MOCK_METHOD(FuelQuantityData, getFuelQuantityData, (), (const, override));
    MOCK_METHOD(FuelTankType, getTankType, (), (const, override));
    MOCK_METHOD(StatusCode, calibrate, (double known_quantity_lbs), (override));
};

/**
 * @brief Mock FuelFlowSensor for testing
 */
class MockFuelFlowSensor : public FuelFlowSensor {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, read, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getSensorId, (), (const, override));
    MOCK_METHOD(FuelSensorStatus, getSensorStatus, (), (const, override));
    MOCK_METHOD(std::chrono::steady_clock::time_point, getLastUpdateTime, (), (const, override));
    MOCK_METHOD(StatusCode, runBuiltInTest, (), (override));
    MOCK_METHOD(FuelFlowData, getFuelFlowData, (), (const, override));
    MOCK_METHOD(FuelTankType, getTankType, (), (const, override));
    MOCK_METHOD(StatusCode, resetFlowIntegrator, (), (override));
};

/**
 * @brief Test fixture for FuelManagementInterface testing
 */
class FuelManagementInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default configuration
        std::map<std::string, double> config;
        config["low_fuel_threshold"] = 0.15;
        config["critical_fuel_threshold"] = 0.05;
        config["fuel_imbalance_threshold"] = 200.0;
        
        fuel_interface_ = std::make_unique<FuelManagementInterface>(config);
        
        // Create mock sensors
        mock_quantity_sensor_ = std::make_unique<MockFuelQuantitySensor>();
        mock_flow_sensor_ = std::make_unique<MockFuelFlowSensor>();
        
        // Set up default expectations
        setupDefaultSensorExpectations();
    }
    
    void TearDown() override {
        fuel_interface_.reset();
        mock_quantity_sensor_.reset();
        mock_flow_sensor_.reset();
    }
    
    void setupDefaultSensorExpectations() {
        // Default quantity sensor expectations
        ON_CALL(*mock_quantity_sensor_, initialize())
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_quantity_sensor_, isValid())
            .WillByDefault(::testing::Return(true));
        ON_CALL(*mock_quantity_sensor_, getSensorStatus())
            .WillByDefault(::testing::Return(FuelSensorStatus::OPERATIONAL));
        ON_CALL(*mock_quantity_sensor_, getSensorId())
            .WillByDefault(::testing::Return("MOCK_QTY_SENSOR"));
        ON_CALL(*mock_quantity_sensor_, getTankType())
            .WillByDefault(::testing::Return(FuelTankType::MAIN_LEFT));
        ON_CALL(*mock_quantity_sensor_, runBuiltInTest())
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        
        // Default flow sensor expectations
        ON_CALL(*mock_flow_sensor_, initialize())
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_flow_sensor_, isValid())
            .WillByDefault(::testing::Return(true));
        ON_CALL(*mock_flow_sensor_, getSensorStatus())
            .WillByDefault(::testing::Return(FuelSensorStatus::OPERATIONAL));
        ON_CALL(*mock_flow_sensor_, getSensorId())
            .WillByDefault(::testing::Return("MOCK_FLOW_SENSOR"));
        ON_CALL(*mock_flow_sensor_, getTankType())
            .WillByDefault(::testing::Return(FuelTankType::MAIN_LEFT));
        ON_CALL(*mock_flow_sensor_, runBuiltInTest())
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
    }
    
    FuelQuantityData createValidQuantityData() {
        FuelQuantityData data;
        data.fuel_quantity_lbs = 1000.0;
        data.fuel_quantity_gallons = 166.67; // 1000 lbs / 6 lbs/gal
        data.fuel_density_lbs_per_gal = 6.0;
        data.sensor_accuracy_percent = 1.0;
        data.sensor_status = FuelSensorStatus::OPERATIONAL;
        data.data_valid = true;
        data.consecutive_invalid_readings = 0;
        data.last_update_time = std::chrono::steady_clock::now();
        return data;
    }
    
    FuelFlowData createValidFlowData() {
        FuelFlowData data;
        data.fuel_flow_gph = 50.0;
        data.fuel_flow_lbs_per_hour = 300.0;
        data.instantaneous_flow = 50.0;
        data.average_flow_5min = 50.0;
        data.average_flow_15min = 50.0;
        data.sensor_status = FuelSensorStatus::OPERATIONAL;
        data.data_valid = true;
        data.consecutive_invalid_readings = 0;
        data.last_update_time = std::chrono::steady_clock::now();
        return data;
    }
    
    std::unique_ptr<FuelManagementInterface> fuel_interface_;
    std::unique_ptr<MockFuelQuantitySensor> mock_quantity_sensor_;
    std::unique_ptr<MockFuelFlowSensor> mock_flow_sensor_;
};

/**
 * @brief Test FuelManagementInterface initialization
 */
TEST_F(FuelManagementInterfaceTest, InitializationSuccess) {
    // Test successful initialization
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
}

TEST_F(FuelManagementInterfaceTest, InitializationWithSensors) {
    // Add sensors first
    EXPECT_CALL(*mock_quantity_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_flow_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_quantity_sensor_, runBuiltInTest())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_flow_sensor_, runBuiltInTest())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    
    // Move mock sensors to interface (we'll lose direct access but that's ok for this test)
    auto quantity_ptr = std::unique_ptr<FuelQuantitySensor>(mock_quantity_sensor_.release());
    auto flow_ptr = std::unique_ptr<FuelFlowSensor>(mock_flow_sensor_.release());
    
    EXPECT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(quantity_ptr)), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->addFuelFlowSensor(std::move(flow_ptr)), StatusCode::SUCCESS);
    
    // Initialize should succeed
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
}

TEST_F(FuelManagementInterfaceTest, InitializationFailureWithSensorError) {
    // Sensor initialization fails
    EXPECT_CALL(*mock_quantity_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::HARDWARE_ERROR));
    
    auto quantity_ptr = std::unique_ptr<FuelQuantitySensor>(mock_quantity_sensor_.release());
    EXPECT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(quantity_ptr)), StatusCode::SUCCESS);
    
    // Initialize should fail due to sensor error
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::HARDWARE_ERROR);
}

/**
 * @brief Test sensor management
 */
TEST_F(FuelManagementInterfaceTest, AddFuelQuantitySensor) {
    auto sensor = std::make_unique<MockFuelQuantitySensor>();
    EXPECT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(sensor)), StatusCode::SUCCESS);
}

TEST_F(FuelManagementInterfaceTest, AddFuelFlowSensor) {
    auto sensor = std::make_unique<MockFuelFlowSensor>();
    EXPECT_EQ(fuel_interface_->addFuelFlowSensor(std::move(sensor)), StatusCode::SUCCESS);
}

TEST_F(FuelManagementInterfaceTest, AddNullSensor) {
    EXPECT_EQ(fuel_interface_->addFuelQuantitySensor(nullptr), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(fuel_interface_->addFuelFlowSensor(nullptr), StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test fuel data updates
 */
TEST_F(FuelManagementInterfaceTest, UpdateFuelDataWithoutInitialization) {
    // Should fail if not initialized
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SYSTEM_NOT_OPERATIONAL);
}

TEST_F(FuelManagementInterfaceTest, UpdateFuelDataSuccess) {
    // Initialize first
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Add mock sensors with proper expectations
    auto quantity_sensor = std::make_unique<MockFuelQuantitySensor>();
    auto flow_sensor = std::make_unique<MockFuelFlowSensor>();
    
    EXPECT_CALL(*quantity_sensor, read())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    EXPECT_CALL(*quantity_sensor, isValid())
        .WillRepeatedly(::testing::Return(true));
    EXPECT_CALL(*quantity_sensor, getFuelQuantityData())
        .WillOnce(::testing::Return(createValidQuantityData()));
    EXPECT_CALL(*quantity_sensor, getTankType())
        .WillRepeatedly(::testing::Return(FuelTankType::MAIN_LEFT));
    EXPECT_CALL(*quantity_sensor, getSensorId())
        .WillRepeatedly(::testing::Return("TEST_QTY"));
    
    EXPECT_CALL(*flow_sensor, read())
        .WillOnce(::testing::Return(StatusCode::SUCCESS));
    EXPECT_CALL(*flow_sensor, isValid())
        .WillRepeatedly(::testing::Return(true));
    EXPECT_CALL(*flow_sensor, getFuelFlowData())
        .WillOnce(::testing::Return(createValidFlowData()));
    EXPECT_CALL(*flow_sensor, getTankType())
        .WillRepeatedly(::testing::Return(FuelTankType::MAIN_LEFT));
    
    fuel_interface_->addFuelQuantitySensor(std::move(quantity_sensor));
    fuel_interface_->addFuelFlowSensor(std::move(flow_sensor));
    
    // Update should succeed
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    
    // Verify data is available
    FuelSystemData data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(data.data_valid);
    EXPECT_GT(data.total_fuel_quantity_lbs, 0.0);
}

/**
 * @brief Test fuel system mode management
 */
TEST_F(FuelManagementInterfaceTest, SetFuelSystemMode) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Test mode transitions
    EXPECT_EQ(fuel_interface_->setFuelSystemMode(FuelSystemMode::EMERGENCY), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->getFuelSystemMode(), FuelSystemMode::EMERGENCY);
    
    EXPECT_EQ(fuel_interface_->setFuelSystemMode(FuelSystemMode::NORMAL), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->getFuelSystemMode(), FuelSystemMode::NORMAL);
}

TEST_F(FuelManagementInterfaceTest, SetFuelSystemModeWithoutInitialization) {
    // Should fail if not initialized
    EXPECT_EQ(fuel_interface_->setFuelSystemMode(FuelSystemMode::EMERGENCY), 
              StatusCode::SYSTEM_NOT_OPERATIONAL);
}

/**
 * @brief Test configuration management
 */
TEST_F(FuelManagementInterfaceTest, SetAndGetFuelSystemConfig) {
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("low_fuel_threshold", 0.2), StatusCode::SUCCESS);
    EXPECT_DOUBLE_EQ(fuel_interface_->getFuelSystemConfig("low_fuel_threshold"), 0.2);
}

TEST_F(FuelManagementInterfaceTest, SetInvalidFuelSystemConfig) {
    // Invalid threshold value
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("low_fuel_threshold", 0.8), 
              StatusCode::INVALID_PARAMETER);
    
    // Invalid configuration name
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("invalid_config", 0.1), 
              StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test emergency procedures
 */
TEST_F(FuelManagementInterfaceTest, HandleFuelSystemEmergency) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Test different emergency types
    EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency("FUEL_LEAK"), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency("FUEL_CONTAMINATION"), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency("FUEL_PUMP_FAILURE"), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency("CRITICAL_FUEL_LOW"), StatusCode::SUCCESS);
    
    // Test invalid emergency type
    EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency("INVALID_EMERGENCY"), 
              StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test performance metrics
 */
TEST_F(FuelManagementInterfaceTest, GetPerformanceMetrics) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    FuelPerformanceMetrics metrics = fuel_interface_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_TRUE(metrics.accuracy_compliance);
    EXPECT_GE(metrics.total_updates, 0);
}

/**
 * @brief Test compliance reporting
 */
TEST_F(FuelManagementInterfaceTest, GenerateComplianceReport) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    auto report = fuel_interface_->generateComplianceReport();
    
    // Check required report fields
    EXPECT_NE(report.find("system_operational"), report.end());
    EXPECT_NE(report.find("system_initialized"), report.end());
    EXPECT_NE(report.find("timing_compliance"), report.end());
    EXPECT_NE(report.find("accuracy_compliance"), report.end());
    
    // Check pass/fail values
    EXPECT_EQ(report["system_operational"], "PASS");
    EXPECT_EQ(report["system_initialized"], "PASS");
}

/**
 * @brief Test timing constraints (DO-178C requirement)
 */
TEST_F(FuelManagementInterfaceTest, TimingConstraints) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Measure update time
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Should complete within 100ms (MAX_DATA_LATENCY_MS)
    EXPECT_LE(duration.count(), 100);
}

/**
 * @brief Test component enable/disable
 */
TEST_F(FuelManagementInterfaceTest, EnableDisableComponents) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Test enabling/disabling components
    EXPECT_EQ(fuel_interface_->enableFuelSystemComponent("fuel_pump_1", true), StatusCode::SUCCESS);
    EXPECT_TRUE(fuel_interface_->getFuelSystemComponentStatus("fuel_pump_1"));
    
    EXPECT_EQ(fuel_interface_->enableFuelSystemComponent("fuel_pump_1", false), StatusCode::SUCCESS);
    EXPECT_FALSE(fuel_interface_->getFuelSystemComponentStatus("fuel_pump_1"));
}

/**
 * @brief Test data validation
 */
TEST_F(FuelManagementInterfaceTest, ValidateFuelSystemData) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Create valid fuel system data
    FuelSystemData valid_data;
    valid_data.data_valid = true;
    valid_data.total_fuel_quantity_lbs = 1000.0;
    valid_data.total_fuel_quantity_gallons = 166.67;
    valid_data.total_fuel_flow_gph = 50.0;
    valid_data.total_fuel_flow_lbs_per_hour = 300.0;
    valid_data.last_update_time = std::chrono::steady_clock::now();
    
    EXPECT_EQ(fuel_interface_->validateFuelSystemData(valid_data), StatusCode::SUCCESS);
    
    // Test invalid data
    FuelSystemData invalid_data = valid_data;
    invalid_data.data_valid = false;
    EXPECT_EQ(fuel_interface_->validateFuelSystemData(invalid_data), StatusCode::INVALID_DATA);
    
    // Test negative fuel quantity
    invalid_data = valid_data;
    invalid_data.total_fuel_quantity_lbs = -100.0;
    EXPECT_EQ(fuel_interface_->validateFuelSystemData(invalid_data), StatusCode::INVALID_DATA);
}

/**
 * @brief Test shutdown procedure
 */
TEST_F(FuelManagementInterfaceTest, Shutdown) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
    
    EXPECT_EQ(fuel_interface_->shutdown(), StatusCode::SUCCESS);
    EXPECT_FALSE(fuel_interface_->isFuelSystemOperational());
}

/**
 * @brief Test thread safety (basic test)
 */
TEST_F(FuelManagementInterfaceTest, ThreadSafety) {
    EXPECT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    
    // Launch multiple threads accessing the interface
    std::vector<std::thread> threads;
    std::atomic<int> success_count{0};
    
    for (int i = 0; i < 5; ++i) {
        threads.emplace_back([this, &success_count]() {
            for (int j = 0; j < 10; ++j) {
                if (fuel_interface_->updateFuelData() == StatusCode::SUCCESS) {
                    success_count++;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    }
    
    // Wait for all threads to complete
    for (auto& thread : threads) {
        thread.join();
    }
    
    // At least some operations should have succeeded
    EXPECT_GT(success_count.load(), 0);
}

} // namespace test
} // namespace ap