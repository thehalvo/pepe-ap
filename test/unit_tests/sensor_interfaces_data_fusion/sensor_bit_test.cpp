#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "sensor_interface.h"
#include "bit_scheduler.h"
#include "flight_control_computer.h"
#include "performance_metrics.h"
#include "logger.h"
#include <chrono>
#include <memory>
#include <thread>

using namespace ap;
using namespace testing;

// Mock sensor classes for testing
class MockAirDataSensor : public AirDataSensor {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, read, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getName, (), (const, override));
    MOCK_METHOD(std::chrono::steady_clock::time_point, getLastUpdateTime, (), (const, override));
    MOCK_METHOD(Knots, getAirspeed, (), (const, override));
    MOCK_METHOD(Feet, getAltitude, (), (const, override));
    MOCK_METHOD(Degrees, getAngleOfAttack, (), (const, override));
    MOCK_METHOD(Degrees, getSideslipAngle, (), (const, override));
};

class MockInertialSensor : public InertialSensor {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, read, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getName, (), (const, override));
    MOCK_METHOD(std::chrono::steady_clock::time_point, getLastUpdateTime, (), (const, override));
    MOCK_METHOD(Attitude, getAttitude, (), (const, override));
    MOCK_METHOD(void, getAngularRates, (DegreesPerSecond&, DegreesPerSecond&, DegreesPerSecond&), (const, override));
    MOCK_METHOD(void, getAccelerations, (double&, double&, double&), (const, override));
};

class SensorBITTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize performance metrics manager
        auto& metrics_manager = PerformanceMetricsManager::getInstance();
        metrics_manager.setEnabled(true);
        metrics_manager.initialize();
        
        // Create sensor interface
        sensor_interface_ = std::make_shared<SensorInterface>();
        
        // Create mock sensors
        auto mock_air_data = std::make_unique<MockAirDataSensor>();
        auto mock_inertial = std::make_unique<MockInertialSensor>();
        
        // Set up default mock behavior for valid sensors
        EXPECT_CALL(*mock_air_data, initialize())
            .WillRepeatedly(Return(StatusCode::OK));
        EXPECT_CALL(*mock_air_data, isValid())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_air_data, getName())
            .WillRepeatedly(Return("MockAirDataSensor"));
        EXPECT_CALL(*mock_air_data, getLastUpdateTime())
            .WillRepeatedly(Return(std::chrono::steady_clock::now()));
        EXPECT_CALL(*mock_air_data, getAirspeed())
            .WillRepeatedly(Return(150.0)); // 150 knots
        EXPECT_CALL(*mock_air_data, getAltitude())
            .WillRepeatedly(Return(10000.0)); // 10,000 feet
        EXPECT_CALL(*mock_air_data, getAngleOfAttack())
            .WillRepeatedly(Return(5.0)); // 5 degrees
        EXPECT_CALL(*mock_air_data, getSideslipAngle())
            .WillRepeatedly(Return(0.0)); // 0 degrees
        EXPECT_CALL(*mock_air_data, read())
            .WillRepeatedly(Return(StatusCode::OK));
        
        EXPECT_CALL(*mock_inertial, initialize())
            .WillRepeatedly(Return(StatusCode::OK));
        EXPECT_CALL(*mock_inertial, isValid())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_inertial, getName())
            .WillRepeatedly(Return("MockInertialSensor"));
        EXPECT_CALL(*mock_inertial, getLastUpdateTime())
            .WillRepeatedly(Return(std::chrono::steady_clock::now()));
        EXPECT_CALL(*mock_inertial, getAttitude())
            .WillRepeatedly(Return(Attitude{0.0, 0.0, 90.0})); // Level flight, heading 90°
        EXPECT_CALL(*mock_inertial, getAngularRates(_, _, _))
            .WillRepeatedly(DoAll(SetArgReferee<0>(0.0), SetArgReferee<1>(0.0), SetArgReferee<2>(0.0)));
        EXPECT_CALL(*mock_inertial, getAccelerations(_, _, _))
            .WillRepeatedly(DoAll(SetArgReferee<0>(0.0), SetArgReferee<1>(0.0), SetArgReferee<2>(1.0)));
        EXPECT_CALL(*mock_inertial, read())
            .WillRepeatedly(Return(StatusCode::OK));
        
        // Store raw pointers for test manipulation
        mock_air_data_ptr_ = mock_air_data.get();
        mock_inertial_ptr_ = mock_inertial.get();
        
        // Add sensors to interface
        sensor_interface_->addAirDataSensor(std::move(mock_air_data));
        sensor_interface_->addInertialSensor(std::move(mock_inertial));
        
        // Initialize sensor interface
        ASSERT_EQ(StatusCode::OK, sensor_interface_->initialize());
        
        // Create BIT scheduler
        bit_scheduler_ = std::make_unique<BITScheduler>();
        ASSERT_EQ(StatusCode::OK, bit_scheduler_->initialize());
        ASSERT_EQ(StatusCode::OK, bit_scheduler_->registerSensorInterface(sensor_interface_));
    }
    
    void TearDown() override {
        if (bit_scheduler_) {
            bit_scheduler_->stop();
        }
    }
    
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::unique_ptr<BITScheduler> bit_scheduler_;
    MockAirDataSensor* mock_air_data_ptr_;
    MockInertialSensor* mock_inertial_ptr_;
};

// Test sensor interface built-in tests - normal operation
TEST_F(SensorBITTest, SensorInterfaceBIT_NormalOperation) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test sensor interface built-in tests for normal operation");
    
    // Run built-in tests
    bool result = sensor_interface_->runBuiltInTests();
    
    // Should pass with valid sensors
    EXPECT_TRUE(result);
    
    // Verify sensor counts
    EXPECT_EQ(1, sensor_interface_->getValidAirDataSensorCount());
    EXPECT_EQ(1, sensor_interface_->getValidInertialSensorCount());
}

// Test sensor interface built-in tests - no valid air data sensors
TEST_F(SensorBITTest, SensorInterfaceBIT_NoValidAirDataSensors) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test sensor interface built-in tests with no valid air data sensors");
    
    // Make air data sensor invalid
    EXPECT_CALL(*mock_air_data_ptr_, isValid())
        .WillRepeatedly(Return(false));
    
    // Run built-in tests
    bool result = sensor_interface_->runBuiltInTests();
    
    // Should fail with no valid air data sensors
    EXPECT_FALSE(result);
    
    // Verify sensor counts
    EXPECT_EQ(0, sensor_interface_->getValidAirDataSensorCount());
    EXPECT_EQ(1, sensor_interface_->getValidInertialSensorCount());
}

// Test sensor interface built-in tests - no valid inertial sensors
TEST_F(SensorBITTest, SensorInterfaceBIT_NoValidInertialSensors) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test sensor interface built-in tests with no valid inertial sensors");
    
    // Make inertial sensor invalid
    EXPECT_CALL(*mock_inertial_ptr_, isValid())
        .WillRepeatedly(Return(false));
    
    // Run built-in tests
    bool result = sensor_interface_->runBuiltInTests();
    
    // Should fail with no valid inertial sensors
    EXPECT_FALSE(result);
    
    // Verify sensor counts
    EXPECT_EQ(1, sensor_interface_->getValidAirDataSensorCount());
    EXPECT_EQ(0, sensor_interface_->getValidInertialSensorCount());
}

// Test sensor data validity checks
TEST_F(SensorBITTest, SensorDataValidityCheck_ValidData) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test sensor data validity checks with valid data");
    
    // Update sensor interface to get valid data
    ASSERT_EQ(StatusCode::OK, sensor_interface_->update());
    
    // Get sensor data
    SensorData data = sensor_interface_->getSensorData();
    
    // Verify data validity flags
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_TRUE(data.rates_valid);
    
    // Verify data values are reasonable
    EXPECT_GE(data.state.airspeed, 40.0);
    EXPECT_LE(data.state.airspeed, 500.0);
    EXPECT_GE(data.state.altitude, 0.0);
    EXPECT_LE(data.state.altitude, 50000.0);
    EXPECT_GE(data.state.angle_of_attack, -20.0);
    EXPECT_LE(data.state.angle_of_attack, 30.0);
}

// Test sensor data validity checks with out-of-range data
TEST_F(SensorBITTest, SensorDataValidityCheck_OutOfRangeData) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test sensor data validity checks with out-of-range data");
    
    // Set up sensor to return out-of-range data
    EXPECT_CALL(*mock_air_data_ptr_, getAirspeed())
        .WillRepeatedly(Return(600.0)); // Excessive airspeed
    EXPECT_CALL(*mock_air_data_ptr_, getAltitude())
        .WillRepeatedly(Return(60000.0)); // Excessive altitude
    EXPECT_CALL(*mock_air_data_ptr_, getAngleOfAttack())
        .WillRepeatedly(Return(50.0)); // Excessive AoA
    
    // Update sensor interface
    StatusCode update_result = sensor_interface_->update();
    
    // Should fail due to out-of-range data
    EXPECT_EQ(StatusCode::ERROR_SENSOR_FAILURE, update_result);
}

// Test timing validation for sensor updates
TEST_F(SensorBITTest, SensorTimingValidation_WithinRequirements) {
    AP_REQUIREMENT_TRACE("FCC-3.2", "Test sensor update timing validation within 50ms requirement");
    
    // Measure sensor update time
    auto start_time = std::chrono::steady_clock::now();
    StatusCode result = sensor_interface_->update();
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Should complete successfully
    EXPECT_EQ(StatusCode::OK, result);
    
    // Should meet timing requirement (50ms per Section 3.2)
    EXPECT_LE(duration_ms, 50.0);
}

// Test BIT scheduler functionality
class BITSchedulerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize performance metrics manager
        auto& metrics_manager = PerformanceMetricsManager::getInstance();
        metrics_manager.setEnabled(true);
        metrics_manager.initialize();
        
        // Create BIT scheduler
        scheduler_ = std::make_unique<BITScheduler>();
        ASSERT_EQ(StatusCode::OK, scheduler_->initialize());
        
        // Create mock sensor interface
        sensor_interface_ = std::make_shared<SensorInterface>();
        
        // Create and configure mock sensors (simplified for scheduler testing)
        auto mock_air_data = std::make_unique<MockAirDataSensor>();
        auto mock_inertial = std::make_unique<MockInertialSensor>();
        
        EXPECT_CALL(*mock_air_data, initialize()).WillRepeatedly(Return(StatusCode::OK));
        EXPECT_CALL(*mock_air_data, isValid()).WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_air_data, getName()).WillRepeatedly(Return("MockAirDataSensor"));
        EXPECT_CALL(*mock_air_data, getLastUpdateTime()).WillRepeatedly(Return(std::chrono::steady_clock::now()));
        EXPECT_CALL(*mock_air_data, getAirspeed()).WillRepeatedly(Return(150.0));
        EXPECT_CALL(*mock_air_data, getAltitude()).WillRepeatedly(Return(10000.0));
        EXPECT_CALL(*mock_air_data, getAngleOfAttack()).WillRepeatedly(Return(5.0));
        EXPECT_CALL(*mock_air_data, getSideslipAngle()).WillRepeatedly(Return(0.0));
        EXPECT_CALL(*mock_air_data, read()).WillRepeatedly(Return(StatusCode::OK));
        
        EXPECT_CALL(*mock_inertial, initialize()).WillRepeatedly(Return(StatusCode::OK));
        EXPECT_CALL(*mock_inertial, isValid()).WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_inertial, getName()).WillRepeatedly(Return("MockInertialSensor"));
        EXPECT_CALL(*mock_inertial, getLastUpdateTime()).WillRepeatedly(Return(std::chrono::steady_clock::now()));
        EXPECT_CALL(*mock_inertial, getAttitude()).WillRepeatedly(Return(Attitude{0.0, 0.0, 90.0}));
        EXPECT_CALL(*mock_inertial, getAngularRates(_, _, _))
            .WillRepeatedly(DoAll(SetArgReferee<0>(0.0), SetArgReferee<1>(0.0), SetArgReferee<2>(0.0)));
        EXPECT_CALL(*mock_inertial, getAccelerations(_, _, _))
            .WillRepeatedly(DoAll(SetArgReferee<0>(0.0), SetArgReferee<1>(0.0), SetArgReferee<2>(1.0)));
        EXPECT_CALL(*mock_inertial, read()).WillRepeatedly(Return(StatusCode::OK));
        
        sensor_interface_->addAirDataSensor(std::move(mock_air_data));
        sensor_interface_->addInertialSensor(std::move(mock_inertial));
        ASSERT_EQ(StatusCode::OK, sensor_interface_->initialize());
        
        // Register components with scheduler
        ASSERT_EQ(StatusCode::OK, scheduler_->registerSensorInterface(sensor_interface_));
    }
    
    void TearDown() override {
        if (scheduler_) {
            scheduler_->stop();
        }
    }
    
    std::unique_ptr<BITScheduler> scheduler_;
    std::shared_ptr<SensorInterface> sensor_interface_;
};

// Test power-on self-test execution
TEST_F(BITSchedulerTest, PowerOnSelfTest_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test power-on self-test execution");
    
    // Execute POST
    BITResult result = scheduler_->executePowerOnSelfTest();
    
    // Should pass with valid components
    EXPECT_EQ(BITResult::PASS, result);
    
    // Check BIT status
    EXPECT_TRUE(scheduler_->getBITStatus());
    
    // Check execution history
    auto history = scheduler_->getBITHistory(1);
    ASSERT_EQ(1, history.size());
    EXPECT_EQ(BITScheduler::BITScheduleType::POWER_ON_SELF_TEST, history[0].test_type);
    EXPECT_EQ(BITResult::PASS, history[0].result);
    EXPECT_GT(history[0].execution_duration_ms, 0.0);
}

// Test periodic test execution
TEST_F(BITSchedulerTest, PeriodicTest_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test periodic BIT execution");
    
    // Execute periodic tests
    BITResult result = scheduler_->executePeriodicTests();
    
    // Should pass with valid components
    EXPECT_EQ(BITResult::PASS, result);
    
    // Check execution history
    auto history = scheduler_->getBITHistory(1);
    ASSERT_EQ(1, history.size());
    EXPECT_EQ(BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS, history[0].test_type);
    EXPECT_EQ(BITResult::PASS, history[0].result);
}

// Test maintenance-initiated test execution
TEST_F(BITSchedulerTest, MaintenanceTest_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test maintenance-initiated BIT execution");
    
    // Execute maintenance tests
    BITResult result = scheduler_->executeMaintenanceTests("SensorInterface");
    
    // Should pass with valid components
    EXPECT_EQ(BITResult::PASS, result);
    
    // Check execution history
    auto history = scheduler_->getBITHistory(1);
    ASSERT_EQ(1, history.size());
    EXPECT_EQ(BITScheduler::BITScheduleType::INITIATED_MAINTENANCE, history[0].test_type);
    EXPECT_EQ(BITResult::PASS, history[0].result);
    EXPECT_EQ("SensorInterface", history[0].component_name);
}

// Test fault-triggered test execution
TEST_F(BITSchedulerTest, FaultTriggeredTest_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test fault-triggered BIT execution");
    
    // Execute fault-triggered tests
    BITResult result = scheduler_->executeFaultTriggeredTests("SensorInterface");
    
    // Should pass with valid components
    EXPECT_EQ(BITResult::PASS, result);
    
    // Check execution history
    auto history = scheduler_->getBITHistory(1);
    ASSERT_EQ(1, history.size());
    EXPECT_EQ(BITScheduler::BITScheduleType::FAULT_TRIGGERED, history[0].test_type);
    EXPECT_EQ(BITResult::PASS, history[0].result);
    EXPECT_EQ("SensorInterface", history[0].component_name);
}

// Test BIT scheduler configuration
TEST_F(BITSchedulerTest, SchedulerConfiguration_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test BIT scheduler configuration");
    
    // Configure periodic test interval
    BITScheduler::BITScheduleConfig config(
        BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS,
        std::chrono::milliseconds(15000), // 15 seconds
        true,  // enabled
        2,     // priority
        "Custom periodic test"
    );
    
    EXPECT_EQ(StatusCode::OK, scheduler_->configureBITSchedule(config));
    
    // Test enable/disable functionality
    EXPECT_EQ(StatusCode::OK, scheduler_->enableBITTest(BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS, false));
    EXPECT_EQ(StatusCode::OK, scheduler_->enableBITTest(BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS, true));
}

// Test BIT statistics tracking
TEST_F(BITSchedulerTest, StatisticsTracking_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test BIT statistics tracking");
    
    // Execute multiple tests
    scheduler_->executePowerOnSelfTest();
    scheduler_->executePeriodicTests();
    scheduler_->executeMaintenanceTests();
    
    // Get statistics
    auto stats = scheduler_->getBITStatistics();
    
    // Verify statistics are tracked
    EXPECT_GE(stats[BITScheduler::BITScheduleType::POWER_ON_SELF_TEST].first, 1); // pass count
    EXPECT_GE(stats[BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS].first, 1); // pass count
    EXPECT_GE(stats[BITScheduler::BITScheduleType::INITIATED_MAINTENANCE].first, 1); // pass count
    
    // Get execution history
    auto history = scheduler_->getBITHistory();
    EXPECT_GE(history.size(), 3);
}

// Test BIT scheduler threading
TEST_F(BITSchedulerTest, SchedulerThreading_Success) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test BIT scheduler threading functionality");
    
    // Configure very short periodic interval for testing
    BITScheduler::BITScheduleConfig config(
        BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS,
        std::chrono::milliseconds(2000), // 2 seconds
        true,  // enabled
        1,     // priority
        "Fast periodic test"
    );
    
    EXPECT_EQ(StatusCode::OK, scheduler_->configureBITSchedule(config));
    
    // Start scheduler
    EXPECT_EQ(StatusCode::OK, scheduler_->start());
    
    // Wait for periodic tests to execute
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    
    // Stop scheduler
    EXPECT_EQ(StatusCode::OK, scheduler_->stop());
    
    // Check that periodic tests were executed
    auto history = scheduler_->getBITHistory();
    
    // Should have at least one periodic test execution
    bool found_periodic = false;
    for (const auto& record : history) {
        if (record.test_type == BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS) {
            found_periodic = true;
            break;
        }
    }
    EXPECT_TRUE(found_periodic);
}

// Performance test for BIT execution timing
TEST_F(BITSchedulerTest, BITPerformanceTiming) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test BIT execution timing meets performance requirements");
    
    // Measure POST execution time
    auto start_time = std::chrono::steady_clock::now();
    BITResult result = scheduler_->executePowerOnSelfTest();
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Should complete successfully
    EXPECT_EQ(BITResult::PASS, result);
    
    // Should complete within reasonable time (1 second for comprehensive POST)
    EXPECT_LE(duration_ms, 1000.0);
    
    // Measure periodic test execution time
    start_time = std::chrono::steady_clock::now();
    result = scheduler_->executePeriodicTests();
    end_time = std::chrono::steady_clock::now();
    
    duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Should complete successfully
    EXPECT_EQ(BITResult::PASS, result);
    
    // Should complete within reasonable time (500ms for periodic tests)
    EXPECT_LE(duration_ms, 500.0);
}

// Test comprehensive sensor BIT functionality
TEST_F(SensorBITTest, ComprehensiveSensorBIT) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Test comprehensive sensor BIT functionality");
    
    // Test timing validation
    auto start_time = std::chrono::steady_clock::now();
    
    // Multiple updates to test consistency
    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(StatusCode::OK, sensor_interface_->update());
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto total_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Total time should be reasonable for 5 updates
    EXPECT_LE(total_duration_ms, 300.0); // 300ms for 5 updates + delays
    
    // Verify sensor data consistency
    SensorData data1 = sensor_interface_->getSensorData();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    sensor_interface_->update();
    SensorData data2 = sensor_interface_->getSensorData();
    
    // Data should be consistent (within reasonable bounds for mock sensors)
    EXPECT_NEAR(data1.state.airspeed, data2.state.airspeed, 1.0);
    EXPECT_NEAR(data1.state.altitude, data2.state.altitude, 10.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}