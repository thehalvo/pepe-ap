#include <gtest/gtest.h>
#include "sensor_interface.h"
#include "sensor_fallback_manager.h"
#include "sensor_validation_manager.h"
#include "sensor_periodic_bit.h"
#include <thread>
#include <chrono>

using namespace ap;

/**
 * @brief Test fixture for enhanced sensor interface testing
 */
class SensorInterfaceEnhancedTest : public ::testing::Test {
protected:
    void SetUp() override {
        sensor_interface = std::make_shared<SensorInterface>();
    }

    void TearDown() override {
        sensor_interface.reset();
    }

    std::shared_ptr<SensorInterface> sensor_interface;
};

/**
 * @brief Test sensor fallback manager initialization
 */
TEST_F(SensorInterfaceEnhancedTest, TestFallbackManagerInitialization) {
    ASSERT_NE(sensor_interface, nullptr);
    
    auto& fallback_manager = sensor_interface->getFallbackManager();
    
    // Initialize should succeed
    EXPECT_EQ(fallback_manager.initialize(), StatusCode::OK);
    
    // Configure fallback for airspeed
    SensorFallbackManager::FallbackConfig config;
    config.sensor_type = "airspeed";
    config.primary_sensor_ids = {"airspeed_1"};
    config.fallback_sensor_ids = {"airspeed_2", "airspeed_3"};
    config.enable_analytical_model = true;
    config.enable_last_known_good = true;
    config.max_frozen_duration_ms = 2000.0;
    config.default_safe_value = 250.0;
    config.default_safe_value_description = "Safe cruise speed";
    
    EXPECT_EQ(fallback_manager.configureFallback(config), StatusCode::OK);
}

/**
 * @brief Test fallback triggering on sensor failure
 */
TEST_F(SensorInterfaceEnhancedTest, TestFallbackTrigger) {
    auto& fallback_manager = sensor_interface->getFallbackManager();
    fallback_manager.initialize();
    
    // Configure fallback
    SensorFallbackManager::FallbackConfig config;
    config.sensor_type = "altitude";
    config.primary_sensor_ids = {"alt_primary"};
    config.fallback_sensor_ids = {"alt_secondary"};
    config.enable_last_known_good = true;
    config.max_frozen_duration_ms = 3000.0;
    config.default_safe_value = 10000.0;
    
    fallback_manager.configureFallback(config);
    
    // Create test sensor data
    SensorData primary_data;
    primary_data.altitude_valid = false;  // Simulate primary failure
    primary_data.state.altitude = 0.0;
    
    SensorData secondary_data;
    secondary_data.altitude_valid = true;
    secondary_data.state.altitude = 5000.0;
    
    std::vector<SensorData> all_data = {primary_data, secondary_data};
    SensorData output_data;
    
    // Process should trigger fallback
    EXPECT_EQ(fallback_manager.processSensorData("altitude", primary_data, all_data, output_data), 
              StatusCode::OK);
    
    // Check fallback is active
    EXPECT_TRUE(fallback_manager.isAnyFallbackActive());
    
    auto status = fallback_manager.getFallbackStatus("altitude");
    EXPECT_NE(status.active_source, SensorFallbackManager::DataSourceType::PRIMARY_SENSOR);
    EXPECT_TRUE(status.is_degraded);
}

/**
 * @brief Test 200ms sensor validation timing
 */
TEST_F(SensorInterfaceEnhancedTest, Test200msSensorValidation) {
    auto& validation_manager = sensor_interface->getValidationManager();
    
    // Initialize with reasonableness bounds
    auto bounds = std::make_shared<SensorReasonablenessBounds>();
    EXPECT_EQ(validation_manager.initialize(bounds), StatusCode::OK);
    
    // Configure validation
    SensorValidationManager::ValidationConfig config;
    config.sensor_type = "airspeed";
    config.enable_range_check = true;
    config.enable_rate_check = true;
    config.consecutive_failures_allowed = 3;
    
    validation_manager.configureValidation(config);
    
    // Create invalid sensor data
    SensorData invalid_data;
    invalid_data.airspeed_valid = true;
    invalid_data.state.airspeed = -50.0;  // Invalid negative airspeed
    
    // Start timing
    auto start_time = std::chrono::steady_clock::now();
    
    // Validate multiple times to trigger fault
    for (int i = 0; i < 4; i++) {
        auto result = validation_manager.validateSensorData("airspeed_1", "airspeed", 
                                                          invalid_data);
        
        if (!result.is_valid && validation_manager.isSensorFlagged("airspeed_1")) {
            auto flag_time = std::chrono::steady_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                flag_time - start_time).count();
            
            // Must be flagged within 200ms
            EXPECT_LE(duration, 200);
            break;
        }
        
        // Small delay between validations
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Check compliance statistics
    auto stats = validation_manager.get200msComplianceStats();
    EXPECT_GT(stats.compliance_percentage, 0.0);
}

/**
 * @brief Test sensor reasonableness checks
 */
TEST_F(SensorInterfaceEnhancedTest, TestSensorReasonablenessChecks) {
    auto& bounds = sensor_interface->getReasonablenessBounds();
    
    // Test airspeed bounds
    SensorData current_data;
    current_data.airspeed_valid = true;
    current_data.state.airspeed = 250.0;  // Valid airspeed
    
    SensorData previous_data = current_data;
    previous_data.state.airspeed = 240.0;
    
    double dt = 1.0;  // 1 second
    
    auto results = bounds.checkAllSensorData(current_data, previous_data, dt);
    
    // Airspeed should be reasonable
    ASSERT_NE(results.find("airspeed"), results.end());
    EXPECT_TRUE(results["airspeed"].overall_reasonable);
    EXPECT_TRUE(results["airspeed"].value_in_bounds);
    EXPECT_TRUE(results["airspeed"].rate_in_bounds);
    
    // Test with unreasonable data
    current_data.state.airspeed = 700.0;  // Too high
    results = bounds.checkAllSensorData(current_data, previous_data, dt);
    
    ASSERT_NE(results.find("airspeed"), results.end());
    EXPECT_FALSE(results["airspeed"].overall_reasonable);
    EXPECT_FALSE(results["airspeed"].value_in_bounds);
}

/**
 * @brief Test periodic built-in tests
 */
TEST_F(SensorInterfaceEnhancedTest, TestPeriodicBIT) {
    ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    
    auto& periodic_bit = sensor_interface->getPeriodicBIT();
    
    // Start periodic testing
    EXPECT_EQ(sensor_interface->startPeriodicBIT(), StatusCode::OK);
    
    // Let some tests run
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // Check performance metrics
    auto metrics = periodic_bit.getPerformanceMetrics();
    EXPECT_GT(metrics.total_tests_executed, 0);
    
    // Run specific test immediately
    auto results = periodic_bit.runTestNow(SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK);
    ASSERT_FALSE(results.empty());
    
    // Stop periodic testing
    sensor_interface->stopPeriodicBIT();
    
    // Check for any active faults
    bool has_faults = periodic_bit.hasActiveFaults();
    if (has_faults) {
        auto faulty_sensors = periodic_bit.getSensorsWithFaults();
        std::cout << "Sensors with faults: " << faulty_sensors.size() << std::endl;
    }
}

/**
 * @brief Test integrated sensor validation pipeline
 */
TEST_F(SensorInterfaceEnhancedTest, TestIntegratedValidationPipeline) {
    // Initialize all components
    ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    
    // Enable all protections
    sensor_interface->enableFallbackManagement(true);
    sensor_interface->enable200msValidation(true);
    ASSERT_EQ(sensor_interface->startPeriodicBIT(), StatusCode::OK);
    
    // Simulate sensor updates
    for (int i = 0; i < 10; i++) {
        EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
        
        auto sensor_data = sensor_interface->getSensorData();
        
        // Check performance metrics
        auto perf_metrics = sensor_interface->getPerformanceMetrics();
        EXPECT_GE(perf_metrics.current_update_rate_hz, 0.0);
        
        // Small delay to simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(25));  // ~40Hz
    }
    
    // Stop periodic testing
    sensor_interface->stopPeriodicBIT();
    
    // Final compliance check
    auto& validation_manager = sensor_interface->getValidationManager();
    auto compliance_stats = validation_manager.get200msComplianceStats();
    
    std::cout << "200ms Compliance: " << compliance_stats.compliance_percentage << "%" << std::endl;
    std::cout << "Max detection time: " << compliance_stats.max_detection_time_ms << " ms" << std::endl;
}

/**
 * @brief Test sensor drift detection
 */
TEST_F(SensorInterfaceEnhancedTest, TestSensorDriftDetection) {
    ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    
    auto& periodic_bit = sensor_interface->getPeriodicBIT();
    
    // Configure drift detection test
    SensorPeriodicBIT::TestSchedule drift_schedule;
    drift_schedule.test_type = SensorPeriodicBIT::PeriodicTestType::DRIFT_DETECTION;
    drift_schedule.interval = std::chrono::milliseconds(100);  // Fast for testing
    drift_schedule.enabled = true;
    drift_schedule.priority = 5;
    drift_schedule.run_in_flight = false;
    drift_schedule.run_on_ground = true;
    
    periodic_bit.configureTestSchedule(drift_schedule);
    
    // Run drift detection test
    auto results = periodic_bit.runTestNow(SensorPeriodicBIT::PeriodicTestType::DRIFT_DETECTION);
    ASSERT_FALSE(results.empty());
    
    // Initially should pass (no drift yet)
    EXPECT_TRUE(results[0].passed);
    
    // Simulate drift by running test multiple times
    // In real scenario, sensor values would change over time
    for (int i = 0; i < 5; i++) {
        results = periodic_bit.runTestNow(SensorPeriodicBIT::PeriodicTestType::DRIFT_DETECTION);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

/**
 * @brief Test cross-sensor validation
 */
TEST_F(SensorInterfaceEnhancedTest, TestCrossSensorValidation) {
    auto& validation_manager = sensor_interface->getValidationManager();
    
    auto bounds = std::make_shared<SensorReasonablenessBounds>();
    validation_manager.initialize(bounds);
    
    // Register cross-check between redundant sensors
    validation_manager.registerCrossCheck("airspeed_primary", 
                                        {"airspeed_secondary", "airspeed_tertiary"}, 
                                        5.0);  // 5 knots tolerance
    
    // Enable cross-checking
    validation_manager.enableCrossChecking("airspeed", true);
    
    // Create sensor data with disagreement
    std::unordered_map<std::string, SensorData> sensor_readings;
    
    SensorData primary;
    primary.airspeed_valid = true;
    primary.state.airspeed = 250.0;
    sensor_readings["airspeed_primary"] = primary;
    
    SensorData secondary;
    secondary.airspeed_valid = true;
    secondary.state.airspeed = 251.0;  // Within tolerance
    sensor_readings["airspeed_secondary"] = secondary;
    
    SensorData tertiary;
    tertiary.airspeed_valid = true;
    tertiary.state.airspeed = 260.0;  // Outside tolerance
    sensor_readings["airspeed_tertiary"] = tertiary;
    
    // Validate batch
    auto results = validation_manager.validateBatch(sensor_readings);
    
    // Check results
    EXPECT_EQ(results.size(), 3);
}

/**
 * @brief Main test runner
 */
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}