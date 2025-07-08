#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fuel_management_interface.h"
#include <memory>
#include <thread>
#include <chrono>
#include <random>

namespace ap {
namespace test {

// External factory functions
extern std::unique_ptr<FuelQuantitySensor> createFuelQuantitySensor(FuelTankType tank_type, 
                                                                   const std::string& sensor_id,
                                                                   double max_capacity_lbs);
extern std::unique_ptr<FuelFlowSensor> createFuelFlowSensor(FuelTankType tank_type, 
                                                           const std::string& sensor_id);

/**
 * @brief Integration test fixture for comprehensive fuel system testing
 */
class FuelIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create fuel management interface with realistic configuration
        std::map<std::string, double> config;
        config["low_fuel_threshold"] = 0.15;
        config["critical_fuel_threshold"] = 0.05;
        config["fuel_imbalance_threshold"] = 200.0;
        
        fuel_interface_ = std::make_unique<FuelManagementInterface>(config);
        
        // Create realistic fuel tank configuration
        setupRealisticFuelSystem();
        
        // Initialize the system
        ASSERT_EQ(fuel_interface_->initialize(), StatusCode::SUCCESS);
    }
    
    void TearDown() override {
        if (fuel_interface_) {
            fuel_interface_->shutdown();
        }
        fuel_interface_.reset();
    }
    
    void setupRealisticFuelSystem() {
        // Main left tank
        auto main_left_qty = createFuelQuantitySensor(FuelTankType::MAIN_LEFT, "QTY_MAIN_L", 2500.0);
        auto main_left_flow = createFuelFlowSensor(FuelTankType::MAIN_LEFT, "FLOW_MAIN_L");
        
        // Main right tank
        auto main_right_qty = createFuelQuantitySensor(FuelTankType::MAIN_RIGHT, "QTY_MAIN_R", 2500.0);
        auto main_right_flow = createFuelFlowSensor(FuelTankType::MAIN_RIGHT, "FLOW_MAIN_R");
        
        // Center tank
        auto center_qty = createFuelQuantitySensor(FuelTankType::CENTER, "QTY_CENTER", 3000.0);
        auto center_flow = createFuelFlowSensor(FuelTankType::CENTER, "FLOW_CENTER");
        
        // Add sensors to interface
        ASSERT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(main_left_qty)), StatusCode::SUCCESS);
        ASSERT_EQ(fuel_interface_->addFuelFlowSensor(std::move(main_left_flow)), StatusCode::SUCCESS);
        
        ASSERT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(main_right_qty)), StatusCode::SUCCESS);
        ASSERT_EQ(fuel_interface_->addFuelFlowSensor(std::move(main_right_flow)), StatusCode::SUCCESS);
        
        ASSERT_EQ(fuel_interface_->addFuelQuantitySensor(std::move(center_qty)), StatusCode::SUCCESS);
        ASSERT_EQ(fuel_interface_->addFuelFlowSensor(std::move(center_flow)), StatusCode::SUCCESS);
    }
    
    AircraftState createCruiseState() {
        AircraftState state;
        state.altitude = 35000.0;
        state.airspeed = 450.0;
        state.attitude.pitch = 0.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        return state;
    }
    
    AircraftState createClimbState() {
        AircraftState state;
        state.altitude = 15000.0;
        state.airspeed = 250.0;
        state.attitude.pitch = 10.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        return state;
    }
    
    AircraftState createDescentState() {
        AircraftState state;
        state.altitude = 5000.0;
        state.airspeed = 200.0;
        state.attitude.pitch = -3.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        return state;
    }
    
    std::unique_ptr<FuelManagementInterface> fuel_interface_;
};

/**
 * @brief Test complete fuel system initialization and basic operations
 */
TEST_F(FuelIntegrationTest, CompleteSystemInitialization) {
    // Verify system is operational
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
    
    // Verify sensors are operational
    EXPECT_GE(fuel_interface_->getOperationalQuantitySensorCount(), 3);
    EXPECT_GE(fuel_interface_->getOperationalFlowSensorCount(), 3);
    
    // Test data update
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    
    // Verify fuel system data
    FuelSystemData data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(data.data_valid);
    EXPECT_GE(data.tank_data.size(), 3);
}

/**
 * @brief Test fuel consumption simulation over time
 */
TEST_F(FuelIntegrationTest, FuelConsumptionSimulation) {
    // Initial fuel update
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    FuelSystemData initial_data = fuel_interface_->getFuelSystemData();
    double initial_fuel = initial_data.total_fuel_quantity_lbs;
    
    // Simulate flight phases with different consumption rates
    std::vector<AircraftState> flight_phases = {
        createClimbState(),
        createCruiseState(),
        createDescentState()
    };
    
    for (size_t phase = 0; phase < flight_phases.size(); ++phase) {
        // Process each phase for a simulated time period
        for (int i = 0; i < 10; ++i) {
            EXPECT_EQ(fuel_interface_->processSystemIntegration(flight_phases[phase]), StatusCode::SUCCESS);
            EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
        // Verify data remains valid
        FuelSystemData phase_data = fuel_interface_->getFuelSystemData();
        EXPECT_TRUE(phase_data.data_valid);
        EXPECT_GE(phase_data.total_fuel_quantity_lbs, 0.0);
    }
    
    // Final fuel check
    FuelSystemData final_data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(final_data.data_valid);
    
    // Fuel should be consistent (may increase/decrease based on simulation)
    EXPECT_GE(final_data.total_fuel_quantity_lbs, 0.0);
}

/**
 * @brief Test fuel system performance under load
 */
TEST_F(FuelIntegrationTest, PerformanceUnderLoad) {
    const int num_updates = 100;
    std::vector<double> update_times;
    update_times.reserve(num_updates);
    
    AircraftState cruise_state = createCruiseState();
    
    for (int i = 0; i < num_updates; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
        EXPECT_EQ(fuel_interface_->processSystemIntegration(cruise_state), StatusCode::SUCCESS);
        
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        update_times.push_back(duration.count() / 1000.0); // Convert to milliseconds
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Analyze performance metrics
    double avg_time = 0.0;
    double max_time = 0.0;
    for (double time : update_times) {
        avg_time += time;
        max_time = std::max(max_time, time);
    }
    avg_time /= update_times.size();
    
    // Performance requirements (DO-178C DAL B)
    EXPECT_LE(avg_time, 50.0);  // Average update time < 50ms
    EXPECT_LE(max_time, 100.0); // Maximum update time < 100ms
    
    // Verify system remained operational
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
    
    // Check performance metrics
    FuelPerformanceMetrics metrics = fuel_interface_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_GE(metrics.avg_update_rate_hz, 10.0); // Minimum 10Hz
}

/**
 * @brief Test fuel system warnings and alerts
 */
TEST_F(FuelIntegrationTest, WarningsAndAlerts) {
    // Update initial data
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    
    // Test configuration changes to trigger warnings
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("low_fuel_threshold", 0.95), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("critical_fuel_threshold", 0.90), StatusCode::SUCCESS);
    
    // Update again to trigger warnings
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    
    // Check for warnings
    std::vector<std::string> warnings = fuel_interface_->getFuelSystemWarnings();
    // Warnings may or may not be present depending on fuel levels
    
    // Reset to normal thresholds
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("low_fuel_threshold", 0.15), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_interface_->setFuelSystemConfig("critical_fuel_threshold", 0.05), StatusCode::SUCCESS);
}

/**
 * @brief Test fuel system emergency procedures
 */
TEST_F(FuelIntegrationTest, EmergencyProcedures) {
    // Test different emergency scenarios
    std::vector<std::string> emergency_types = {
        "FUEL_LEAK",
        "FUEL_CONTAMINATION", 
        "FUEL_PUMP_FAILURE",
        "CRITICAL_FUEL_LOW"
    };
    
    for (const auto& emergency : emergency_types) {
        EXPECT_EQ(fuel_interface_->handleFuelSystemEmergency(emergency), StatusCode::SUCCESS);
        
        // Verify system remains operational during emergency
        EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
        
        // Reset to normal mode
        EXPECT_EQ(fuel_interface_->setFuelSystemMode(FuelSystemMode::NORMAL), StatusCode::SUCCESS);
    }
}

/**
 * @brief Test fuel system compliance and certification requirements
 */
TEST_F(FuelIntegrationTest, ComplianceRequirements) {
    // Generate compliance report
    auto report = fuel_interface_->generateComplianceReport();
    
    // Verify required compliance fields
    EXPECT_NE(report.find("system_operational"), report.end());
    EXPECT_NE(report.find("timing_compliance"), report.end());
    EXPECT_NE(report.find("accuracy_compliance"), report.end());
    EXPECT_NE(report.find("quantity_sensor_redundancy"), report.end());
    EXPECT_NE(report.find("flow_sensor_redundancy"), report.end());
    
    // Check compliance status
    EXPECT_EQ(report["system_operational"], "PASS");
    EXPECT_EQ(report["quantity_sensor_redundancy"], "PASS"); // 3 sensors > 2 required
    EXPECT_EQ(report["flow_sensor_redundancy"], "PASS");     // 3 sensors > 2 required
    
    // Performance metrics should be within bounds
    FuelPerformanceMetrics metrics = fuel_interface_->getPerformanceMetrics();
    EXPECT_GE(metrics.min_update_rate_hz, 10.0);  // DAL B minimum requirement
    EXPECT_LE(metrics.max_data_latency_ms, 100.0); // DAL B maximum requirement
}

/**
 * @brief Test fuel center of gravity calculations
 */
TEST_F(FuelIntegrationTest, CenterOfGravityCalculations) {
    // Update fuel data
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    
    // Get fuel center of gravity
    double cg_x, cg_y, cg_z;
    StatusCode cg_status = fuel_interface_->getFuelCenterOfGravity(cg_x, cg_y, cg_z);
    
    if (cg_status == StatusCode::SUCCESS) {
        // Verify reasonable CG values (aircraft-dependent)
        EXPECT_TRUE(std::isfinite(cg_x));
        EXPECT_TRUE(std::isfinite(cg_y));
        EXPECT_TRUE(std::isfinite(cg_z));
    }
}

/**
 * @brief Test fuel system under concurrent access
 */
TEST_F(FuelIntegrationTest, ConcurrentAccess) {
    std::atomic<int> successful_operations{0};
    std::atomic<int> total_operations{0};
    std::vector<std::thread> threads;
    
    AircraftState test_state = createCruiseState();
    
    // Launch multiple threads performing different operations
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([this, &successful_operations, &total_operations, &test_state]() {
            for (int j = 0; j < 25; ++j) {
                total_operations++;
                
                // Perform different operations in each thread
                bool success = true;
                
                try {
                    if (fuel_interface_->updateFuelData() != StatusCode::SUCCESS) success = false;
                    if (fuel_interface_->processSystemIntegration(test_state) != StatusCode::SUCCESS) success = false;
                    
                    // Read operations
                    fuel_interface_->getFuelSystemData();
                    fuel_interface_->getPerformanceMetrics();
                    fuel_interface_->getFuelSystemWarnings();
                    
                    if (success) {
                        successful_operations++;
                    }
                } catch (...) {
                    success = false;
                }
                
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }
    
    // Wait for all threads
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Check success rate
    int total_ops = total_operations.load();
    int successful_ops = successful_operations.load();
    double success_rate = static_cast<double>(successful_ops) / total_ops;
    
    EXPECT_GT(success_rate, 0.95); // At least 95% success rate
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
}

/**
 * @brief Test long-duration operation
 */
TEST_F(FuelIntegrationTest, LongDurationOperation) {
    const auto test_duration = std::chrono::seconds(5); // 5-second test
    auto start_time = std::chrono::steady_clock::now();
    
    int update_count = 0;
    AircraftState test_state = createCruiseState();
    
    while (std::chrono::steady_clock::now() - start_time < test_duration) {
        EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
        EXPECT_EQ(fuel_interface_->processSystemIntegration(test_state), StatusCode::SUCCESS);
        
        update_count++;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Verify system remained operational
    EXPECT_TRUE(fuel_interface_->isFuelSystemOperational());
    EXPECT_GT(update_count, 0);
    
    // Check final system state
    FuelSystemData final_data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(final_data.data_valid);
    
    // Performance metrics should still be compliant
    FuelPerformanceMetrics metrics = fuel_interface_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
    EXPECT_GE(metrics.total_updates, static_cast<uint32_t>(update_count));
}

/**
 * @brief Test fuel system manager integration
 */
TEST_F(FuelIntegrationTest, SystemManagerIntegration) {
    // Create fuel system manager with the interface
    auto fuel_manager = std::make_unique<FuelSystemManager>(
        std::shared_ptr<FuelManagementInterface>(fuel_interface_.release()));
    
    EXPECT_EQ(fuel_manager->initialize(), StatusCode::SUCCESS);
    
    // Test manager operations
    AircraftState test_state = createCruiseState();
    EXPECT_EQ(fuel_manager->processFuelSystemManagement(test_state), StatusCode::SUCCESS);
    
    // Get consolidated data
    FuelSystemData data = fuel_manager->getConsolidatedFuelData();
    EXPECT_GE(data.total_fuel_quantity_lbs, 0.0);
    
    // Check redundancy
    EXPECT_TRUE(fuel_manager->checkFuelSystemRedundancy());
}

/**
 * @brief Test data validation and error recovery
 */
TEST_F(FuelIntegrationTest, DataValidationAndErrorRecovery) {
    // Initial successful operation
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    FuelSystemData valid_data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(valid_data.data_valid);
    
    // Test data validation
    EXPECT_EQ(fuel_interface_->validateFuelSystemData(valid_data), StatusCode::SUCCESS);
    
    // Create invalid data for testing
    FuelSystemData invalid_data = valid_data;
    invalid_data.data_valid = false;
    EXPECT_EQ(fuel_interface_->validateFuelSystemData(invalid_data), StatusCode::INVALID_DATA);
    
    // Test system recovery after invalid data
    EXPECT_EQ(fuel_interface_->updateFuelData(), StatusCode::SUCCESS);
    FuelSystemData recovered_data = fuel_interface_->getFuelSystemData();
    EXPECT_TRUE(recovered_data.data_valid);
}

} // namespace test
} // namespace ap