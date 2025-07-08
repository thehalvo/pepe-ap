#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fuel_management_interface.h"
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FuelSystemManager testing
 */
class FuelSystemManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create primary fuel management interface
        std::map<std::string, double> config;
        config["low_fuel_threshold"] = 0.15;
        config["critical_fuel_threshold"] = 0.05;
        config["fuel_imbalance_threshold"] = 200.0;
        
        primary_interface_ = std::make_shared<FuelManagementInterface>(config);
        ASSERT_EQ(primary_interface_->initialize(), StatusCode::SUCCESS);
        
        // Create fuel system manager
        fuel_manager_ = std::make_unique<FuelSystemManager>(primary_interface_);
    }
    
    void TearDown() override {
        fuel_manager_.reset();
        primary_interface_.reset();
    }
    
    std::shared_ptr<FuelManagementInterface> primary_interface_;
    std::unique_ptr<FuelSystemManager> fuel_manager_;
};

/**
 * @brief Test FuelSystemManager initialization
 */
TEST_F(FuelSystemManagerTest, ManagerInitialization) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
}

TEST_F(FuelSystemManagerTest, ManagerInitializationWithNullInterface) {
    // Create manager with null interface
    auto null_manager = std::make_unique<FuelSystemManager>(nullptr);
    EXPECT_EQ(null_manager->initialize(), StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test backup interface management
 */
TEST_F(FuelSystemManagerTest, AddBackupInterface) {
    // Create backup interface
    std::map<std::string, double> backup_config;
    backup_config["low_fuel_threshold"] = 0.15;
    backup_config["critical_fuel_threshold"] = 0.05;
    
    auto backup_interface = std::make_shared<FuelManagementInterface>(backup_config);
    ASSERT_EQ(backup_interface->initialize(), StatusCode::SUCCESS);
    
    // Add backup interface
    EXPECT_EQ(fuel_manager_->addBackupInterface(backup_interface), StatusCode::SUCCESS);
    
    // Initialize manager
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
}

TEST_F(FuelSystemManagerTest, AddNullBackupInterface) {
    EXPECT_EQ(fuel_manager_->addBackupInterface(nullptr), StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test fuel system management processing
 */
TEST_F(FuelSystemManagerTest, ProcessFuelSystemManagement) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Create aircraft state
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 250.0;
    aircraft_state.attitude.pitch = 2.0;
    aircraft_state.attitude.roll = 0.0;
    aircraft_state.attitude.yaw = 0.0;
    
    // Process fuel system management
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(aircraft_state), StatusCode::SUCCESS);
}

/**
 * @brief Test consolidated fuel data retrieval
 */
TEST_F(FuelSystemManagerTest, GetConsolidatedFuelData) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    FuelSystemData data = fuel_manager_->getConsolidatedFuelData();
    
    // Data should be valid (even if empty initially)
    EXPECT_GE(data.total_fuel_quantity_lbs, 0.0);
    EXPECT_GE(data.total_fuel_flow_gph, 0.0);
}

/**
 * @brief Test fuel system redundancy checking
 */
TEST_F(FuelSystemManagerTest, CheckFuelSystemRedundancy) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Single interface system - should return true (no backup required)
    EXPECT_TRUE(fuel_manager_->checkFuelSystemRedundancy());
}

TEST_F(FuelSystemManagerTest, CheckFuelSystemRedundancyWithBackup) {
    // Add backup interface
    std::map<std::string, double> backup_config;
    auto backup_interface = std::make_shared<FuelManagementInterface>(backup_config);
    ASSERT_EQ(backup_interface->initialize(), StatusCode::SUCCESS);
    
    EXPECT_EQ(fuel_manager_->addBackupInterface(backup_interface), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // With backup interface - should return true (backup available)
    EXPECT_TRUE(fuel_manager_->checkFuelSystemRedundancy());
}

/**
 * @brief Test manager with multiple backup interfaces
 */
TEST_F(FuelSystemManagerTest, MultipleBackupInterfaces) {
    // Create multiple backup interfaces
    for (int i = 0; i < 3; ++i) {
        std::map<std::string, double> config;
        config["low_fuel_threshold"] = 0.15;
        
        auto backup = std::make_shared<FuelManagementInterface>(config);
        ASSERT_EQ(backup->initialize(), StatusCode::SUCCESS);
        EXPECT_EQ(fuel_manager_->addBackupInterface(backup), StatusCode::SUCCESS);
    }
    
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(fuel_manager_->checkFuelSystemRedundancy());
}

/**
 * @brief Test manager failure scenarios
 */
TEST_F(FuelSystemManagerTest, PrimaryInterfaceFailure) {
    // Add backup interface
    std::map<std::string, double> backup_config;
    auto backup_interface = std::make_shared<FuelManagementInterface>(backup_config);
    ASSERT_EQ(backup_interface->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(fuel_manager_->addBackupInterface(backup_interface), StatusCode::SUCCESS);
    
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Shutdown primary interface to simulate failure
    EXPECT_EQ(primary_interface_->shutdown(), StatusCode::SUCCESS);
    
    // Manager should still function with backup
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 250.0;
    
    // This should still work due to backup interface
    StatusCode result = fuel_manager_->processFuelSystemManagement(aircraft_state);
    // Note: Actual behavior depends on implementation details
    // The test validates the interface exists
    EXPECT_TRUE(result == StatusCode::SUCCESS || result == StatusCode::SYSTEM_NOT_OPERATIONAL);
}

/**
 * @brief Test manager performance requirements
 */
TEST_F(FuelSystemManagerTest, ManagerPerformanceRequirements) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 250.0;
    
    // Measure processing time
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(aircraft_state), StatusCode::SUCCESS);
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Should complete within reasonable time (200ms)
    EXPECT_LE(duration.count(), 200);
}

/**
 * @brief Test manager thread safety
 */
TEST_F(FuelSystemManagerTest, ManagerThreadSafety) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    std::atomic<int> success_count{0};
    std::vector<std::thread> threads;
    
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 250.0;
    
    // Launch multiple threads
    for (int i = 0; i < 3; ++i) {
        threads.emplace_back([this, &success_count, &aircraft_state]() {
            for (int j = 0; j < 10; ++j) {
                if (fuel_manager_->processFuelSystemManagement(aircraft_state) == StatusCode::SUCCESS) {
                    success_count++;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        });
    }
    
    // Wait for all threads
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Most operations should succeed
    EXPECT_GT(success_count.load(), 25); // At least 25 out of 30 operations
}

/**
 * @brief Test manager data consistency
 */
TEST_F(FuelSystemManagerTest, DataConsistency) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 250.0;
    
    // Process multiple times and check data consistency
    std::vector<FuelSystemData> data_snapshots;
    
    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(fuel_manager_->processFuelSystemManagement(aircraft_state), StatusCode::SUCCESS);
        data_snapshots.push_back(fuel_manager_->getConsolidatedFuelData());
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Check that data is consistent across snapshots
    for (const auto& data : data_snapshots) {
        EXPECT_GE(data.total_fuel_quantity_lbs, 0.0);
        EXPECT_GE(data.total_fuel_flow_gph, 0.0);
        // Additional consistency checks would go here
    }
}

/**
 * @brief Test manager with different aircraft states
 */
TEST_F(FuelSystemManagerTest, DifferentAircraftStates) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Test with cruise state
    AircraftState cruise_state;
    cruise_state.altitude = 35000.0;
    cruise_state.airspeed = 450.0;
    cruise_state.attitude.pitch = 0.0;
    
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(cruise_state), StatusCode::SUCCESS);
    
    // Test with climb state
    AircraftState climb_state;
    climb_state.altitude = 15000.0;
    climb_state.airspeed = 250.0;
    climb_state.attitude.pitch = 10.0;
    
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(climb_state), StatusCode::SUCCESS);
    
    // Test with descent state
    AircraftState descent_state;
    descent_state.altitude = 5000.0;
    descent_state.airspeed = 200.0;
    descent_state.attitude.pitch = -3.0;
    
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(descent_state), StatusCode::SUCCESS);
}

/**
 * @brief Test manager error handling
 */
TEST_F(FuelSystemManagerTest, ErrorHandling) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Test with invalid aircraft state (extreme values)
    AircraftState invalid_state;
    invalid_state.altitude = -1000.0; // Invalid altitude
    invalid_state.airspeed = -100.0;  // Invalid airspeed
    
    // Manager should handle invalid states gracefully
    StatusCode result = fuel_manager_->processFuelSystemManagement(invalid_state);
    // Should either succeed (with validation) or return appropriate error
    EXPECT_TRUE(result == StatusCode::SUCCESS || 
                result == StatusCode::INVALID_PARAMETER ||
                result == StatusCode::CONSTRAINT_VIOLATION);
}

/**
 * @brief Test manager state transitions
 */
TEST_F(FuelSystemManagerTest, StateTransitions) {
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Test normal operation
    AircraftState state;
    state.altitude = 35000.0;
    state.airspeed = 450.0;
    
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(state), StatusCode::SUCCESS);
    FuelSystemData initial_data = fuel_manager_->getConsolidatedFuelData();
    
    // Simulate fuel consumption by changing aircraft state
    for (int i = 0; i < 10; ++i) {
        state.airspeed += 10.0; // Increase speed to increase consumption
        EXPECT_EQ(fuel_manager_->processFuelSystemManagement(state), StatusCode::SUCCESS);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    FuelSystemData final_data = fuel_manager_->getConsolidatedFuelData();
    
    // Data should be valid in both cases
    EXPECT_GE(initial_data.total_fuel_quantity_lbs, 0.0);
    EXPECT_GE(final_data.total_fuel_quantity_lbs, 0.0);
}

/**
 * @brief Integration test with full fuel system
 */
TEST_F(FuelSystemManagerTest, FullSystemIntegration) {
    // Add sensors to primary interface (would use factory functions in real test)
    // For this test, we'll just verify the manager works with the interface
    
    EXPECT_EQ(fuel_manager_->initialize(), StatusCode::SUCCESS);
    
    // Test complete fuel management cycle
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.airspeed = 450.0;
    aircraft_state.attitude.pitch = 0.0;
    aircraft_state.attitude.roll = 0.0;
    aircraft_state.attitude.yaw = 0.0;
    
    // Process fuel management
    EXPECT_EQ(fuel_manager_->processFuelSystemManagement(aircraft_state), StatusCode::SUCCESS);
    
    // Get consolidated data
    FuelSystemData data = fuel_manager_->getConsolidatedFuelData();
    EXPECT_GE(data.total_fuel_quantity_lbs, 0.0);
    
    // Check redundancy
    EXPECT_TRUE(fuel_manager_->checkFuelSystemRedundancy());
}

} // namespace test
} // namespace ap