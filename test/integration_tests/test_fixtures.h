#ifndef TEST_FIXTURES_H
#define TEST_FIXTURES_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "../fcc_memory_protection_test_support.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Creates valid sensor data for testing
 */
inline SensorData createValidSensorData() {
    SensorData data;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    
    data.state.airspeed = 250.0;         // Cruise speed
    data.state.altitude = 10000.0;       // Cruise altitude
    data.state.attitude.pitch = 2.5;     // Slight nose up
    data.state.attitude.roll = 0.0;      // Wings level
    data.state.attitude.yaw = 45.0;      // Heading 045
    data.state.angle_of_attack = 2.0;    // Nominal AOA
    data.state.sideslip_angle = 0.0;     // No sideslip

    // Reasonable rates
    data.state.pitch_rate = 0.0;
    data.state.roll_rate = 0.0;
    data.state.yaw_rate = 0.0;
    
    // Normal accelerations
    data.state.nx = 0.0;
    data.state.ny = 0.0;
    data.state.nz = 1.0;
    
    return data;
}

/**
 * @brief Creates approaching stall conditions for testing
 */
inline SensorData createApproachingStallData() {
    SensorData data = createValidSensorData();
    
    // Modify for approaching stall
    data.state.airspeed = 150.0;         // Reduced speed
    data.state.angle_of_attack = 12.0;   // High AOA, approaching stall
    data.state.pitch_rate = 3.0;         // Nose rising
    data.state.nz = 1.5;                 // Higher load factor
    
    return data;
}

/**
 * @brief Creates overspeed conditions for testing
 */
inline SensorData createOverspeedData() {
    SensorData data = createValidSensorData();
    
    // Modify for overspeed
    data.state.airspeed = 350.0;        // Above VMO (typically around 330-340 knots)
    data.state.pitch_rate = -2.0;       // Nose falling
    data.state.nz = 0.8;                // Lower load factor
    
    return data;
}

/**
 * @brief Creates invalid sensor data for testing
 */
inline SensorData createInvalidSensorData() {
    SensorData data;
    data.airspeed_valid = false;
    data.altitude_valid = false;
    data.attitude_valid = false;
    data.aoa_valid = false;
    data.rates_valid = false;
    
    // Values don't matter since validity flags are false
    
    return data;
}

/**
 * @brief Base test fixture for integration tests
 */
class IntegrationTestFixture : public ::testing::Test {
protected:
    void SetUp() override {
        // Common setup that all integration tests need
    }
    
    void TearDown() override {
        // Common teardown
    }
    
    // Helper function to wait for a specific duration
    void waitFor(Milliseconds duration) {
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(duration)));
    }
};

/**
 * @brief Integration test fixture for FCC and Flight Director
 */
class FCCFlightDirectorFixture : public IntegrationTestFixture {
protected:
    void SetUp() override {
        IntegrationTestFixture::SetUp();

        config_ = ap::AircraftConfiguration(ap::AircraftType::GENERIC_NARROW_BODY);

        // Create FCC with faster update rate for testing
        fcc = std::make_unique<FlightControlComputer>(100.0);
        ASSERT_TRUE(fcc != nullptr);
        ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));

        // Create Flight Director with configuration
        flight_director = std::make_unique<AutopilotFlightDirector>(config_);
        ASSERT_TRUE(flight_director != nullptr);

        // Initialize both components
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(flight_director->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        // Stop FCC if running
        if (fcc) {
            fcc->stop();
        }

        // Clean up
        flight_director.reset();
        fcc.reset();

        IntegrationTestFixture::TearDown();
    }

    ap::AircraftConfiguration config_;
    std::unique_ptr<FlightControlComputer> fcc;
    std::unique_ptr<AutopilotFlightDirector> flight_director;
};

/**
 * @brief Integration test fixture for Sensor Interface and Data Fusion
 */
class SensorDataFusionFixture : public IntegrationTestFixture {
protected:
    void SetUp() override {
        IntegrationTestFixture::SetUp();
        
        // Create Sensor Interface
        sensor_interface = std::make_unique<SensorInterface>();
        ASSERT_TRUE(sensor_interface != nullptr);
        
        // Create Data Fusion Manager
        data_fusion = std::make_unique<DataFusionManager>();
        ASSERT_TRUE(data_fusion != nullptr);
        
        // Initialize both components
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
        ASSERT_EQ(data_fusion->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        data_fusion.reset();
        sensor_interface.reset();
        
        IntegrationTestFixture::TearDown();
    }
    
    std::unique_ptr<SensorInterface> sensor_interface;
    std::unique_ptr<DataFusionManager> data_fusion;
};

/**
 * @brief Integration test fixture for FEP and Stall Protection
 */
class FEPStallProtectionFixture : public IntegrationTestFixture {
protected:
    void SetUp() override {
        IntegrationTestFixture::SetUp();

        config_ = ap::AircraftConfiguration(ap::AircraftType::GENERIC_NARROW_BODY);

        // Create Flight Envelope Protection
        fep = std::make_unique<StandardFEP>(config_);
        ASSERT_TRUE(fep != nullptr);

        // Create Stall Protection System
        sps = std::make_unique<StandardSPS>(config_);
        ASSERT_TRUE(sps != nullptr);

        // Initialize both components
        ASSERT_EQ(fep->initialize(), StatusCode::OK);
        ASSERT_EQ(sps->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        // Clean up
        sps.reset();
        fep.reset();

        IntegrationTestFixture::TearDown();
    }

    ap::AircraftConfiguration config_;
    std::unique_ptr<StandardFEP> fep;
    std::unique_ptr<StandardSPS> sps;
};

} // namespace test
} // namespace ap

#endif // TEST_FIXTURES_H
