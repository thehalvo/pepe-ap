#include "visualization.h"
#include "gtest/gtest.h"

#include <memory>
#include <chrono>
#include <thread>
#include <fstream>
#include <filesystem>

namespace ap {
namespace {

// Test fixture for visualization tests
class VisualizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create temporary output directory
        output_dir_ = "visualization_test_output";
        std::filesystem::create_directory(output_dir_);
    }

    void TearDown() override {
        // Clean up
        std::filesystem::remove_all(output_dir_);
    }

    // Helper to create a test AircraftState
    AircraftState createTestState() const {
        AircraftState state;
        state.altitude = 10000.0;
        state.airspeed = 250.0;
        state.angle_of_attack = 2.5;
        state.attitude.pitch = 5.0;
        state.attitude.roll = 10.0;
        state.attitude.yaw = 180.0;
        state.pitch_rate = 1.0;
        state.roll_rate = -0.5;
        state.yaw_rate = 0.0;
        state.nx = 0.1;
        state.ny = 0.0;
        state.nz = 1.1;
        return state;
    }

    // Helper to create test control commands
    ControlCommands createTestCommands() const {
        ControlCommands commands;
        commands.elevator = 0.2;
        commands.aileron = -0.1;
        commands.rudder = 0.0;
        commands.throttle = 0.75;
        return commands;
    }

    std::string output_dir_;
};

// Test the FlightDataVisualization component
TEST_F(VisualizationTest, FlightDataVisualizationTest) {
    // Create the visualization component
    FlightDataVisualization viz(100);
    EXPECT_EQ(viz.getType(), VisualizationType::FLIGHT_DATA);
    EXPECT_EQ(viz.getName(), "Flight Data Visualization");
    
    // Initialize
    EXPECT_EQ(viz.initialize(), StatusCode::OK);
    
    // Add a data point
    VisualizationDataPoint data_point;
    data_point.timestamp = std::chrono::steady_clock::now();
    data_point.name = "Altitude";
    data_point.value = 10000.0;
    data_point.unit = "ft";
    data_point.type = VisualizationType::FLIGHT_DATA;
    
    EXPECT_EQ(viz.update(data_point), StatusCode::OK);
    
    // Add another data point
    data_point.name = "Airspeed";
    data_point.value = 250.0;
    data_point.unit = "kts";
    
    EXPECT_EQ(viz.update(data_point), StatusCode::OK);
    
    // Verify data series was created
    const FlightDataSeries* altitude_series = viz.getDataSeries("Altitude");
    ASSERT_NE(altitude_series, nullptr);
    EXPECT_EQ(altitude_series->name, "Altitude");
    EXPECT_EQ(altitude_series->unit, "ft");
    EXPECT_EQ(altitude_series->values.size(), 1);
    EXPECT_EQ(altitude_series->values[0], 10000.0);
    
    const FlightDataSeries* airspeed_series = viz.getDataSeries("Airspeed");
    ASSERT_NE(airspeed_series, nullptr);
    EXPECT_EQ(airspeed_series->name, "Airspeed");
    EXPECT_EQ(airspeed_series->unit, "kts");
    EXPECT_EQ(airspeed_series->values.size(), 1);
    EXPECT_EQ(airspeed_series->values[0], 250.0);
    
    // Test invalid data point type
    data_point.type = VisualizationType::SYSTEM_STATE;
    EXPECT_EQ(viz.update(data_point), StatusCode::ERROR_INVALID_PARAMETER);
    
    // Test output generation
    EXPECT_EQ(viz.generateOutput(output_dir_), StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(output_dir_ + "/flight_data.csv"));
}

// Test the SystemStateVisualization component
TEST_F(VisualizationTest, SystemStateVisualizationTest) {
    // Create the visualization component
    SystemStateVisualization viz;
    EXPECT_EQ(viz.getType(), VisualizationType::SYSTEM_STATE);
    EXPECT_EQ(viz.getName(), "System State Visualization");
    
    // Initialize
    EXPECT_EQ(viz.initialize(), StatusCode::OK);
    
    // Test setting autopilot mode
    EXPECT_EQ(viz.setAutopilotMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Test setting FCC health
    EXPECT_EQ(viz.setFCCHealth(true), StatusCode::OK);
    
    // Test setting active control laws
    std::vector<std::string> control_laws = {"PitchControl", "RollControl", "YawControl"};
    EXPECT_EQ(viz.setActiveControlLaws(control_laws), StatusCode::OK);
    
    // Test setting active protections
    std::vector<std::string> protections = {"Overspeed", "StallProtection"};
    EXPECT_EQ(viz.setActiveProtections(protections), StatusCode::OK);
    
    // Test output generation
    EXPECT_EQ(viz.generateOutput(output_dir_), StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(output_dir_ + "/system_state.csv"));
}

// Test the EnvelopeLimitsVisualization component
TEST_F(VisualizationTest, EnvelopeLimitsVisualizationTest) {
    // Create the visualization component
    EnvelopeLimitsVisualization viz;
    EXPECT_EQ(viz.getType(), VisualizationType::ENVELOPE_LIMITS);
    EXPECT_EQ(viz.getName(), "Envelope Limits Visualization");
    
    // Initialize
    EXPECT_EQ(viz.initialize(), StatusCode::OK);
    
    // Create test envelope limits
    std::vector<EnvelopeLimit> limits;
    
    EnvelopeLimit speed_limit;
    speed_limit.type = LimitType::MAX_SPEED;
    speed_limit.soft_limit = 320.0;
    speed_limit.hard_limit = 350.0;
    speed_limit.current_value = 300.0;
    speed_limit.approaching = false;
    speed_limit.exceeding = false;
    speed_limit.name = "Maximum Speed";
    limits.push_back(speed_limit);
    
    EnvelopeLimit aoa_limit;
    aoa_limit.type = LimitType::MAX_AOA;
    aoa_limit.soft_limit = 12.0;
    aoa_limit.hard_limit = 15.0;
    aoa_limit.current_value = 5.0;
    aoa_limit.approaching = false;
    aoa_limit.exceeding = false;
    aoa_limit.name = "Maximum AoA";
    limits.push_back(aoa_limit);
    
    // Set the limits
    EXPECT_EQ(viz.setEnvelopeLimits(limits), StatusCode::OK);
    
    // Test output generation
    EXPECT_EQ(viz.generateOutput(output_dir_), StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(output_dir_ + "/envelope_limits.csv"));
}

// Test the VisualizationManager singleton
TEST_F(VisualizationTest, VisualizationManagerTest) {
    // Get the singleton instance
    VisualizationManager& manager = VisualizationManager::getInstance();
    
    // Initialize
    EXPECT_EQ(manager.initialize(), StatusCode::OK);
    
    // Check if enabled by default
    EXPECT_TRUE(manager.isEnabled());
    
    // Test adding a data point
    VisualizationDataPoint data_point;
    data_point.timestamp = std::chrono::steady_clock::now();
    data_point.name = "Altitude";
    data_point.value = 10000.0;
    data_point.unit = "ft";
    data_point.type = VisualizationType::FLIGHT_DATA;
    
    EXPECT_EQ(manager.addDataPoint(data_point), StatusCode::OK);
    
    // Test update with state and commands
    AircraftState state = createTestState();
    ControlCommands commands = createTestCommands();
    
    EXPECT_EQ(manager.update(state, commands), StatusCode::OK);
    
    // Test getting component
    auto* flight_data_viz = manager.getComponent(VisualizationType::FLIGHT_DATA);
    ASSERT_NE(flight_data_viz, nullptr);
    EXPECT_EQ(flight_data_viz->getName(), "Flight Data Visualization");
    
    // Test disabling
    manager.setEnabled(false);
    EXPECT_FALSE(manager.isEnabled());
    
    // Test output generation
    EXPECT_EQ(manager.generateOutputs(output_dir_), StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(output_dir_ + "/flight_data.csv"));
}

} // namespace
} // namespace ap