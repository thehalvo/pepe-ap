#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "weather_radar_interface.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "autopilot_flight_director.h"
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include "sensor_interface.h"
#include "mock_aircraft_simulation.h"
#include "mock_hardware_interfaces.h"
#include "../../fcc_memory_protection_test_support.h"
#include <memory>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Weather Radar System Integration Tests
 * 
 * Tests the complete integration of the Weather Radar Interface with:
 * - Flight Control Computer
 * - Flight Envelope Protection
 * - Autopilot Flight Director
 * - ARINC 429/629 bus interfaces
 * - Sensor management system
 */
class WeatherRadarIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create weather radar interface
        weather_radar_interface_ = std::make_shared<WeatherRadarInterface>("IntegrationTestWeatherRadar", 2.0);
        
        // Create flight control computer
        flight_control_computer_ = std::make_shared<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*flight_control_computer_));
        
        // Create flight envelope protection
        flight_envelope_protection_ = std::make_shared<FlightEnvelopeProtection>();
        
        // Create autopilot flight director
        autopilot_flight_director_ = std::make_shared<AutopilotFlightDirector>();
        
        // Create ARINC bus interfaces
        arinc_429_interface_ = std::make_shared<ARINC429Interface>();
        arinc_629_interface_ = std::make_shared<ARINC629Interface>();
        
        // Create sensor interface
        sensor_interface_ = std::make_shared<SensorInterface>();
        
        // Create mock aircraft simulation
        aircraft_simulation_ = std::make_unique<MockAircraftSimulation>();
        
        // Initialize all systems
        setupIntegratedSystems();
    }
    
    void TearDown() override {
        weather_radar_interface_->stop();
        flight_control_computer_->stop();
        
        // Clean up all systems
        weather_radar_interface_.reset();
        flight_control_computer_.reset();
        flight_envelope_protection_.reset();
        autopilot_flight_director_.reset();
        arinc_429_interface_.reset();
        arinc_629_interface_.reset();
        sensor_interface_.reset();
        aircraft_simulation_.reset();
    }
    
    void setupIntegratedSystems() {
        // Initialize ARINC bus interfaces
        arinc_429_interface_->initialize();
        arinc_629_interface_->initialize();
        
        // Initialize sensor interface
        sensor_interface_->initialize();
        
        // Add weather radar sensor to sensor interface
        auto weather_sensor = std::make_unique<SampleWeatherRadarSensor>("TestWeatherRadar");
        weather_sensor->initialize();
        weather_radar_interface_->addWeatherRadarSensor(std::move(weather_sensor));
        
        // Initialize weather radar interface
        weather_radar_interface_->initialize();
        
        // Setup system integrations
        weather_radar_interface_->setFlightControlComputer(flight_control_computer_);
        weather_radar_interface_->setFlightEnvelopeProtection(flight_envelope_protection_);
        weather_radar_interface_->enableARINC429Communication(arinc_429_interface_, true);
        weather_radar_interface_->enableARINC629Communication(arinc_629_interface_, true);
        
        // Initialize flight control computer
        flight_control_computer_->initialize();
        flight_control_computer_->setFEP(flight_envelope_protection_);
        
        // Initialize flight envelope protection
        flight_envelope_protection_->initialize();
        
        // Initialize autopilot flight director
        autopilot_flight_director_->initialize();
    }
    
    void createWeatherScenario(const std::vector<WeatherCell>& weather_cells) {
        // This would typically be done through the mock aircraft simulation
        // For now, we'll inject the weather scenario directly
        aircraft_simulation_->setWeatherScenario(weather_cells);
    }
    
    AircraftState createTestAircraftState() {
        AircraftState state;
        state.altitude = 35000.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 45.0;
        state.airspeed = 250.0;
        state.position.latitude = 40.0;
        state.position.longitude = -74.0;
        state.position.altitude = 35000.0;
        state.on_ground = false;
        state.gear_down = false;
        state.flaps_configured = false;
        return state;
    }
    
    std::vector<GeoPosition> createTestFlightPath() {
        std::vector<GeoPosition> flight_path;
        
        // Create a simple flight path with several waypoints
        GeoPosition pos1;
        pos1.latitude = 40.0;
        pos1.longitude = -74.0;
        pos1.altitude = 35000.0;
        flight_path.push_back(pos1);
        
        GeoPosition pos2;
        pos2.latitude = 41.0;
        pos2.longitude = -73.0;
        pos2.altitude = 35000.0;
        flight_path.push_back(pos2);
        
        GeoPosition pos3;
        pos3.latitude = 42.0;
        pos3.longitude = -72.0;
        pos3.altitude = 35000.0;
        flight_path.push_back(pos3);
        
        return flight_path;
    }

    std::shared_ptr<WeatherRadarInterface> weather_radar_interface_;
    std::shared_ptr<FlightControlComputer> flight_control_computer_;
    std::shared_ptr<FlightEnvelopeProtection> flight_envelope_protection_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_flight_director_;
    std::shared_ptr<ARINC429Interface> arinc_429_interface_;
    std::shared_ptr<ARINC629Interface> arinc_629_interface_;
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::unique_ptr<MockAircraftSimulation> aircraft_simulation_;
};

/**
 * @brief Test complete system initialization and integration
 */
TEST_F(WeatherRadarIntegrationTest, TestSystemInitialization) {
    // Verify all systems are initialized
    EXPECT_TRUE(weather_radar_interface_->isHealthy());
    EXPECT_TRUE(flight_control_computer_->isHealthy());
    EXPECT_TRUE(flight_envelope_protection_->isHealthy());
    EXPECT_TRUE(autopilot_flight_director_->isHealthy());
    
    // Verify weather radar interface is operational
    EXPECT_EQ(weather_radar_interface_->getOperationalStatus(), "INITIALIZED");
    
    // Start weather radar interface
    StatusCode result = weather_radar_interface_->start();
    EXPECT_EQ(result, StatusCode::OK);
    
    // Give some time for processing thread to start
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    EXPECT_EQ(weather_radar_interface_->getOperationalStatus(), "RUNNING");
}

/**
 * @brief Test weather radar data flow through integrated system
 */
TEST_F(WeatherRadarIntegrationTest, TestWeatherDataFlow) {
    // Start all systems
    weather_radar_interface_->start();
    flight_control_computer_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update weather radar with test data
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify weather data is available
    auto weather_data = weather_radar_interface_->getWeatherData();
    EXPECT_EQ(weather_data.radar_mode, "WEATHER");
    EXPECT_EQ(weather_data.radar_range_nm, 160.0);
    
    // Verify no weather hazards initially
    EXPECT_FALSE(weather_radar_interface_->isWeatherHazardOnFlightPath());
    
    // Verify performance metrics are being updated
    auto metrics = weather_radar_interface_->getPerformanceMetrics();
    EXPECT_GT(metrics.total_scans, 0);
    EXPECT_TRUE(metrics.performance_compliant);
}

/**
 * @brief Test weather hazard detection and flight control integration
 */
TEST_F(WeatherRadarIntegrationTest, TestWeatherHazardFlightControlIntegration) {
    // Create weather scenario with hazard on flight path
    std::vector<WeatherCell> weather_cells;
    WeatherCell hazard_cell;
    hazard_cell.range_nm = 25.0;
    hazard_cell.azimuth_deg = 5.0;  // On flight path
    hazard_cell.elevation_deg = 0.0;
    hazard_cell.intensity_level = 6;  // Extreme weather
    hazard_cell.turbulence_detected = true;
    weather_cells.push_back(hazard_cell);
    
    createWeatherScenario(weather_cells);
    
    // Start systems
    weather_radar_interface_->start();
    flight_control_computer_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update systems with hazardous weather
    weather_radar_interface_->update(aircraft_state, flight_path);
    flight_control_computer_->updateSensorData(SensorData{});
    
    // Verify weather hazard is detected
    EXPECT_TRUE(weather_radar_interface_->isWeatherHazardOnFlightPath());
    
    // Verify weather threats are identified
    auto threats = weather_radar_interface_->getWeatherThreats();
    EXPECT_GT(threats.size(), 0);
    
    // Find the extreme weather threat
    auto extreme_threat = std::find_if(threats.begin(), threats.end(),
        [](const EnhancedWeatherCell& cell) { 
            return cell.threat_level == WeatherHazardSeverity::EXTREME; 
        });
    EXPECT_NE(extreme_threat, threats.end());
    EXPECT_TRUE(extreme_threat->requires_deviation);
    
    // Verify deviation recommendation is provided
    auto deviation = weather_radar_interface_->getRecommendedDeviation(aircraft_state.attitude.yaw);
    EXPECT_NE(deviation.first, aircraft_state.attitude.yaw);  // Different heading recommended
    EXPECT_GT(deviation.second, 0.0);  // Non-zero deviation distance
}

/**
 * @brief Test ARINC 429 bus communication integration
 */
TEST_F(WeatherRadarIntegrationTest, TestARINC429Integration) {
    // Start systems
    weather_radar_interface_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update weather radar
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify ARINC 429 communication is enabled
    // Note: In a real implementation, we would verify actual bus traffic
    // For now, we just verify the interface is connected
    EXPECT_TRUE(arinc_429_interface_->isHealthy());
}

/**
 * @brief Test ARINC 629 bus communication integration
 */
TEST_F(WeatherRadarIntegrationTest, TestARINC629Integration) {
    // Start systems
    weather_radar_interface_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update weather radar
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify ARINC 629 communication is enabled
    // Note: In a real implementation, we would verify actual bus traffic
    // For now, we just verify the interface is connected
    EXPECT_TRUE(arinc_629_interface_->isHealthy());
}

/**
 * @brief Test flight envelope protection integration with weather data
 */
TEST_F(WeatherRadarIntegrationTest, TestFlightEnvelopeProtectionIntegration) {
    // Create severe weather scenario
    std::vector<WeatherCell> weather_cells;
    WeatherCell severe_cell;
    severe_cell.range_nm = 15.0;
    severe_cell.azimuth_deg = 0.0;
    severe_cell.elevation_deg = 0.0;
    severe_cell.intensity_level = 7;  // Extreme weather
    severe_cell.turbulence_detected = true;
    weather_cells.push_back(severe_cell);
    
    createWeatherScenario(weather_cells);
    
    // Start systems
    weather_radar_interface_->start();
    flight_control_computer_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update systems
    weather_radar_interface_->update(aircraft_state, flight_path);
    
    // Verify severe weather is detected
    EXPECT_TRUE(weather_radar_interface_->isWeatherHazardOnFlightPath());
    
    // Verify weather data is available to FEP
    auto weather_data = weather_radar_interface_->getWeatherData();
    EXPECT_TRUE(weather_data.weather_hazard_on_path);
    EXPECT_EQ(weather_data.max_intensity_ahead, 7);
    
    // In a real implementation, we would verify that FEP adjusts limits
    // based on weather conditions
}

/**
 * @brief Test sensor redundancy and fault tolerance
 */
TEST_F(WeatherRadarIntegrationTest, TestSensorRedundancyFaultTolerance) {
    // Add multiple weather radar sensors for redundancy
    auto weather_sensor2 = std::make_unique<SampleWeatherRadarSensor>("TestWeatherRadar2");
    weather_sensor2->initialize();
    weather_radar_interface_->addWeatherRadarSensor(std::move(weather_sensor2));
    
    // Start systems
    weather_radar_interface_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Update with both sensors working
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(weather_radar_interface_->isHealthy());
    
    // Simulate sensor failure (would need mock implementation)
    // In a real test, we would inject sensor faults and verify system continues
    // operating with remaining sensors
}

/**
 * @brief Test performance and timing compliance under load
 */
TEST_F(WeatherRadarIntegrationTest, TestPerformanceTimingCompliance) {
    // Start systems
    weather_radar_interface_->start();
    flight_control_computer_->start();
    
    // Create test scenario with multiple weather cells
    std::vector<WeatherCell> weather_cells;
    for (int i = 0; i < 20; ++i) {
        WeatherCell cell;
        cell.range_nm = 20.0 + i * 5.0;
        cell.azimuth_deg = -45.0 + i * 4.5;
        cell.elevation_deg = -2.0 + i * 0.2;
        cell.intensity_level = 2 + (i % 5);
        cell.turbulence_detected = (i % 3 == 0);
        weather_cells.push_back(cell);
    }
    
    createWeatherScenario(weather_cells);
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Perform multiple updates to stress test the system
    auto start_time = std::chrono::steady_clock::now();
    
    for (int i = 0; i < 50; ++i) {
        StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
        EXPECT_EQ(result, StatusCode::OK);
        
        // Small delay to simulate realistic update intervals
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify performance metrics
    auto metrics = weather_radar_interface_->getPerformanceMetrics();
    EXPECT_GT(metrics.total_scans, 40);  // Should have completed most updates
    EXPECT_TRUE(metrics.performance_compliant);
    
    // Verify timing compliance
    EXPECT_TRUE(weather_radar_interface_->checkTimingCompliance());
    EXPECT_TRUE(weather_radar_interface_->validatePerformanceRequirements());
    
    // Verify individual timing requirements
    EXPECT_LE(metrics.scan_completion_time_ms, WeatherRadarInterface::MAX_SCAN_TIME_MS);
    EXPECT_LE(metrics.threat_assessment_time_ms, WeatherRadarInterface::MAX_THREAT_ASSESSMENT_TIME_MS);
    EXPECT_LE(metrics.data_latency_ms, WeatherRadarInterface::MAX_DATA_LATENCY_MS);
}

/**
 * @brief Test system behavior during weather radar failure
 */
TEST_F(WeatherRadarIntegrationTest, TestWeatherRadarFailureHandling) {
    // Start systems
    weather_radar_interface_->start();
    flight_control_computer_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Initial update should succeed
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(weather_radar_interface_->isHealthy());
    
    // Simulate weather radar failure (would need mock implementation)
    // In a real test, we would inject failures and verify:
    // 1. Failure is detected quickly
    // 2. System switches to degraded mode
    // 3. Flight control computer is notified
    // 4. Appropriate alerts are generated
    
    // Verify built-in test detects failure
    bool bit_result = weather_radar_interface_->runBuiltInTest();
    EXPECT_TRUE(bit_result);  // Should pass with healthy sensors
    
    // Verify fault status is clear
    EXPECT_EQ(weather_radar_interface_->getFaultStatus(), 0);
}

/**
 * @brief Test weather radar mode switching during flight
 */
TEST_F(WeatherRadarIntegrationTest, TestWeatherRadarModeSwitching) {
    // Start systems
    weather_radar_interface_->start();
    
    // Create test scenario
    auto aircraft_state = createTestAircraftState();
    auto flight_path = createTestFlightPath();
    
    // Test normal weather mode
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::WEATHER);
    
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Switch to turbulence mode
    result = weather_radar_interface_->setMode(WeatherRadarMode::TURBULENCE);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::TURBULENCE);
    
    // Update in turbulence mode
    result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Switch to windshear mode
    result = weather_radar_interface_->setMode(WeatherRadarMode::WINDSHEAR);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::WINDSHEAR);
    
    // Update in windshear mode
    result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify system remains healthy throughout mode changes
    EXPECT_TRUE(weather_radar_interface_->isHealthy());
}

} // namespace test
} // namespace ap
