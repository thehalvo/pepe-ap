#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "weather_radar_interface.h"
#include "sensor_interface.h"
#include "mock_hardware_interfaces.h"
#include <chrono>
#include <memory>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Mock Weather Radar Sensor for testing
 */
class MockWeatherRadarSensor : public WeatherRadarSensor {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, read, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getName, (), (const, override));
    MOCK_METHOD(std::chrono::steady_clock::time_point, getLastUpdateTime, (), (const, override));
    MOCK_METHOD(std::vector<WeatherCell>, getWeatherCells, (), (const, override));
    MOCK_METHOD(std::string, getRadarMode, (), (const, override));
    MOCK_METHOD(double, getRadarRange, (), (const, override));
    MOCK_METHOD(Degrees, getRadarTilt, (), (const, override));
    MOCK_METHOD(bool, isWeatherHazardOnPath, (double, double), (const, override));
    MOCK_METHOD(int, getMaxIntensityInSector, (double, double, double), (const, override));
};

/**
 * @brief Weather Radar Interface Unit Tests
 * 
 * Tests for the WeatherRadarInterface class covering:
 * - Basic functionality and initialization
 * - Weather threat detection and assessment
 * - Performance monitoring and compliance
 * - Integration with flight control systems
 * - DO-178C DAL B compliance requirements
 */
class WeatherRadarInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        weather_radar_interface_ = std::make_unique<WeatherRadarInterface>("TestWeatherRadar", 2.0);
        mock_sensor_ = std::make_unique<MockWeatherRadarSensor>();
        
        // Setup default mock sensor behavior
        ON_CALL(*mock_sensor_, getName())
            .WillByDefault(::testing::Return("MockWeatherRadarSensor"));
        ON_CALL(*mock_sensor_, isValid())
            .WillByDefault(::testing::Return(true));
        ON_CALL(*mock_sensor_, getLastUpdateTime())
            .WillByDefault(::testing::Return(std::chrono::steady_clock::now()));
        ON_CALL(*mock_sensor_, getRadarMode())
            .WillByDefault(::testing::Return("WEATHER"));
        ON_CALL(*mock_sensor_, getRadarRange())
            .WillByDefault(::testing::Return(160.0));
        ON_CALL(*mock_sensor_, getRadarTilt())
            .WillByDefault(::testing::Return(0.0));
    }
    
    void TearDown() override {
        weather_radar_interface_.reset();
        mock_sensor_.reset();
    }
    
    std::unique_ptr<WeatherRadarInterface> weather_radar_interface_;
    std::unique_ptr<MockWeatherRadarSensor> mock_sensor_;
};

/**
 * @brief Test weather radar interface initialization
 */
TEST_F(WeatherRadarInterfaceTest, TestInitialization) {
    // Test successful initialization
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    
    StatusCode result = weather_radar_interface_->initialize();
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(weather_radar_interface_->isHealthy());
}

/**
 * @brief Test weather radar interface initialization failure
 */
TEST_F(WeatherRadarInterfaceTest, TestInitializationFailure) {
    // Test initialization failure
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::ERROR_SENSOR_FAILURE));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    
    StatusCode result = weather_radar_interface_->initialize();
    EXPECT_EQ(result, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(weather_radar_interface_->isHealthy());
}

/**
 * @brief Test weather threat detection
 */
TEST_F(WeatherRadarInterfaceTest, TestWeatherThreatDetection) {
    // Setup mock sensor with weather cells
    std::vector<WeatherCell> weather_cells;
    WeatherCell cell1;
    cell1.range_nm = 25.0;
    cell1.azimuth_deg = 10.0;
    cell1.elevation_deg = 2.0;
    cell1.intensity_level = 5;  // Heavy weather
    cell1.turbulence_detected = true;
    weather_cells.push_back(cell1);
    
    WeatherCell cell2;
    cell2.range_nm = 45.0;
    cell2.azimuth_deg = -15.0;
    cell2.elevation_deg = 1.0;
    cell2.intensity_level = 3;  // Moderate weather
    cell2.turbulence_detected = false;
    weather_cells.push_back(cell2);
    
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, read())
        .WillRepeatedly(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, getWeatherCells())
        .WillRepeatedly(::testing::Return(weather_cells));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.attitude.yaw = 45.0;
    aircraft_state.airspeed = 250.0;
    
    std::vector<GeoPosition> flight_path;
    GeoPosition pos1;
    pos1.latitude = 40.0;
    pos1.longitude = -74.0;
    pos1.altitude = 35000.0;
    flight_path.push_back(pos1);
    
    // Update weather radar with test data
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify threat detection
    auto threats = weather_radar_interface_->getWeatherThreats();
    EXPECT_EQ(threats.size(), 2);
    
    // Check first threat (heavy weather)
    auto heavy_threat = std::find_if(threats.begin(), threats.end(),
        [](const EnhancedWeatherCell& cell) { return cell.base_cell.intensity_level == 5; });
    EXPECT_NE(heavy_threat, threats.end());
    EXPECT_EQ(heavy_threat->threat_level, WeatherHazardSeverity::HEAVY);
    EXPECT_TRUE(heavy_threat->requires_deviation);
    
    // Check second threat (moderate weather)
    auto moderate_threat = std::find_if(threats.begin(), threats.end(),
        [](const EnhancedWeatherCell& cell) { return cell.base_cell.intensity_level == 3; });
    EXPECT_NE(moderate_threat, threats.end());
    EXPECT_EQ(moderate_threat->threat_level, WeatherHazardSeverity::MODERATE);
}

/**
 * @brief Test weather hazard on flight path detection
 */
TEST_F(WeatherRadarInterfaceTest, TestWeatherHazardOnFlightPath) {
    // Setup mock sensor with weather cell on flight path
    std::vector<WeatherCell> weather_cells;
    WeatherCell cell;
    cell.range_nm = 20.0;
    cell.azimuth_deg = 5.0;  // Close to flight path (within ±10 degrees)
    cell.elevation_deg = 0.0;
    cell.intensity_level = 4;  // Moderate weather
    cell.turbulence_detected = false;
    weather_cells.push_back(cell);
    
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, read())
        .WillRepeatedly(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, getWeatherCells())
        .WillRepeatedly(::testing::Return(weather_cells));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.attitude.yaw = 0.0;  // Heading north
    aircraft_state.airspeed = 250.0;
    
    std::vector<GeoPosition> flight_path;
    GeoPosition pos1;
    pos1.latitude = 40.0;
    pos1.longitude = -74.0;
    pos1.altitude = 35000.0;
    flight_path.push_back(pos1);
    
    // Update weather radar
    weather_radar_interface_->update(aircraft_state, flight_path);
    
    // Test hazard detection
    bool hazard_detected = weather_radar_interface_->isWeatherHazardOnFlightPath(30.0);
    EXPECT_TRUE(hazard_detected);
    
    // Test hazard detection with shorter lookahead
    hazard_detected = weather_radar_interface_->isWeatherHazardOnFlightPath(10.0);
    EXPECT_FALSE(hazard_detected);  // Cell is at 20nm, beyond 10nm lookahead
}

/**
 * @brief Test recommended deviation calculation
 */
TEST_F(WeatherRadarInterfaceTest, TestRecommendedDeviation) {
    // Setup mock sensor with weather cell requiring deviation
    std::vector<WeatherCell> weather_cells;
    WeatherCell cell;
    cell.range_nm = 15.0;
    cell.azimuth_deg = 10.0;  // Right of flight path
    cell.elevation_deg = 0.0;
    cell.intensity_level = 6;  // Extreme weather
    cell.turbulence_detected = true;
    weather_cells.push_back(cell);
    
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, read())
        .WillRepeatedly(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, getWeatherCells())
        .WillRepeatedly(::testing::Return(weather_cells));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.attitude.yaw = 0.0;  // Heading north
    aircraft_state.airspeed = 250.0;
    
    std::vector<GeoPosition> flight_path;
    GeoPosition pos1;
    pos1.latitude = 40.0;
    pos1.longitude = -74.0;
    pos1.altitude = 35000.0;
    flight_path.push_back(pos1);
    
    // Update weather radar
    weather_radar_interface_->update(aircraft_state, flight_path);
    
    // Test deviation recommendation
    auto deviation = weather_radar_interface_->getRecommendedDeviation(0.0, 30.0);
    EXPECT_NE(deviation.first, 0.0);  // Should recommend a different heading
    EXPECT_GT(deviation.second, 0.0);  // Should recommend a deviation distance
    
    // Verify deviation is away from the weather cell
    // Cell is at +10 degrees, so deviation should be to the left (negative)
    EXPECT_LT(deviation.first, 0.0);
}

/**
 * @brief Test performance metrics and DO-178C compliance
 */
TEST_F(WeatherRadarInterfaceTest, TestPerformanceMetricsCompliance) {
    // Setup mock sensor for performance testing
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, read())
        .WillRepeatedly(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, getWeatherCells())
        .WillRepeatedly(::testing::Return(std::vector<WeatherCell>()));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    aircraft_state.altitude = 35000.0;
    aircraft_state.attitude.yaw = 0.0;
    aircraft_state.airspeed = 250.0;
    
    std::vector<GeoPosition> flight_path;
    
    // Perform multiple updates to generate performance metrics
    for (int i = 0; i < 10; ++i) {
        weather_radar_interface_->update(aircraft_state, flight_path);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Get performance metrics
    auto metrics = weather_radar_interface_->getPerformanceMetrics();
    
    // Verify DO-178C compliance requirements
    EXPECT_LE(metrics.scan_completion_time_ms, WeatherRadarInterface::MAX_SCAN_TIME_MS);
    EXPECT_LE(metrics.threat_assessment_time_ms, WeatherRadarInterface::MAX_THREAT_ASSESSMENT_TIME_MS);
    EXPECT_LE(metrics.data_latency_ms, WeatherRadarInterface::MAX_DATA_LATENCY_MS);
    EXPECT_GE(metrics.detection_range_nm, WeatherRadarInterface::MIN_DETECTION_RANGE_NM);
    EXPECT_GT(metrics.total_scans, 0);
    
    // Test timing compliance
    EXPECT_TRUE(weather_radar_interface_->checkTimingCompliance());
    
    // Test performance requirements validation
    EXPECT_TRUE(weather_radar_interface_->validatePerformanceRequirements());
}

/**
 * @brief Test weather radar mode changes
 */
TEST_F(WeatherRadarInterfaceTest, TestWeatherRadarModes) {
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Test mode changes
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::WEATHER);
    
    StatusCode result = weather_radar_interface_->setMode(WeatherRadarMode::TURBULENCE);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::TURBULENCE);
    
    result = weather_radar_interface_->setMode(WeatherRadarMode::WINDSHEAR);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::WINDSHEAR);
    
    result = weather_radar_interface_->setMode(WeatherRadarMode::STANDBY);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(weather_radar_interface_->getCurrentMode(), WeatherRadarMode::STANDBY);
}

/**
 * @brief Test scan configuration
 */
TEST_F(WeatherRadarInterfaceTest, TestScanConfiguration) {
    weather_radar_interface_->initialize();
    
    // Test default scan configuration
    auto config = weather_radar_interface_->getScanConfig();
    EXPECT_EQ(config.range_nm, 160.0);
    EXPECT_EQ(config.tilt_angle, 0.0);
    EXPECT_EQ(config.mode, WeatherRadarMode::WEATHER);
    
    // Test custom scan configuration
    WeatherRadarScanConfig new_config;
    new_config.range_nm = 80.0;
    new_config.tilt_angle = 5.0;
    new_config.azimuth_start = -60.0;
    new_config.azimuth_end = 60.0;
    new_config.mode = WeatherRadarMode::TURBULENCE;
    
    StatusCode result = weather_radar_interface_->setScanConfig(new_config);
    EXPECT_EQ(result, StatusCode::OK);
    
    auto updated_config = weather_radar_interface_->getScanConfig();
    EXPECT_EQ(updated_config.range_nm, 80.0);
    EXPECT_EQ(updated_config.tilt_angle, 5.0);
    EXPECT_EQ(updated_config.azimuth_start, -60.0);
    EXPECT_EQ(updated_config.azimuth_end, 60.0);
    EXPECT_EQ(updated_config.mode, WeatherRadarMode::TURBULENCE);
}

/**
 * @brief Test built-in test (BIT) functionality
 */
TEST_F(WeatherRadarInterfaceTest, TestBuiltInTest) {
    // Test with healthy sensor
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, isValid())
        .WillRepeatedly(::testing::Return(true));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    bool bit_result = weather_radar_interface_->runBuiltInTest();
    EXPECT_TRUE(bit_result);
    EXPECT_EQ(weather_radar_interface_->getFaultStatus(), 0);
}

/**
 * @brief Test fault detection and health monitoring
 */
TEST_F(WeatherRadarInterfaceTest, TestFaultDetectionHealthMonitoring) {
    // Test with faulty sensor
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, isValid())
        .WillRepeatedly(::testing::Return(false));  // Simulate sensor failure
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    std::vector<GeoPosition> flight_path;
    
    // Update should detect sensor failure
    StatusCode result = weather_radar_interface_->update(aircraft_state, flight_path);
    EXPECT_EQ(result, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(weather_radar_interface_->isHealthy());
    
    // Check fault status
    uint32_t fault_status = weather_radar_interface_->getFaultStatus();
    EXPECT_NE(fault_status, 0);
    
    // Check operational status
    std::string status = weather_radar_interface_->getOperationalStatus();
    EXPECT_NE(status, "HEALTHY");
}

/**
 * @brief Test maximum intensity in sector calculation
 */
TEST_F(WeatherRadarInterfaceTest, TestMaxIntensityInSector) {
    // Setup mock sensor with multiple weather cells
    std::vector<WeatherCell> weather_cells;
    
    // Cell 1: In sector, intensity 4
    WeatherCell cell1;
    cell1.range_nm = 30.0;
    cell1.azimuth_deg = 10.0;
    cell1.intensity_level = 4;
    weather_cells.push_back(cell1);
    
    // Cell 2: In sector, intensity 6
    WeatherCell cell2;
    cell2.range_nm = 25.0;
    cell2.azimuth_deg = 15.0;
    cell2.intensity_level = 6;
    weather_cells.push_back(cell2);
    
    // Cell 3: Out of sector, intensity 7
    WeatherCell cell3;
    cell3.range_nm = 20.0;
    cell3.azimuth_deg = 45.0;
    cell3.intensity_level = 7;
    weather_cells.push_back(cell3);
    
    EXPECT_CALL(*mock_sensor_, initialize())
        .WillOnce(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, read())
        .WillRepeatedly(::testing::Return(StatusCode::OK));
    EXPECT_CALL(*mock_sensor_, getWeatherCells())
        .WillRepeatedly(::testing::Return(weather_cells));
    
    weather_radar_interface_->addWeatherRadarSensor(std::move(mock_sensor_));
    weather_radar_interface_->initialize();
    
    // Create test aircraft state and flight path
    AircraftState aircraft_state;
    std::vector<GeoPosition> flight_path;
    
    // Update weather radar
    weather_radar_interface_->update(aircraft_state, flight_path);
    
    // Test maximum intensity in sector (center: 12.5°, width: 10°, range: 50nm)
    auto max_intensity = weather_radar_interface_->getMaxIntensityInSector(12.5, 10.0, 50.0);
    EXPECT_EQ(max_intensity, WeatherHazardSeverity::EXTREME);  // Should find cell with intensity 6
    
    // Test maximum intensity in smaller sector that excludes cell2
    max_intensity = weather_radar_interface_->getMaxIntensityInSector(10.0, 5.0, 50.0);
    EXPECT_EQ(max_intensity, WeatherHazardSeverity::MODERATE);  // Should find cell with intensity 4
}

} // namespace test
} // namespace ap