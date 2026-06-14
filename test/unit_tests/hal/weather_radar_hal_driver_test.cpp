// Weather Radar Hardware Drivers Unit Tests
// Tests FR-SIF-01 through FR-SIF-08, SR-SIF-01 through SR-SIF-07 requirements
// DO-178C DAL B verification tests for production hardware drivers
//
// Per VR-SIF-01: HIL testing for sensor drift, spikes, and dropouts
// Per VR-SIF-02: Decision coverage for error handling and fallback paths
// Per VR-SIF-03: Acceptance testing for fused data within tolerances
// Per VR-SIF-04: Testing sensor fusion under GPS-denied conditions

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>
#include <array>
#include <cstring>

#include "hal/weather_radar_hal_driver.h"
#include "hal/hal_types.h"
#include "ap_types.h"

using namespace autopilot::hal;
using namespace testing;

// Test fixture for CollinsWXR2100Driver tests
class CollinsWXR2100DriverTest : public ::testing::Test {
protected:
    static constexpr size_t REGISTER_SPACE_SIZE = 0x1000;

    void SetUp() override {
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] =
            wxr2100::STATUS_READY | wxr2100::STATUS_POWER_OK | wxr2100::STATUS_BIT_PASS;

        register_space_[wxr2100::REG_BIT_STATUS / sizeof(uint32_t)] =
            0x80 | wxr2100::STATUS_BIT_PASS;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    WeatherRadarHardwareConfig createConfig() {
        WeatherRadarHardwareConfig config;
        config.radar_type = WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100;
        config.base_address = simulated_base_;
        config.enable_windshear = true;
        config.enable_turbulence = true;
        config.enable_antenna_stabilization = true;
        config.default_range_nm = 160.0;
        config.default_tilt_deg = 0.0;
        return config;
    }

    void simulateWeatherCells(uint32_t count) {
        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_DATA_VALID;
        register_space_[wxr2100::REG_CELL_COUNT / sizeof(uint32_t)] = count;

        for (uint32_t i = 0; i < count && i < wxr2100::MAX_CELLS_PER_SCAN; i++) {
            uint32_t offset = (wxr2100::REG_RETURN_DATA_BASE + (i * 0x20)) / sizeof(uint32_t);

            register_space_[offset + 0] = static_cast<uint32_t>((50.0 + i * 10.0) * 10.0);
            register_space_[offset + 1] = static_cast<uint32_t>((i * 15.0 - 30.0) * 100.0);
            register_space_[offset + 2] = static_cast<uint32_t>((i * 2.0) * 100.0);
            register_space_[offset + 3] = std::min(static_cast<uint32_t>(i + 2), 7u);
            register_space_[offset + 4] = 35000 + i * 1000;
            register_space_[offset + 5] = 20000 + i * 500;
            register_space_[offset + 6] = (i % 3 == 0) ? 1 : 0;
        }
    }

    void simulateWindshear(double range, double azimuth, double intensity) {
        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_WINDSHEAR_DET;
        register_space_[wxr2100::REG_WINDSHEAR_RANGE / sizeof(uint32_t)] =
            static_cast<uint32_t>(range * 10.0);
        register_space_[wxr2100::REG_WINDSHEAR_AZIMUTH / sizeof(uint32_t)] =
            static_cast<uint32_t>(azimuth * 100.0);
        register_space_[wxr2100::REG_WINDSHEAR_INTENSITY / sizeof(uint32_t)] =
            static_cast<uint32_t>(intensity * 100.0);
    }

    void simulateFault(uint32_t fault_bits) {
        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= fault_bits;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// Test fixture for HoneywellRDR4000Driver tests
class HoneywellRDR4000DriverTest : public ::testing::Test {
protected:
    static constexpr size_t REGISTER_SPACE_SIZE = 0x5000;

    void SetUp() override {
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        register_space_[rdr4000::REG_HARDWARE_ID / sizeof(uint32_t)] = 0x48570001;
        register_space_[rdr4000::REG_FIRMWARE_VERSION / sizeof(uint32_t)] = 0x00030200;

        register_space_[(rdr4000::REG_SYSTEM_STATUS + 0x80) / sizeof(uint32_t)] = 0x81;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    WeatherRadarHardwareConfig createConfig() {
        WeatherRadarHardwareConfig config;
        config.radar_type = WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000;
        config.base_address = simulated_base_;
        config.enable_windshear = true;
        config.enable_multiscan = true;
        config.default_range_nm = 160.0;
        config.default_tilt_deg = 0.0;
        return config;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// Test fixture for WeatherRadarHardwareDriver tests
class WeatherRadarHardwareDriverTest : public ::testing::Test {
protected:
    static constexpr size_t REGISTER_SPACE_SIZE = 0x1000;

    void SetUp() override {
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] =
            wxr2100::STATUS_READY | wxr2100::STATUS_POWER_OK | wxr2100::STATUS_BIT_PASS;
        register_space_[wxr2100::REG_BIT_STATUS / sizeof(uint32_t)] =
            0x80 | wxr2100::STATUS_BIT_PASS;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    void simulateWeatherCells(uint32_t count) {
        register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_DATA_VALID;
        register_space_[wxr2100::REG_CELL_COUNT / sizeof(uint32_t)] = count;

        for (uint32_t i = 0; i < count && i < 10; i++) {
            uint32_t offset = (wxr2100::REG_RETURN_DATA_BASE + (i * 0x20)) / sizeof(uint32_t);
            register_space_[offset + 0] = static_cast<uint32_t>((30.0 + i * 10.0) * 10.0);
            register_space_[offset + 1] = static_cast<uint32_t>((i * 10.0 - 20.0) * 100.0);
            register_space_[offset + 2] = static_cast<uint32_t>((5.0) * 100.0);
            register_space_[offset + 3] = std::min(static_cast<uint32_t>(i + 1), 7u);
            register_space_[offset + 4] = 30000;
            register_space_[offset + 5] = 15000;
            register_space_[offset + 6] = 0;
        }
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// CollinsWXR2100Driver Tests

TEST_F(CollinsWXR2100DriverTest, InitializationSuccess) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();

    auto result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(driver.getState(), HALState::READY);
}

TEST_F(CollinsWXR2100DriverTest, InitializationFailsWithoutPower) {
    register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] &= ~wxr2100::STATUS_POWER_OK;

    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();

    auto result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::ERROR_POWER_FAULT);
    EXPECT_EQ(driver.getState(), HALState::ERROR);
}

TEST_F(CollinsWXR2100DriverTest, SetModeChangesRadarMode) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.setMode(wxr2100::MODE_TURBULENCE);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(driver.getMode(), wxr2100::MODE_TURBULENCE);
}

TEST_F(CollinsWXR2100DriverTest, SetModeFailsWithInvalidMode) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.setMode(99);
    EXPECT_EQ(result, HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(CollinsWXR2100DriverTest, SetRangeWithinValidBounds) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.setRange(80.0);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_DOUBLE_EQ(driver.getRange(), 80.0);
}

TEST_F(CollinsWXR2100DriverTest, SetRangeFailsOutOfBounds) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    EXPECT_EQ(driver.setRange(0.0), HALResult::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driver.setRange(500.0), HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(CollinsWXR2100DriverTest, SetTiltWithinValidBounds) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.setTilt(-5.0);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_DOUBLE_EQ(driver.getTilt(), -5.0);
}

TEST_F(CollinsWXR2100DriverTest, SetTiltFailsOutOfBounds) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    EXPECT_EQ(driver.setTilt(-20.0), HALResult::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driver.setTilt(20.0), HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(CollinsWXR2100DriverTest, StartAndStopScan) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.startScan();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_TRUE(driver.isScanActive());
    EXPECT_EQ(driver.getState(), HALState::ACTIVE);

    result = driver.stopScan();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(driver.isScanActive());
    EXPECT_EQ(driver.getState(), HALState::READY);
}

TEST_F(CollinsWXR2100DriverTest, ReadWeatherCellsReturnsValidData) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);
    driver.startScan();

    simulateWeatherCells(5);

    std::vector<ap::WeatherCell> cells;
    auto result = driver.readWeatherCells(cells);

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(cells.size(), 5u);

    EXPECT_GE(cells[0].range_nm, 0.0);
    EXPECT_LE(cells[0].range_nm, 320.0);
    EXPECT_GE(cells[0].intensity_level, 0);
    EXPECT_LE(cells[0].intensity_level, 7);
}

TEST_F(CollinsWXR2100DriverTest, ReadWeatherCellsFailsWithoutScan) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    std::vector<ap::WeatherCell> cells;
    auto result = driver.readWeatherCells(cells);

    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(CollinsWXR2100DriverTest, WindshearDetection) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);
    driver.startScan();

    simulateWindshear(3.0, 5.0, 0.75);

    double range, azimuth, intensity;
    auto result = driver.getWindshearData(range, azimuth, intensity);

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_NEAR(range, 3.0, 0.1);
    EXPECT_NEAR(azimuth, 5.0, 0.1);
    EXPECT_NEAR(intensity, 0.75, 0.01);
}

TEST_F(CollinsWXR2100DriverTest, BuiltInTestPasses) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    EXPECT_TRUE(driver.isBITPassed());

    auto result = driver.performContinuousBIT();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(CollinsWXR2100DriverTest, DiagnosticsTracking) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);
    driver.startScan();

    simulateWeatherCells(3);

    std::vector<ap::WeatherCell> cells;
    driver.readWeatherCells(cells);
    driver.readWeatherCells(cells);
    driver.readWeatherCells(cells);

    auto diagnostics = driver.getDiagnostics();
    EXPECT_EQ(diagnostics.total_scans_completed, 3u);
    EXPECT_TRUE(diagnostics.power_on_bit_passed);
}

TEST_F(CollinsWXR2100DriverTest, EnableMultiScan) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.enableMultiScan(true);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(CollinsWXR2100DriverTest, EnableAntennaStabilization) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.enableAntennaStabilization(true);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(CollinsWXR2100DriverTest, Shutdown) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);
    driver.startScan();

    auto result = driver.shutdown();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(driver.getState(), HALState::SHUTDOWN);
    EXPECT_FALSE(driver.isScanActive());
}

TEST_F(CollinsWXR2100DriverTest, Reset) {
    CollinsWXR2100Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.reset();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(driver.getState(), HALState::UNINITIALIZED);
}

// HoneywellRDR4000Driver Tests

TEST_F(HoneywellRDR4000DriverTest, InitializationSuccess) {
    HoneywellRDR4000Driver driver(simulated_base_);
    auto config = createConfig();

    auto result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(driver.getState(), HALState::READY);
}

TEST_F(HoneywellRDR4000DriverTest, InitializationFailsWithWrongHardwareId) {
    register_space_[rdr4000::REG_HARDWARE_ID / sizeof(uint32_t)] = 0x00000000;

    HoneywellRDR4000Driver driver(simulated_base_);
    auto config = createConfig();

    auto result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::ERROR_HARDWARE_FAULT);
}

TEST_F(HoneywellRDR4000DriverTest, SetRangeAndTilt) {
    HoneywellRDR4000Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    EXPECT_EQ(driver.setRange(100.0), HALResult::SUCCESS);
    EXPECT_DOUBLE_EQ(driver.getRange(), 100.0);

    EXPECT_EQ(driver.setTilt(10.0), HALResult::SUCCESS);
    EXPECT_DOUBLE_EQ(driver.getTilt(), 10.0);
}

TEST_F(HoneywellRDR4000DriverTest, Enable3DMode) {
    HoneywellRDR4000Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.enable3DMode(true);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoneywellRDR4000DriverTest, EnablePredictiveMode) {
    HoneywellRDR4000Driver driver(simulated_base_);
    auto config = createConfig();
    driver.initialize(config);

    auto result = driver.enablePredictiveMode(true);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

// WeatherRadarHardwareDriver Tests (Sensor Interface)

TEST_F(WeatherRadarHardwareDriverTest, InitializationAndRead) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");

    EXPECT_NE(driver, nullptr);

    auto result = driver->initialize();
    EXPECT_EQ(result, ap::StatusCode::OK);
    EXPECT_TRUE(driver->isValid());
    EXPECT_EQ(driver->getName(), "TestRadar");
}

TEST_F(WeatherRadarHardwareDriverTest, ReadWeatherData) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    simulateWeatherCells(5);

    auto result = driver->read();
    EXPECT_EQ(result, ap::StatusCode::OK);

    auto cells = driver->getWeatherCells();
    EXPECT_EQ(cells.size(), 5u);
}

TEST_F(WeatherRadarHardwareDriverTest, GetRadarModeRangeTilt) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    EXPECT_EQ(driver->getRadarMode(), "WEATHER");
    EXPECT_GE(driver->getRadarRange(), 0.0);
    EXPECT_LE(driver->getRadarRange(), 320.0);
    EXPECT_GE(driver->getRadarTilt(), -15.0);
    EXPECT_LE(driver->getRadarTilt(), 15.0);
}

TEST_F(WeatherRadarHardwareDriverTest, SetMode) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    auto result = driver->setMode("TURBULENCE");
    EXPECT_EQ(result, ap::StatusCode::OK);
    EXPECT_EQ(driver->getRadarMode(), "TURBULENCE");
}

TEST_F(WeatherRadarHardwareDriverTest, SetRange) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    auto result = driver->setRange(80.0);
    EXPECT_EQ(result, ap::StatusCode::OK);
    EXPECT_DOUBLE_EQ(driver->getRadarRange(), 80.0);
}

TEST_F(WeatherRadarHardwareDriverTest, SetRangeValidation) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    EXPECT_EQ(driver->setRange(1.0), ap::StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driver->setRange(400.0), ap::StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(WeatherRadarHardwareDriverTest, SetTilt) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    auto result = driver->setTilt(-10.0);
    EXPECT_EQ(result, ap::StatusCode::OK);
    EXPECT_DOUBLE_EQ(driver->getRadarTilt(), -10.0);
}

TEST_F(WeatherRadarHardwareDriverTest, SetTiltValidation) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    EXPECT_EQ(driver->setTilt(-20.0), ap::StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driver->setTilt(20.0), ap::StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(WeatherRadarHardwareDriverTest, IsWeatherHazardOnPath) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    simulateWeatherCells(5);
    driver->read();

    EXPECT_FALSE(driver->isWeatherHazardOnPath(90.0, 50.0));
}

TEST_F(WeatherRadarHardwareDriverTest, GetMaxIntensityInSector) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    simulateWeatherCells(5);
    driver->read();

    int intensity = driver->getMaxIntensityInSector(0.0, 60.0, 100.0);
    EXPECT_GE(intensity, 0);
    EXPECT_LE(intensity, 7);
}

TEST_F(WeatherRadarHardwareDriverTest, PerformSelfTest) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    EXPECT_TRUE(driver->isSelfTestPassed());
    EXPECT_TRUE(driver->performContinuousSelfTest());
}

TEST_F(WeatherRadarHardwareDriverTest, GetDiagnostics) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    auto diagnostics = driver->getDiagnostics();
    EXPECT_TRUE(diagnostics.power_on_bit_passed);
}

TEST_F(WeatherRadarHardwareDriverTest, LastUpdateTimeUpdates) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    auto before = driver->getLastUpdateTime();

    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    simulateWeatherCells(3);
    driver->read();

    auto after = driver->getLastUpdateTime();
    EXPECT_GT(after, before);
}

// Factory Tests

TEST(WeatherRadarHALFactoryTest, CreateCollinsDriver) {
    WeatherRadarHardwareConfig config;
    config.radar_type = WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100;
    config.base_address = 0x40000000;

    auto hal = WeatherRadarHALFactory::create(config);
    EXPECT_NE(hal, nullptr);
}

TEST(WeatherRadarHALFactoryTest, CreateHoneywellDriver) {
    WeatherRadarHardwareConfig config;
    config.radar_type = WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000;
    config.base_address = 0x40000000;

    auto hal = WeatherRadarHALFactory::create(config);
    EXPECT_NE(hal, nullptr);
}

TEST(WeatherRadarHALFactoryTest, UnsupportedRadarTypeReturnsNull) {
    WeatherRadarHardwareConfig config;
    config.radar_type = WeatherRadarHardwareConfig::RadarType::SIMULATION;

    auto hal = WeatherRadarHALFactory::create(config);
    EXPECT_EQ(hal, nullptr);
}

TEST(WeatherRadarHALFactoryTest, IsRadarTypeSupported) {
    EXPECT_TRUE(WeatherRadarHALFactory::isRadarTypeSupported(
        WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100));
    EXPECT_TRUE(WeatherRadarHALFactory::isRadarTypeSupported(
        WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000));
    EXPECT_FALSE(WeatherRadarHALFactory::isRadarTypeSupported(
        WeatherRadarHardwareConfig::RadarType::SIMULATION));
}

TEST(WeatherRadarHALFactoryTest, GetSupportedTypes) {
    auto types = WeatherRadarHALFactory::getSupportedTypes();
    EXPECT_GE(types.size(), 2u);
}

// Data Validation Tests per VR-SIF-01

TEST_F(WeatherRadarHardwareDriverTest, DataValidationRejectsInvalidRange) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_DATA_VALID;
    register_space_[wxr2100::REG_CELL_COUNT / sizeof(uint32_t)] = 1;

    uint32_t offset = wxr2100::REG_RETURN_DATA_BASE / sizeof(uint32_t);
    register_space_[offset + 0] = static_cast<uint32_t>(5000.0 * 10.0);
    register_space_[offset + 1] = 0;
    register_space_[offset + 2] = 0;
    register_space_[offset + 3] = 3;
    register_space_[offset + 4] = 30000;
    register_space_[offset + 5] = 15000;
    register_space_[offset + 6] = 0;

    auto result = driver->read();
    EXPECT_EQ(result, ap::StatusCode::ERROR_DATA_INVALID);
}

TEST_F(WeatherRadarHardwareDriverTest, DataValidationRejectsInvalidAzimuth) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_DATA_VALID;
    register_space_[wxr2100::REG_CELL_COUNT / sizeof(uint32_t)] = 1;

    uint32_t offset = wxr2100::REG_RETURN_DATA_BASE / sizeof(uint32_t);
    register_space_[offset + 0] = static_cast<uint32_t>(50.0 * 10.0);
    register_space_[offset + 1] = static_cast<uint32_t>(250.0 * 100.0);
    register_space_[offset + 2] = 0;
    register_space_[offset + 3] = 3;
    register_space_[offset + 4] = 30000;
    register_space_[offset + 5] = 15000;
    register_space_[offset + 6] = 0;

    auto result = driver->read();
    EXPECT_EQ(result, ap::StatusCode::ERROR_DATA_INVALID);
}

TEST_F(WeatherRadarHardwareDriverTest, DataValidationRejectsInvalidAltitude) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    register_space_[wxr2100::REG_STATUS / sizeof(uint32_t)] |= wxr2100::STATUS_DATA_VALID;
    register_space_[wxr2100::REG_CELL_COUNT / sizeof(uint32_t)] = 1;

    uint32_t offset = wxr2100::REG_RETURN_DATA_BASE / sizeof(uint32_t);
    register_space_[offset + 0] = static_cast<uint32_t>(50.0 * 10.0);
    register_space_[offset + 1] = 0;
    register_space_[offset + 2] = 0;
    register_space_[offset + 3] = 3;
    register_space_[offset + 4] = 15000;
    register_space_[offset + 5] = 30000;
    register_space_[offset + 6] = 0;

    auto result = driver->read();
    EXPECT_EQ(result, ap::StatusCode::ERROR_DATA_INVALID);
}

// Timing Performance Tests per PR-SIF-01 and PR-SIF-04

TEST_F(WeatherRadarHardwareDriverTest, ReadLatencyWithinLimits) {
    auto driver = WeatherRadarHardwareDriver::createCollinsWXR2100(
        simulated_base_, "TestRadar");
    driver->initialize();

    simulateWeatherCells(10);

    auto start = std::chrono::high_resolution_clock::now();
    driver->read();
    auto end = std::chrono::high_resolution_clock::now();

    auto latency_ms = std::chrono::duration<double, std::milli>(end - start).count();

    EXPECT_LT(latency_ms, 50.0);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
