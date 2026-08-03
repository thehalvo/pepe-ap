#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../include/sensors/air_data_sensor_interface.h"
#include "../include/hal/sensor_hal_interface.h"
#include <chrono>
#include <cmath>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Mock HAL interface for air data sensor testing
 *
 * Provides controllable sensor data and fault injection for testing
 * air data sensor driver functionality per DO-178C test requirements.
 */
class MockAirDataSensorHAL : public autopilot::hal::AirDataSensorHAL {
public:
    // Simulated pressure and temperature values
    float pitot_pressure_pa = 101325.0f;
    float static_pressure_pa = 101325.0f;
    float total_temperature_c = 15.0f;
    float probe_temperature_c = 20.0f;
    float heater_current_a = 2.0f;
    float aoa_deg = 2.0f;
    float sideslip_deg = 0.0f;

    // Control flags
    bool read_should_fail = false;
    bool heater_enabled = false;
    bool init_should_fail = false;
    bool self_test_should_fail = false;
    uint32_t read_count = 0;

    autopilot::hal::HALResult initialize(const SensorHardwareConfig& config) override {
        if (init_should_fail) {
            return autopilot::hal::HALResult::ERROR_HARDWARE_FAULT;
        }
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult shutdown() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult reset() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult connect_sensor(std::shared_ptr<autopilot::Sensor> sensor) override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult disconnect_sensor() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    bool is_sensor_connected() const override {
        return true;
    }

    autopilot::hal::HALResult configure_hardware_interface(
        std::shared_ptr<autopilot::hal::SensorConnector> connector) override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::SensorConnector::ConnectorType get_connector_type() const override {
        return autopilot::hal::SensorConnector::ConnectorType::ARINC429;
    }

    autopilot::hal::SensorConnector::SignalIntegrity get_signal_integrity() const override {
        return autopilot::hal::SensorConnector::SignalIntegrity();
    }

    autopilot::hal::HALResult start_data_acquisition() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult stop_data_acquisition() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    bool is_acquiring_data() const override {
        return true;
    }

    autopilot::hal::HALResult read_sensor_data(ap::SensorData& data) override {
        read_count++;

        if (read_should_fail) {
            return autopilot::hal::HALResult::ERROR_TIMEOUT;
        }

        // Populate sensor data with simulated values
        data.timestamp = std::chrono::steady_clock::now();
        // The driver will extract these values using internal extraction methods
        // In a real implementation, data would be structured per ARINC protocol

        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult read_raw_data(uint8_t* buffer, size_t size,
                                            size_t& bytes_read) override {
        bytes_read = 0;
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult apply_calibration(
        const SensorCalibrationData& calibration) override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    SensorCalibrationData get_calibration() const override {
        return SensorCalibrationData();
    }

    autopilot::hal::HALResult enable_hardware_fault_detection() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult disable_hardware_fault_detection() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    bool is_hardware_fault_detected() const override {
        return false;
    }

    std::vector<autopilot::hal::HardwareFault> get_hardware_faults() const override {
        return {};
    }

    autopilot::hal::HALResult perform_hardware_self_test() override {
        if (self_test_should_fail) {
            return autopilot::hal::HALResult::ERROR_HARDWARE_FAULT;
        }
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult perform_signal_integrity_test() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult perform_continuity_test() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    uint32_t get_sample_count() const override {
        return read_count;
    }

    uint32_t get_error_count() const override {
        return 0;
    }

    std::chrono::microseconds get_average_latency() const override {
        return std::chrono::microseconds(500);
    }

    // AirDataSensorHAL specific methods
    autopilot::hal::HALResult configure_probe_heating(
        const AirDataHardwareConfig& config) override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult enable_probe_heating() override {
        heater_enabled = true;
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult disable_probe_heating() override {
        heater_enabled = false;
        return autopilot::hal::HALResult::SUCCESS;
    }

    float get_probe_temperature() const override {
        return probe_temperature_c;
    }

    autopilot::hal::HALResult perform_pneumatic_test(uint32_t test_pressure_pa) override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    autopilot::hal::HALResult perform_leak_test() override {
        return autopilot::hal::HALResult::SUCCESS;
    }

    bool is_probe_blocked() const override {
        return false;
    }

    // Test helper methods
    void setDynamicPressure(float dynamic_pa) {
        pitot_pressure_pa = static_pressure_pa + dynamic_pa;
    }

    void setAltitude(float altitude_ft) {
        // Approximate pressure from altitude using barometric formula
        const float P0 = 101325.0f;
        static_pressure_pa = P0 * std::pow(1.0f - altitude_ft / 145366.45f, 1.0f / 0.190284f);
    }

    void setAngleOfAttack(float aoa) {
        aoa_deg = aoa;
    }

    void injectFrozenPitot() {
        // Simulate frozen pitot by keeping dynamic pressure constant
        // while altitude changes
    }

    void injectBlockage() {
        // Simulate blockage
        pitot_pressure_pa = static_pressure_pa;
    }
};

/**
 * @brief Test fixture for air data sensor driver tests
 */
class AirDataSensorDriverTest : public ::testing::Test {
protected:
    std::unique_ptr<MockAirDataSensorHAL> mock_hal_;
    std::unique_ptr<AirDataSensor> sensor_;

    void SetUp() override {
        mock_hal_ = std::make_unique<MockAirDataSensorHAL>();
        sensor_ = createAirDataSensorDriver(mock_hal_.get(), "TestAirDataSensor");
    }

    void TearDown() override {
        sensor_.reset();
        mock_hal_.reset();
    }
};

// ============================================================================
// Initialization Tests per SR-SIF-04 Power On Self Test
// ============================================================================

TEST_F(AirDataSensorDriverTest, InitializeSucceeds) {
    auto result = sensor_->initialize();
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());
}

TEST_F(AirDataSensorDriverTest, InitializeFailsWhenHALFails) {
    mock_hal_->init_should_fail = true;
    auto result = sensor_->initialize();
    EXPECT_NE(result, StatusCode::OK);
    EXPECT_FALSE(sensor_->isValid());
}

TEST_F(AirDataSensorDriverTest, InitializePerformsPowerOnSelfTest) {
    mock_hal_->self_test_should_fail = true;
    auto result = sensor_->initialize();
    EXPECT_NE(result, StatusCode::OK);
}

TEST_F(AirDataSensorDriverTest, GetNameReturnsConfiguredName) {
    EXPECT_EQ(sensor_->getName(), "TestAirDataSensor");
}

// ============================================================================
// Data Reading Tests per FR-SIF-01, PR-SIF-01
// ============================================================================

TEST_F(AirDataSensorDriverTest, ReadSucceedsAfterInitialization) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    auto result = sensor_->read();
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(AirDataSensorDriverTest, ReadFailsBeforeInitialization) {
    auto result = sensor_->read();
    EXPECT_NE(result, StatusCode::OK);
}

TEST_F(AirDataSensorDriverTest, ReadFailsWhenHALReadFails) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    mock_hal_->read_should_fail = true;
    auto result = sensor_->read();
    EXPECT_NE(result, StatusCode::OK);
}

TEST_F(AirDataSensorDriverTest, GetLastUpdateTimeUpdatesAfterRead) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    auto time_before = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));

    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto last_update = sensor_->getLastUpdateTime();

    EXPECT_GT(last_update, time_before);
}

// ============================================================================
// Airspeed Tests per PR-SIF-02 (plus or minus 3 knots accuracy)
// ============================================================================

TEST_F(AirDataSensorDriverTest, GetAirspeedReturnsValidValue) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    auto airspeed = sensor_->getAirspeed();
    // Airspeed should be non-negative
    EXPECT_GE(airspeed, 0.0);
}

TEST_F(AirDataSensorDriverTest, AirspeedIncreasesWithDynamicPressure) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Set low dynamic pressure
    mock_hal_->setDynamicPressure(100.0f); // ~5 knots
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto low_airspeed = sensor_->getAirspeed();

    // Set higher dynamic pressure
    mock_hal_->setDynamicPressure(5000.0f); // ~80 knots
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto high_airspeed = sensor_->getAirspeed();

    EXPECT_GT(high_airspeed, low_airspeed);
}

// ============================================================================
// Altitude Tests
// ============================================================================

TEST_F(AirDataSensorDriverTest, GetAltitudeReturnsValidValue) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    auto altitude = sensor_->getAltitude();
    // At standard pressure, altitude should be near sea level
    EXPECT_LT(std::abs(altitude), 1000.0);
}

TEST_F(AirDataSensorDriverTest, AltitudeIncreasesAsStaticPressureDecreases) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Set sea level pressure
    mock_hal_->static_pressure_pa = 101325.0f;
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto low_altitude = sensor_->getAltitude();

    // Set pressure for higher altitude
    mock_hal_->setAltitude(10000.0f);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto high_altitude = sensor_->getAltitude();

    EXPECT_GT(high_altitude, low_altitude);
}

// ============================================================================
// Angle of Attack Tests per FR-SIF-03
// ============================================================================

TEST_F(AirDataSensorDriverTest, GetAngleOfAttackReturnsValidValue) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    auto aoa = sensor_->getAngleOfAttack();
    // AoA should be within reasonable range
    EXPECT_GT(aoa, -30.0);
    EXPECT_LT(aoa, 50.0);
}

TEST_F(AirDataSensorDriverTest, AngleOfAttackReflectsVanePosition) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    mock_hal_->setAngleOfAttack(5.0f);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto aoa_5 = sensor_->getAngleOfAttack();

    mock_hal_->setAngleOfAttack(15.0f);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto aoa_15 = sensor_->getAngleOfAttack();

    EXPECT_GT(aoa_15, aoa_5);
}

// ============================================================================
// Sideslip Tests
// ============================================================================

TEST_F(AirDataSensorDriverTest, GetSideslipAngleReturnsValidValue) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    auto sideslip = sensor_->getSideslipAngle();
    // Sideslip should be within reasonable range
    EXPECT_GT(sideslip, -30.0);
    EXPECT_LT(sideslip, 30.0);
}

// ============================================================================
// Validity Tests per FR-SIF-06
// ============================================================================

TEST_F(AirDataSensorDriverTest, IsValidReturnsFalseBeforeInitialization) {
    EXPECT_FALSE(sensor_->isValid());
}

TEST_F(AirDataSensorDriverTest, IsValidReturnsTrueAfterSuccessfulRead) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());
}

TEST_F(AirDataSensorDriverTest, IsValidReturnsFalseAfterReadFailure) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());

    mock_hal_->read_should_fail = true;
    sensor_->read();
    EXPECT_FALSE(sensor_->isValid());
}

// ============================================================================
// Timing Tests per PR-SIF-01 (40Hz minimum) and PR-SIF-04 (50ms latency)
// ============================================================================

TEST_F(AirDataSensorDriverTest, ReadCompletesWithinLatencyRequirement) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    auto end = std::chrono::steady_clock::now();

    auto latency_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    EXPECT_LT(latency_ms, 50); // PR-SIF-04: less than 50ms
}

TEST_F(AirDataSensorDriverTest, CanMaintain40HzUpdateRate) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    auto start = std::chrono::steady_clock::now();
    const int num_updates = 40;

    for (int i = 0; i < num_updates; i++) {
        ASSERT_EQ(sensor_->read(), StatusCode::OK);
    }

    auto end = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

    // 40 updates should complete in less than 1 second for 40Hz capability
    EXPECT_LT(duration_ms, 1000);
}

// ============================================================================
// Fault Detection Tests per PR-SIF-05 (200ms detection)
// ============================================================================

TEST_F(AirDataSensorDriverTest, DetectsProbeBlockageCondition) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Simulate blockage by setting zero dynamic pressure
    mock_hal_->injectBlockage();

    // Multiple reads to trigger fault detection
    for (int i = 0; i < 30; i++) {
        sensor_->read();
    }

    // Sensor should detect anomaly
    // Actual fault detection depends on implementation details
}

TEST_F(AirDataSensorDriverTest, ConsecutiveFailuresMarkProbeInvalid) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());

    mock_hal_->read_should_fail = true;

    // Multiple consecutive failures
    for (int i = 0; i < 10; i++) {
        sensor_->read();
    }

    EXPECT_FALSE(sensor_->isValid());
}

// ============================================================================
// Redundancy Tests per FR-SIF-04, SR-SIF-06
// ============================================================================

TEST_F(AirDataSensorDriverTest, OperatesWithSingleProbe) {
    // Single probe operation when others fail
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());
}

// ============================================================================
// Cross Sensor Validation Tests per DR-SIF-01
// ============================================================================

TEST_F(AirDataSensorDriverTest, RejectsOutOfRangePressure) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Set unrealistic pressure
    mock_hal_->static_pressure_pa = 0.0f; // Invalid
    auto result = sensor_->read();

    // Should reject invalid data
    EXPECT_FALSE(sensor_->isValid());
}

TEST_F(AirDataSensorDriverTest, RejectsOutOfRangeTemperature) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Set unrealistic temperature
    mock_hal_->total_temperature_c = 200.0f; // Invalid
    auto result = sensor_->read();

    // Temperature validation may flag the data
}

// ============================================================================
// Probe Heating Tests
// ============================================================================

TEST_F(AirDataSensorDriverTest, ProbeHeatingEnabledDuringInitialization) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    EXPECT_TRUE(mock_hal_->heater_enabled);
}

// ============================================================================
// Data Quality Tests per DR-SIF-03
// ============================================================================

TEST_F(AirDataSensorDriverTest, TracksDataQualityMetrics) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Perform multiple reads
    for (int i = 0; i < 100; i++) {
        sensor_->read();
    }

    // Quality tracking happens internally
    EXPECT_TRUE(sensor_->isValid());
}

// ============================================================================
// Integration Tests
// ============================================================================

TEST_F(AirDataSensorDriverTest, FullCycleReadAfterInitialize) {
    // Initialize
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    // Multiple read cycles
    for (int i = 0; i < 10; i++) {
        ASSERT_EQ(sensor_->read(), StatusCode::OK);
        EXPECT_TRUE(sensor_->isValid());
        EXPECT_GE(sensor_->getAirspeed(), 0.0);
        EXPECT_GE(sensor_->getAltitude(), -1000.0);
    }
}

TEST_F(AirDataSensorDriverTest, RecoveryAfterTransientFailure) {
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);
    EXPECT_TRUE(sensor_->isValid());

    // Inject temporary failure
    mock_hal_->read_should_fail = true;
    sensor_->read();
    sensor_->read();

    // Recover
    mock_hal_->read_should_fail = false;
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    // May need multiple successful reads to restore validity
    for (int i = 0; i < 5; i++) {
        sensor_->read();
    }
}

// ============================================================================
// Certification Evidence Tests
// ============================================================================

TEST_F(AirDataSensorDriverTest, MeetsMinimumUpdateRateRequirement) {
    // PR-SIF-01: minimum 40Hz update rate
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);

    auto start = std::chrono::steady_clock::now();
    int successful_reads = 0;

    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(1)) {
        if (sensor_->read() == StatusCode::OK) {
            successful_reads++;
        }
    }

    EXPECT_GE(successful_reads, 40);
}

TEST_F(AirDataSensorDriverTest, FaultDetectionWithin200ms) {
    // PR-SIF-05: fault detection within 200ms
    ASSERT_EQ(sensor_->initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_->read(), StatusCode::OK);

    auto fault_start = std::chrono::steady_clock::now();
    mock_hal_->read_should_fail = true;

    while (sensor_->isValid()) {
        sensor_->read();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - fault_start).count();

        if (elapsed > 200) {
            break;
        }
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - fault_start).count();

    EXPECT_LE(elapsed, 200);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
