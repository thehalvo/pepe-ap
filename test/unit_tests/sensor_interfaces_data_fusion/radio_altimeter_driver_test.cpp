#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../../include/sensors/radio_altimeter_driver.h"
#include "../../../include/hal/arinc_hal_interface.h"
#include "../../../include/hal/arinc429_hardware_drivers.h"
#include "../../../include/arinc_429_interface.h"
#include <chrono>
#include <thread>
#include <vector>
#include <cmath>

namespace ap {
namespace test {

class MockARINC429HAL : public autopilot::hal::ARINC429HAL {
public:
    MOCK_METHOD(autopilot::hal::HALResult, initialize, (const HardwareConfig& config), (override));
    MOCK_METHOD(autopilot::hal::HALResult, shutdown, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, reset, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, configure_transceiver, (const HardwareConfig& config), (override));
    MOCK_METHOD(TransceiverStatus, get_transceiver_status, (), (const, override));
    MOCK_METHOD(autopilot::hal::HALResult, enable_transmitter, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, disable_transmitter, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, enable_receiver, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, disable_receiver, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, write_word, (uint32_t word), (override));
    MOCK_METHOD(autopilot::hal::HALResult, read_word, (uint32_t& word), (override));
    MOCK_METHOD(bool, is_data_available, (), (const, override));
    MOCK_METHOD(autopilot::hal::HALResult, set_label_filter, (uint8_t label, bool enable), (override));
    MOCK_METHOD(autopilot::hal::HALResult, clear_all_filters, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, enable_loopback_mode, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, disable_loopback_mode, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, perform_bit_test, (), (override));
    MOCK_METHOD(autopilot::hal::HALResult, get_rx_timestamp, (std::chrono::microseconds& timestamp), (const, override));
    MOCK_METHOD(autopilot::hal::HALResult, get_signal_quality, (float& quality_percent), (const, override));

    void setRadioAltitudeData(Feet altitude, double rate_fpm) {
        simulated_altitude_ = altitude;
        simulated_rate_ = rate_fpm;
    }

    uint32_t encodeRadioAltitude(Feet altitude) {
        uint32_t data = static_cast<uint32_t>(altitude / 0.125f);
        uint32_t word = arinc429_labels::RADIO_ALTITUDE_BNR;
        word |= (data << 10) & 0x3FFFC00;
        word |= (static_cast<uint32_t>(avionics::ARINC429SSM::NORMAL_OPERATION) << 30);
        return word;
    }

    uint32_t encodeRadioAltitudeRate(double rate) {
        int32_t data = static_cast<int32_t>(rate / 8.0);
        uint32_t word = arinc429_labels::RADIO_ALTITUDE_RATE;
        word |= ((data & 0xFFFFF) << 10);
        word |= (static_cast<uint32_t>(avionics::ARINC429SSM::NORMAL_OPERATION) << 30);
        return word;
    }

    autopilot::hal::HALResult simulatedReadWord(uint32_t& word) {
        static int read_count = 0;
        read_count++;

        if (read_count % 2 == 1) {
            word = encodeRadioAltitude(simulated_altitude_);
        } else {
            word = encodeRadioAltitudeRate(simulated_rate_);
        }
        return autopilot::hal::HALResult::SUCCESS;
    }

private:
    Feet simulated_altitude_ = 500.0;
    double simulated_rate_ = -300.0;
};

class RadioAltimeterDriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_hal_primary_ = std::make_unique<MockARINC429HAL>();
        mock_hal_secondary_ = std::make_unique<MockARINC429HAL>();

        setupDefaultMockBehavior(mock_hal_primary_.get());
        setupDefaultMockBehavior(mock_hal_secondary_.get());
    }

    void setupDefaultMockBehavior(MockARINC429HAL* mock_hal) {
        using namespace ::testing;

        ON_CALL(*mock_hal, initialize(_))
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, shutdown())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, reset())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, enable_receiver())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, disable_receiver())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, set_label_filter(_, _))
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, clear_all_filters())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, perform_bit_test())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, is_data_available())
            .WillByDefault(Return(true));

        autopilot::hal::ARINC429HAL::TransceiverStatus status;
        status.tx_ready = true;
        status.rx_ready = true;
        status.parity_error = false;
        status.framing_error = false;
        status.overflow_error = false;
        ON_CALL(*mock_hal, get_transceiver_status())
            .WillByDefault(Return(status));

        ON_CALL(*mock_hal, read_word(_))
            .WillByDefault(Invoke([mock_hal](uint32_t& word) {
                return mock_hal->simulatedReadWord(word);
            }));
    }

    std::unique_ptr<MockARINC429HAL> mock_hal_primary_;
    std::unique_ptr<MockARINC429HAL> mock_hal_secondary_;
};

TEST_F(RadioAltimeterDriverTest, InitializationSuccess) {
    using namespace ::testing;

    EXPECT_CALL(*mock_hal_primary_, initialize(_)).Times(1);
    EXPECT_CALL(*mock_hal_primary_, clear_all_filters()).Times(1);
    EXPECT_CALL(*mock_hal_primary_, set_label_filter(_, true)).Times(AtLeast(1));
    EXPECT_CALL(*mock_hal_primary_, enable_receiver()).Times(1);
    EXPECT_CALL(*mock_hal_primary_, perform_bit_test()).Times(AtLeast(1));

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");

    auto result = driver.initialize();

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(driver.isValid());
    EXPECT_EQ(driver.getName(), "TestRadAlt");
}

TEST_F(RadioAltimeterDriverTest, StartupChecksTheBoardEvenAfterSuccessfulInitialization) {
    RecordProperty("requirements", "SR-SIF-04");
    using autopilot::hal::HALResult;
    using ::testing::Return;
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);
    ASSERT_TRUE(driver.isValid());
    EXPECT_CALL(*mock_hal_primary_, perform_bit_test())
        .WillOnce(Return(HALResult::SELF_TEST_FAILED))
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_EQ(driver.performHardwareSelfTest(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(driver.performHardwareSelfTest(), StatusCode::OK);
}

TEST_F(RadioAltimeterDriverTest, InitializationFailureWithNullInterface) {
    RadioAltimeterDriver driver(nullptr, "TestRadAlt");

    auto result = driver.initialize();

    EXPECT_EQ(result, StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(driver.isValid());
}

TEST_F(RadioAltimeterDriverTest, InitializationFailureOnHALError) {
    using namespace ::testing;

    EXPECT_CALL(*mock_hal_primary_, initialize(_))
        .WillOnce(Return(autopilot::hal::HALResult::HARDWARE_INIT_ERROR));

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");

    auto result = driver.initialize();

    EXPECT_EQ(result, StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(driver.isValid());
}

TEST_F(RadioAltimeterDriverTest, ReadRadioAltitude) {
    mock_hal_primary_->setRadioAltitudeData(200.0, -500.0);

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    auto result = driver.read();
    EXPECT_EQ(result, StatusCode::OK);

    Feet altitude = driver.getRadioAltitude();
    EXPECT_GE(altitude, 0.0);
    EXPECT_LE(altitude, 2500.0);
}

TEST_F(RadioAltimeterDriverTest, IsInValidRange) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    mock_hal_primary_->setRadioAltitudeData(500.0, 0.0);
    driver.read();

    EXPECT_TRUE(driver.isInValidRange());
}

TEST_F(RadioAltimeterDriverTest, IsOutOfValidRange) {
    using namespace ::testing;

    auto encodeHighAltitude = [](uint32_t& word) {
        uint32_t data = static_cast<uint32_t>(3000.0 / 0.125f);
        word = arinc429_labels::RADIO_ALTITUDE_BNR;
        word |= (data << 10) & 0x3FFFC00;
        word |= (static_cast<uint32_t>(avionics::ARINC429SSM::NORMAL_OPERATION) << 30);
        return autopilot::hal::HALResult::SUCCESS;
    };

    ON_CALL(*mock_hal_primary_, read_word(_))
        .WillByDefault(Invoke(encodeHighAltitude));

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    driver.read();

    EXPECT_FALSE(driver.isInValidRange());
}

TEST_F(RadioAltimeterDriverTest, DecisionHeightDetection) {
    bool callback_called = false;
    Feet callback_altitude = 0.0;
    Feet callback_dh = 0.0;

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    driver.setDecisionHeight(200.0);
    driver.registerDecisionHeightCallback(
        [&](Feet alt, Feet dh) {
            callback_called = true;
            callback_altitude = alt;
            callback_dh = dh;
        });

    mock_hal_primary_->setRadioAltitudeData(250.0, -300.0);
    driver.read();
    EXPECT_FALSE(callback_called);

    mock_hal_primary_->setRadioAltitudeData(195.0, -300.0);
    driver.read();

    EXPECT_TRUE(driver.isAtDecisionHeight(200.0));
}

TEST_F(RadioAltimeterDriverTest, GroundProximityWarning) {
    bool warning_callback_called = false;

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    driver.setGroundProximityThreshold(50.0);
    driver.registerGroundProximityCallback(
        [&](Feet alt, double rate) {
            warning_callback_called = true;
        });

    mock_hal_primary_->setRadioAltitudeData(30.0, -500.0);
    driver.read();

    EXPECT_TRUE(driver.getGroundProximityWarning());
}

TEST_F(RadioAltimeterDriverTest, DualUnitConfiguration) {
    using namespace ::testing;

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");

    auto result = driver.addUnit(mock_hal_secondary_.get());
    EXPECT_EQ(result, StatusCode::OK);

    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    mock_hal_primary_->setRadioAltitudeData(200.0, -300.0);
    mock_hal_secondary_->setRadioAltitudeData(202.0, -298.0);

    driver.read();

    auto computed_data = driver.getComputedData();
    EXPECT_GE(computed_data.num_valid_units, 1);
}

TEST_F(RadioAltimeterDriverTest, UnitCalibrationLoading) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    RadioAltimeterDriver::UnitCalibration calibration;
    calibration.unit_id = 0;
    calibration.altitude_offset_ft = 2.0f;
    calibration.altitude_scale_factor = 1.01f;
    calibration.antenna_height_ft = 8.0f;
    calibration.calibration_certificate_id = "CAL_001";

    auto result = driver.loadCalibration(0, calibration);
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(RadioAltimeterDriverTest, InvalidCalibrationUnitId) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    RadioAltimeterDriver::UnitCalibration calibration;
    calibration.unit_id = 10;

    auto result = driver.loadCalibration(10, calibration);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(RadioAltimeterDriverTest, FaultDetectionSignalLoss) {
    using namespace ::testing;

    bool fault_callback_called = false;
    RadioAltimeterDriver::FailureMode detected_mode;

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    driver.registerFaultCallback(
        [&](RadioAltimeterDriver::FailureMode mode, const std::string& desc) {
            fault_callback_called = true;
            detected_mode = mode;
        });

    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    ON_CALL(*mock_hal_primary_, is_data_available())
        .WillByDefault(Return(false));

    for (int i = 0; i < 10; i++) {
        driver.read();
    }

    EXPECT_NE(driver.getCurrentFailureMode(), RadioAltimeterDriver::FailureMode::NONE);
}

TEST_F(RadioAltimeterDriverTest, PerformanceMetricsTracking) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    for (int i = 0; i < 10; i++) {
        driver.read();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    auto metrics = driver.getPerformanceMetrics();

    EXPECT_GT(metrics.total_updates, 0u);
    EXPECT_GE(metrics.avg_latency_ms, 0.0f);
    EXPECT_LE(metrics.avg_latency_ms, 50.0f);
}

TEST_F(RadioAltimeterDriverTest, ComplianceReportGeneration) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    for (int i = 0; i < 50; i++) {
        driver.read();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    auto report = driver.generateComplianceReport();

    EXPECT_FALSE(report.report_timestamp.empty());
    EXPECT_GE(report.active_units, 1);
}

TEST_F(RadioAltimeterDriverTest, BuiltInTestExecution) {
    using namespace ::testing;

    EXPECT_CALL(*mock_hal_primary_, perform_bit_test())
        .WillRepeatedly(Return(autopilot::hal::HALResult::SUCCESS));

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    bool bit_result = driver.runBuiltInTest();
    EXPECT_TRUE(bit_result);
}

TEST_F(RadioAltimeterDriverTest, BuiltInTestFailure) {
    using namespace ::testing;

    EXPECT_CALL(*mock_hal_primary_, perform_bit_test())
        .Times(AtLeast(1))
        .WillRepeatedly(Return(autopilot::hal::HALResult::BIT_TEST_FAILED));

    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    auto status = driver.getUnitStatus(0);
    EXPECT_FALSE(status.self_test_passed);
}

TEST_F(RadioAltimeterDriverTest, IntegrityMonitoringWithDualUnits) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    driver.addUnit(mock_hal_secondary_.get());
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    mock_hal_primary_->setRadioAltitudeData(200.0, -300.0);
    mock_hal_secondary_->setRadioAltitudeData(201.0, -299.0);

    driver.read();

    auto integrity = driver.getIntegrityStatus();
    EXPECT_TRUE(integrity.integrity_available);
}

TEST_F(RadioAltimeterDriverTest, FaultCounterReset) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    driver.read();

    driver.resetFaultCounters();

    EXPECT_EQ(driver.getCurrentFailureMode(), RadioAltimeterDriver::FailureMode::NONE);
}

TEST_F(RadioAltimeterDriverTest, ConfigurationUpdate) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    RadioAltimeterDriver::DriverConfig new_config;
    new_config.num_units = 2;
    new_config.update_rate_hz = 50;
    new_config.enable_cross_check = true;
    new_config.redundancy_mode = RadioAltimeterDriver::DriverConfig::RedundancyMode::DUAL_WITH_VOTING;

    driver.setConfig(new_config);

    auto retrieved_config = driver.getConfig();
    EXPECT_EQ(retrieved_config.num_units, 2);
    EXPECT_TRUE(retrieved_config.enable_cross_check);
}

TEST_F(RadioAltimeterDriverTest, MeasurementConfidence) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    mock_hal_primary_->setRadioAltitudeData(500.0, 0.0);
    driver.read();

    double confidence = driver.getMeasurementConfidence();
    EXPECT_GE(confidence, 0.0);
    EXPECT_LE(confidence, 1.0);
}

TEST_F(RadioAltimeterDriverTest, AltitudeRateComputation) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    mock_hal_primary_->setRadioAltitudeData(500.0, -600.0);
    driver.read();

    double rate = driver.getRadioAltitudeRate();
    EXPECT_NE(rate, 0.0);
}

TEST_F(RadioAltimeterDriverTest, UnitStatusRetrieval) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    driver.read();

    auto status = driver.getUnitStatus(0);
    EXPECT_EQ(status.unit_id, 0);
}

TEST_F(RadioAltimeterDriverTest, InvalidDecisionHeightSetting) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    auto result = driver.setDecisionHeight(-100.0);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);

    result = driver.setDecisionHeight(3000.0);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(RadioAltimeterDriverTest, ValidDecisionHeightSetting) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    auto result = driver.setDecisionHeight(200.0);
    EXPECT_EQ(result, StatusCode::OK);

    result = driver.setDecisionHeight(50.0);
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(RadioAltimeterDriverTest, GroundProximityThresholdSetting) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");
    ASSERT_EQ(driver.initialize(), StatusCode::OK);

    auto result = driver.setGroundProximityThreshold(100.0);
    EXPECT_EQ(result, StatusCode::OK);

    result = driver.setGroundProximityThreshold(600.0);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(RadioAltimeterDriverTest, MaxUnitLimit) {
    RadioAltimeterDriver driver(mock_hal_primary_.get(), "TestRadAlt");

    auto mock_hal_2 = std::make_unique<MockARINC429HAL>();
    auto mock_hal_3 = std::make_unique<MockARINC429HAL>();
    auto mock_hal_4 = std::make_unique<MockARINC429HAL>();

    setupDefaultMockBehavior(mock_hal_2.get());
    setupDefaultMockBehavior(mock_hal_3.get());
    setupDefaultMockBehavior(mock_hal_4.get());

    EXPECT_EQ(driver.addUnit(mock_hal_2.get()), StatusCode::OK);
    EXPECT_EQ(driver.addUnit(mock_hal_3.get()), StatusCode::OK);
    EXPECT_EQ(driver.addUnit(mock_hal_4.get()), StatusCode::ERROR_QUEUE_FULL);
}


class RadioAltimeterDriverFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_hal_1_ = std::make_unique<MockARINC429HAL>();
        mock_hal_2_ = std::make_unique<MockARINC429HAL>();
        mock_hal_3_ = std::make_unique<MockARINC429HAL>();

        setupDefaultMockBehavior(mock_hal_1_.get());
        setupDefaultMockBehavior(mock_hal_2_.get());
        setupDefaultMockBehavior(mock_hal_3_.get());
    }

    void setupDefaultMockBehavior(MockARINC429HAL* mock_hal) {
        using namespace ::testing;

        ON_CALL(*mock_hal, initialize(_))
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, enable_receiver())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, set_label_filter(_, _))
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, clear_all_filters())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, perform_bit_test())
            .WillByDefault(Return(autopilot::hal::HALResult::SUCCESS));
        ON_CALL(*mock_hal, is_data_available())
            .WillByDefault(Return(true));

        autopilot::hal::ARINC429HAL::TransceiverStatus status;
        status.rx_ready = true;
        status.parity_error = false;
        status.framing_error = false;
        status.overflow_error = false;
        ON_CALL(*mock_hal, get_transceiver_status())
            .WillByDefault(Return(status));
    }

    std::unique_ptr<MockARINC429HAL> mock_hal_1_;
    std::unique_ptr<MockARINC429HAL> mock_hal_2_;
    std::unique_ptr<MockARINC429HAL> mock_hal_3_;
};

TEST_F(RadioAltimeterDriverFactoryTest, CreateDALADriver) {
    auto driver = RadioAltimeterDriverFactory::createDALADriver(
        mock_hal_1_.get(),
        mock_hal_2_.get());

    ASSERT_NE(driver, nullptr);
    EXPECT_EQ(driver->getName(), "RadioAltimeter_DALA");

    auto config = driver->getConfig();
    EXPECT_EQ(config.redundancy_mode, RadioAltimeterDriver::DriverConfig::RedundancyMode::DUAL_WITH_VOTING);
}

TEST_F(RadioAltimeterDriverFactoryTest, CreateDALADriverWithNullPrimary) {
    auto driver = RadioAltimeterDriverFactory::createDALADriver(
        nullptr,
        mock_hal_2_.get());

    EXPECT_EQ(driver, nullptr);
}

TEST_F(RadioAltimeterDriverFactoryTest, CreateDALBDriver) {
    auto driver = RadioAltimeterDriverFactory::createDALBDriver(mock_hal_1_.get());

    ASSERT_NE(driver, nullptr);
    EXPECT_EQ(driver->getName(), "RadioAltimeter_DALB");

    auto config = driver->getConfig();
    EXPECT_EQ(config.redundancy_mode, RadioAltimeterDriver::DriverConfig::RedundancyMode::SINGLE_WITH_MONITOR);
}

TEST_F(RadioAltimeterDriverFactoryTest, CreateHighAvailabilityDriver) {
    auto driver = RadioAltimeterDriverFactory::createHighAvailabilityDriver(
        mock_hal_1_.get(),
        mock_hal_2_.get(),
        mock_hal_3_.get());

    ASSERT_NE(driver, nullptr);
    EXPECT_EQ(driver->getName(), "RadioAltimeter_HA");

    auto config = driver->getConfig();
    EXPECT_EQ(config.num_units, 3);
    EXPECT_EQ(config.redundancy_mode, RadioAltimeterDriver::DriverConfig::RedundancyMode::TRIPLE_WITH_VOTING);
}

TEST_F(RadioAltimeterDriverFactoryTest, DefaultDALAConfig) {
    auto config = RadioAltimeterDriverFactory::getDefaultDALAConfig();

    EXPECT_EQ(config.driver_config.num_units, 2);
    EXPECT_TRUE(config.require_dual_units);
    EXPECT_TRUE(config.require_cross_check);
    EXPECT_TRUE(config.require_power_on_bit);
    EXPECT_TRUE(config.require_periodic_bit);
}

TEST_F(RadioAltimeterDriverFactoryTest, DefaultDALBConfig) {
    auto config = RadioAltimeterDriverFactory::getDefaultDALBConfig();

    EXPECT_EQ(config.driver_config.num_units, 1);
    EXPECT_TRUE(config.require_single_unit);
    EXPECT_TRUE(config.require_power_on_bit);
}

}
}
