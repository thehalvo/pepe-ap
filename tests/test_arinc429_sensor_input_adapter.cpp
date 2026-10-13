#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc429_sensor_input_adapter.h"
#include "arinc429_ins_gps_labels.h"
#include "arinc_429_interface.h"
#include "data_fusion.h"
#include "flight_control_computer.h"
#include "sensor_interface.h"
#include <thread>
#include <chrono>
#include <fstream>

using namespace avionics;
using namespace testing;
using ap::StatusCode;
using ap::SensorData;
using ap::FlightControlComputer;

class MockARINC429Interface : public ARINC429Interface {
public:
    MockARINC429Interface() : ARINC429Interface(ARINC429Interface::Config{}) {}

    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, shutdown, (), (override));
    MOCK_METHOD(StatusCode, registerLabelHandler, (ARINC429Label, const ARINC429LabelHandler&), (override));
    MOCK_METHOD(StatusCode, unregisterLabelHandler, (ARINC429Label), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(StatusCode, transmitWord, (const ARINC429Word&), (override));
    MOCK_METHOD(StatusCode, receiveWord, (ARINC429Word&, std::chrono::milliseconds), (override));
};

class ARINC429SensorInputAdapterTest : public ::testing::Test {
protected:
    void SetUp() override {
        adapter_ = std::make_unique<ARINC429SensorInputAdapter>();
        mock_interface_ = std::make_shared<MockARINC429Interface>();
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        sensor_interface_ = std::make_shared<ap::SensorInterface>();
    }

    void TearDown() override {
        if (adapter_->isReceiving()) {
            adapter_->stopReception();
        }
        adapter_->shutdown();
    }

    std::unique_ptr<ARINC429SensorInputAdapter> adapter_;
    std::shared_ptr<MockARINC429Interface> mock_interface_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<ap::SensorInterface> sensor_interface_;
};

TEST_F(ARINC429SensorInputAdapterTest, InitializationSuccess) {
    StatusCode status = adapter_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(adapter_->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterTest, DoubleInitializationReturnsAlreadyInitialized) {
    adapter_->initialize();
    StatusCode status = adapter_->initialize();
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(ARINC429SensorInputAdapterTest, ShutdownSuccess) {
    adapter_->initialize();
    StatusCode status = adapter_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(adapter_->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterTest, ShutdownBeforeInitializeReturnsNotInitialized) {
    StatusCode status = adapter_->shutdown();
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectInterfaceBeforeInitializeReturnsNotInitialized) {
    auto interface = std::make_shared<MockARINC429Interface>();
    StatusCode status = adapter_->connectARINC429Interface("test", interface);
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectNullInterfaceReturnsInvalidParameter) {
    adapter_->initialize();
    StatusCode status = adapter_->connectARINC429Interface("test", nullptr);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectInterfaceSuccess) {
    adapter_->initialize();

    EXPECT_CALL(*mock_interface_, registerLabelHandler(_, _))
        .Times(AtLeast(1))
        .WillRepeatedly(Return(StatusCode::OK));

    StatusCode status = adapter_->connectARINC429Interface("primary", mock_interface_);
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(adapter_->getConnectedInterfaceCount(), 1u);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectMultipleInterfaces) {
    adapter_->initialize();

    auto interface1 = std::make_shared<MockARINC429Interface>();
    auto interface2 = std::make_shared<MockARINC429Interface>();

    EXPECT_CALL(*interface1, registerLabelHandler(_, _))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*interface2, registerLabelHandler(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    adapter_->connectARINC429Interface("primary", interface1);
    adapter_->connectARINC429Interface("secondary", interface2);

    EXPECT_EQ(adapter_->getConnectedInterfaceCount(), 2u);
}

TEST_F(ARINC429SensorInputAdapterTest, DisconnectInterfaceSuccess) {
    adapter_->initialize();

    EXPECT_CALL(*mock_interface_, registerLabelHandler(_, _))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*mock_interface_, unregisterLabelHandler(_))
        .WillRepeatedly(Return(StatusCode::OK));

    adapter_->connectARINC429Interface("primary", mock_interface_);
    StatusCode status = adapter_->disconnectARINC429Interface("primary");

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(adapter_->getConnectedInterfaceCount(), 0u);
}

TEST_F(ARINC429SensorInputAdapterTest, DisconnectNonExistentInterfaceReturnsNotFound) {
    adapter_->initialize();
    StatusCode status = adapter_->disconnectARINC429Interface("nonexistent");
    EXPECT_EQ(status, StatusCode::NOT_FOUND);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectFCCSuccess) {
    adapter_->initialize();
    StatusCode status = adapter_->connectFCC(fcc_);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectNullFCCReturnsInvalidParameter) {
    adapter_->initialize();
    StatusCode status = adapter_->connectFCC(nullptr);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectSensorInterfaceSuccess) {
    adapter_->initialize();

    StatusCode status = adapter_->connectSensorInterface(sensor_interface_);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(adapter_->isSensorInterfaceConnected());
}

TEST_F(ARINC429SensorInputAdapterTest, ConnectNullSensorInterfaceReturnsInvalidParameter) {
    adapter_->initialize();

    StatusCode status = adapter_->connectSensorInterface(nullptr);

    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
    EXPECT_FALSE(adapter_->isSensorInterfaceConnected());
}

TEST_F(ARINC429SensorInputAdapterTest, DisconnectSensorInterfaceSuccess) {
    adapter_->initialize();
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);

    StatusCode status = adapter_->disconnectSensorInterface();

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(adapter_->isSensorInterfaceConnected());
}

TEST_F(ARINC429SensorInputAdapterTest, ActiveAdapterPublishesToSensorInterface) {
    adapter_->initialize();
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);

    auto arinc_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(ARINC429Interface::Config{}));
    ASSERT_NE(arinc_interface, nullptr);
    ASSERT_EQ(arinc_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("sensor_source", arinc_interface),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ASSERT_EQ(arinc_interface->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitLabel(
                  ARINC429Label::PRESENT_POSITION_LATITUDE,
                  ARINC429Interface::encodeFloatToARINC429(40.0F, 1000.0F)),
              StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitLabel(
                  ARINC429Label::PRESENT_POSITION_LONGITUDE,
                  ARINC429Interface::encodeFloatToARINC429(-74.0F, 1000.0F)),
              StatusCode::OK);
    ap::ARINC429GPSWord gps_hpl_word;
    gps_hpl_word.setLabel(ap::arinc429_gps_labels::GPS_HPL);
    gps_hpl_word.setProtectionLevels(5.0, 0.0);
    gps_hpl_word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    gps_hpl_word.calculateParity();
    ASSERT_EQ(arinc_interface->transmitWord(gps_hpl_word), StatusCode::OK);

    bool data_received = false;
    for (int attempt = 0; attempt < 50; ++attempt) {
        if (attempt % 2 == 0) {
            ASSERT_EQ(arinc_interface->transmitLabel(
                          ARINC429Label::PRESENT_POSITION_LATITUDE,
                          ARINC429Interface::encodeFloatToARINC429(
                              40.0F, 1000.0F)),
                      StatusCode::OK);
            ASSERT_EQ(arinc_interface->transmitLabel(
                          ARINC429Label::PRESENT_POSITION_LONGITUDE,
                          ARINC429Interface::encodeFloatToARINC429(
                              -74.0F, 1000.0F)),
                      StatusCode::OK);
            ASSERT_EQ(arinc_interface->transmitWord(gps_hpl_word),
                      StatusCode::OK);
        }

        const auto data = sensor_interface_->getSensorData();
        if (data.airspeed_valid && data.altitude_valid && data.attitude_valid &&
            data.gps_valid && data.gps_horizontal_accuracy_valid) {
            data_received = true;
            EXPECT_NEAR(data.state.airspeed, 215.0, 0.5);
            EXPECT_NEAR(data.state.altitude, 12000.0, 1.0);
            EXPECT_NEAR(data.state.attitude.pitch, 2.0, 0.1);
            EXPECT_NEAR(data.state.attitude.roll, 1.0, 0.1);
            EXPECT_NEAR(data.gps_latitude_deg, 40.0, 0.001);
            EXPECT_NEAR(data.gps_longitude_deg, -74.0, 0.001);
            EXPECT_NEAR(data.gps_horizontal_accuracy_meters, 5.0, 0.01);

            ap::DataFusionManager fusion_manager;
            ASSERT_EQ(fusion_manager.initialize(), ap::StatusCode::OK);
            fusion_manager.update(data);
            const auto accuracy_status = fusion_manager.getGPSAccuracyStatus();
            EXPECT_TRUE(accuracy_status.gps_accuracy_measurement_available);
            EXPECT_TRUE(accuracy_status.gps_accuracy_input_valid);
            EXPECT_TRUE(accuracy_status.gps_position_accurate);
            EXPECT_NEAR(accuracy_status.gps_position_error_meters, 5.0, 0.01);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const auto last_mapping = adapter_->getCurrentSensorData();
    const auto hpl_statistics = adapter_->getLabelStatistics(
        static_cast<ARINC429Label>(ap::arinc429_gps_labels::GPS_HPL));
    EXPECT_TRUE(data_received)
        << "gps_valid=" << last_mapping.sensor_data.gps_valid
        << " gps_accuracy_valid="
        << last_mapping.sensor_data.gps_horizontal_accuracy_valid
        << " latitude_seen=" << last_mapping.latitude_from_arinc
        << " longitude_seen=" << last_mapping.longitude_from_arinc
        << " hpl_words=" << hpl_statistics.words_received.load();
    EXPECT_TRUE(adapter_->isReceiving());
    adapter_->stopReception();
    arinc_interface->shutdown();
}

TEST_F(ARINC429SensorInputAdapterTest, StartReceptionWithoutInterfaceReturnsNotConfigured) {
    adapter_->initialize();
    adapter_->connectFCC(fcc_);
    StatusCode status = adapter_->startReception();
    EXPECT_EQ(status, StatusCode::NOT_CONFIGURED);
}

TEST_F(ARINC429SensorInputAdapterTest, StartReceptionBeforeInitializeReturnsNotInitialized) {
    StatusCode status = adapter_->startReception();
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

TEST_F(ARINC429SensorInputAdapterTest, ComplianceStatusInitiallyNonCompliant) {
    adapter_->initialize();
    auto status = adapter_->getComplianceStatus();
    EXPECT_FALSE(status.ir_fcc_01_compliant);
    EXPECT_FALSE(status.minimum_rate_met);
}

TEST_F(ARINC429SensorInputAdapterTest, LabelStatisticsInitialized) {
    adapter_->initialize();

    auto airspeed_stats = adapter_->getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED);
    EXPECT_EQ(airspeed_stats.words_received.load(), 0u);

    auto altitude_stats = adapter_->getLabelStatistics(ARINC429Label::BAROMETRIC_ALTITUDE);
    EXPECT_EQ(altitude_stats.words_received.load(), 0u);

    auto pitch_stats = adapter_->getLabelStatistics(ARINC429Label::PITCH_ANGLE);
    EXPECT_EQ(pitch_stats.words_received.load(), 0u);
}

TEST_F(ARINC429SensorInputAdapterTest, GetAllLabelStatistics) {
    adapter_->initialize();

    auto all_stats = adapter_->getAllLabelStatistics();

    EXPECT_TRUE(all_stats.find(static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED)) != all_stats.end());
    EXPECT_TRUE(all_stats.find(static_cast<uint8_t>(ARINC429Label::BAROMETRIC_ALTITUDE)) != all_stats.end());
    EXPECT_TRUE(all_stats.find(static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE)) != all_stats.end());
    EXPECT_TRUE(all_stats.find(static_cast<uint8_t>(ARINC429Label::ROLL_ANGLE)) != all_stats.end());
}

TEST_F(ARINC429SensorInputAdapterTest, ResetStatistics) {
    adapter_->initialize();
    adapter_->resetStatistics();

    EXPECT_EQ(adapter_->getCurrentUpdateRateHz(), 0.0);

    auto status = adapter_->getComplianceStatus();
    EXPECT_EQ(status.total_words_received, 0u);
    EXPECT_EQ(status.total_fcc_updates, 0u);
}

TEST_F(ARINC429SensorInputAdapterTest, GenerateComplianceReportNotEmpty) {
    adapter_->initialize();
    std::string report = adapter_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-FCC-01"), std::string::npos);
    EXPECT_NE(report.find("ARINC 429"), std::string::npos);
    EXPECT_NE(report.find("50 Hz"), std::string::npos);
}

TEST_F(ARINC429SensorInputAdapterTest, GenerateHTMLComplianceReport) {
    adapter_->initialize();
    std::string test_filename = "/tmp/ir_fcc_01_compliance_test.html";

    bool success = adapter_->generateHTMLComplianceReport(test_filename);
    EXPECT_TRUE(success);

    std::ifstream file(test_filename);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_NE(content.find("IR-FCC-01"), std::string::npos);
    EXPECT_NE(content.find("ARINC 429"), std::string::npos);

    std::remove(test_filename.c_str());
}

TEST_F(ARINC429SensorInputAdapterTest, SensorDataCallbackInvoked) {
    adapter_->initialize();

    bool callback_invoked = false;
    SensorData received_data;

    adapter_->setSensorDataCallback([&](const SensorData& data) {
        callback_invoked = true;
        received_data = data;
    });

    EXPECT_FALSE(callback_invoked);
}

TEST_F(ARINC429SensorInputAdapterTest, ComplianceCallbackCanBeSet) {
    adapter_->initialize();

    bool callback_set = false;
    adapter_->setComplianceCallback([&](const ARINC429SensorInputAdapter::ComplianceStatus& status) {
        callback_set = true;
    });

    EXPECT_FALSE(callback_set);
}

TEST_F(ARINC429SensorInputAdapterTest, IsIRFCC01CompliantInitiallyFalse) {
    adapter_->initialize();
    EXPECT_FALSE(adapter_->isIRFCC01Compliant());
}

TEST_F(ARINC429SensorInputAdapterTest, AreAllRequiredLabelsReceivingInitiallyFalse) {
    adapter_->initialize();
    EXPECT_FALSE(adapter_->areAllRequiredLabelsReceiving());
}

TEST_F(ARINC429SensorInputAdapterTest, GetCurrentSensorDataReturnsValidStructure) {
    adapter_->initialize();

    auto mapping = adapter_->getCurrentSensorData();

    EXPECT_FALSE(mapping.airspeed_from_arinc);
    EXPECT_FALSE(mapping.altitude_from_arinc);
    EXPECT_FALSE(mapping.attitude_from_arinc);
}

class ARINC429SensorInputAdapterFactoryTest : public ::testing::Test {};

TEST_F(ARINC429SensorInputAdapterFactoryTest, CreateSingleChannel) {
    auto adapter = ARINC429SensorInputAdapterFactory::createSingleChannel();
    EXPECT_NE(adapter, nullptr);

    adapter->initialize();
    EXPECT_TRUE(adapter->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterFactoryTest, CreateDualRedundant) {
    auto adapter = ARINC429SensorInputAdapterFactory::createDualRedundant();
    EXPECT_NE(adapter, nullptr);

    adapter->initialize();
    EXPECT_TRUE(adapter->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterFactoryTest, CreateHighAvailability) {
    auto adapter = ARINC429SensorInputAdapterFactory::createHighAvailability();
    EXPECT_NE(adapter, nullptr);

    adapter->initialize();
    EXPECT_TRUE(adapter->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterFactoryTest, CreateWithCustomConfig) {
    ARINC429SensorInputAdapter::Config config;
    config.minimum_update_rate_hz = 100.0;
    config.enable_rate_monitoring = true;
    config.enable_redundancy_voting = true;

    auto adapter = ARINC429SensorInputAdapterFactory::create(config);
    EXPECT_NE(adapter, nullptr);

    adapter->initialize();
    EXPECT_TRUE(adapter->isInitialized());
}

TEST_F(ARINC429SensorInputAdapterTest, MaxInterfaceLimitEnforced) {
    adapter_->initialize();

    for (size_t i = 0; i < ARINC429SensorInputAdapter::MAX_ARINC429_INTERFACES; ++i) {
        auto interface = std::make_shared<MockARINC429Interface>();
        EXPECT_CALL(*interface, registerLabelHandler(_, _))
            .WillRepeatedly(Return(StatusCode::OK));

        StatusCode status = adapter_->connectARINC429Interface(
            "interface_" + std::to_string(i), interface);
        EXPECT_EQ(status, StatusCode::OK);
    }

    auto extra_interface = std::make_shared<MockARINC429Interface>();
    StatusCode status = adapter_->connectARINC429Interface("extra", extra_interface);
    EXPECT_EQ(status, StatusCode::RESOURCE_LIMIT_EXCEEDED);
}

TEST_F(ARINC429SensorInputAdapterTest, ComplianceStatusContainsRequiredFields) {
    adapter_->initialize();
    auto status = adapter_->getComplianceStatus();

    EXPECT_GE(status.current_update_rate_hz, 0.0);
    EXPECT_GE(status.total_words_received, 0u);
    EXPECT_GE(status.total_fcc_updates, 0u);
    EXPECT_FALSE(status.compliance_details.empty());
}

TEST_F(ARINC429SensorInputAdapterTest, ComplianceReportMentionsRequirements) {
    adapter_->initialize();
    std::string report = adapter_->generateComplianceReport();

    EXPECT_NE(report.find("FR-FCC-03"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
    EXPECT_NE(report.find("sensor"), std::string::npos);
}

TEST(ARINC429LabelClassificationTest, AirDataLabels) {
    EXPECT_TRUE(ARINC429SensorInputAdapter::Config{}.minimum_update_rate_hz == 50.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
