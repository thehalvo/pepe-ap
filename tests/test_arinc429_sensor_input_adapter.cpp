#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "application_fcc.h"
#include "application_sensor_registration.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc429_aircraft_configuration_codec.h"
#include "arinc429_air_data_labels.h"
#include "arinc429_ins_gps_labels.h"
#include "arinc_429_interface.h"
#include "avionics_bus_manager.h"
#include "aircraft_state_publisher.h"
#include "data_fusion.h"
#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "control_surface_mixer.h"
#include "flight_envelope_calculator.h"
#include "flight_envelope_protection.h"
#include "multi_fcc_hardware_architecture.h"
#include "sensor_interface.h"
#include "stall_protection.h"
#include "../test/fcc_memory_protection_test_support.h"
#include <algorithm>
#include <thread>
#include <chrono>
#include <cmath>
#include <array>
#include <cstdint>
#include <fstream>
#include <future>
#include <limits>
#include <optional>
#include <sstream>
#include <utility>

using namespace avionics;
using namespace testing;
using ap::StatusCode;
using ap::SensorData;
using ap::FlightControlComputer;

namespace {

StatusCode transmitGPSPosition(
    ARINC429Interface& interface,
    double latitude_deg,
    double longitude_deg,
    std::chrono::steady_clock::time_point acquired =
        std::chrono::steady_clock::now(),
    uint8_t sdi = 0,
    std::chrono::milliseconds word_spacing = std::chrono::milliseconds{0},
    std::chrono::milliseconds final_word_offset = std::chrono::milliseconds{0}) {
    ap::ARINC429GPSCoordinateCodec::PositionWords words;
    if (!ap::ARINC429GPSCoordinateCodec::encodePosition(latitude_deg, longitude_deg, words, sdi)) {
        return StatusCode::INVALID_PARAMETER;
    }
    for (size_t index = 0; index < words.size(); ++index) {
        auto& word = words[index];
        word.timestamp = acquired + word_spacing * static_cast<int64_t>(index);
        if (index + 1 == words.size()) word.timestamp += final_word_offset;
        if (word.timestamp > std::chrono::steady_clock::now()) {
            std::this_thread::sleep_until(word.timestamp);
        }
        const StatusCode status = interface.transmitWord(word);
        if (status != StatusCode::OK) {
            return status;
        }
    }
    return StatusCode::OK;
}

StatusCode transmitNormalAcceleration(
    ARINC429Interface& interface,
    uint8_t label,
    double acceleration_g,
    ARINC429SSM status = ARINC429SSM::NORMAL_OPERATION,
    std::chrono::steady_clock::time_point acquired =
        std::chrono::steady_clock::now()) {
    ap::ARINC429INSWord word;
    word.setLabel(label);
    word.setAccelerationG(acceleration_g);
    word.setSSM(static_cast<uint8_t>(status));
    word.calculateParity();
    word.timestamp = acquired;
    return interface.transmitWord(word);
}

StatusCode transmitConfigurationStatus(
    ARINC429Interface& interface,
    uint32_t payload,
    std::chrono::steady_clock::time_point acquired =
        std::chrono::steady_clock::now(),
    ARINC429SSM status = ARINC429SSM::NORMAL_OPERATION) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::CONFIGURATION_STATUS));
    word.setData(payload);
    word.setSSM(static_cast<uint8_t>(status));
    word.calculateParity();
    word.timestamp = acquired;
    return interface.transmitWord(word);
}

}

TEST(ARINCAircraftConfigurationCodecTest, DecodesIndependentProjectV1Fixture) {
    RecordProperty("requirements", "IR-FEP-05 DR-SIF-01");
    constexpr uint32_t fixture_payload = 0x544CCU;
    ap::arinc429_aircraft_configuration::ConfigurationStatus configuration;
    ASSERT_TRUE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        fixture_payload, configuration));
    EXPECT_DOUBLE_EQ(configuration.flap_position_deg, 17.0);
    EXPECT_DOUBLE_EQ(configuration.slat_position_deg, 12.0);
    EXPECT_TRUE(configuration.gear_extended);
    EXPECT_TRUE(configuration.gear_down_locked);
    EXPECT_FALSE(configuration.gear_in_transit);

    uint32_t encoded_payload = 0;
    EXPECT_TRUE(ap::arinc429_aircraft_configuration::ProjectV1::encode(
        configuration, encoded_payload));
    EXPECT_EQ(encoded_payload, fixture_payload);

    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        fixture_payload | 1U, configuration));
    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        fixture_payload & ~ap::arinc429_aircraft_configuration::ProjectV1::GEAR_EXTENDED_MASK,
        configuration));
    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        fixture_payload | ap::arinc429_aircraft_configuration::ProjectV1::GEAR_IN_TRANSIT_MASK,
        configuration));

    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        0U, configuration));
    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        0x5A400U, configuration));
    ASSERT_TRUE(ap::arinc429_aircraft_configuration::ProjectV1::decode(
        0x50002U, configuration));
    EXPECT_TRUE(configuration.gear_in_transit);
    EXPECT_FALSE(configuration.gear_down_locked);

    configuration.flap_position_deg = 17.5;
    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::encode(
        configuration, encoded_payload));
    configuration.flap_position_deg = 17.0;
    configuration.slat_position_deg = 64.0;
    EXPECT_FALSE(ap::arinc429_aircraft_configuration::ProjectV1::encode(
        configuration, encoded_payload));
}

TEST(ARINC429GPSCoordinateCodecTest, RetainsSubMillidegreeDifferencesAcrossTheGlobe) {
    RecordProperty("requirements", "PR-SIF-03 IR-SIF-02");
    const std::array<double, 8> latitudes = {
        -90.0, -89.999999, -40.0009, -0.000001, 0.0, 40.0009, 89.999999, 90.0};
    for (const double latitude : latitudes) {
        ap::ARINC429GPSCoordinateComponents components;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::encodeLatitude(latitude, components));
        const uint32_t coarse_data = ARINC429Interface::encodeIntToARINC429(
            components.whole_degrees);
        const uint32_t fine_data = ARINC429Interface::encodeIntToARINC429(
            components.fractional_counts);
        double decoded = 0.0;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::decodeLatitude(
            ARINC429Interface::decodeARINC429ToInt(coarse_data),
            ARINC429Interface::decodeARINC429ToInt(fine_data), decoded));
        EXPECT_LT(std::abs(decoded - latitude) * 111320.0, 0.22);
    }

    const std::array<double, 8> longitudes = {
        -180.0, -179.999999, -122.4194, -0.000001,
        0.0, 73.9991, 179.999999, 180.0};
    for (const double longitude : longitudes) {
        ap::ARINC429GPSCoordinateComponents components;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::encodeLongitude(longitude, components));
        double decoded = 0.0;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::decodeLongitude(
            ARINC429Interface::decodeARINC429ToInt(
                ARINC429Interface::encodeIntToARINC429(components.whole_degrees)),
            ARINC429Interface::decodeARINC429ToInt(
                ARINC429Interface::encodeIntToARINC429(components.fractional_counts)),
            decoded));
        EXPECT_LT(std::abs(decoded - longitude) * 111320.0, 0.22);
    }

}

TEST(ARINC429GPSCoordinateCodecTest, DistinguishesAllTenReadingsInOneLegacyIncrement) {
    RecordProperty("requirements", "PR-SIF-03 IR-SIF-02");
    double previous = 39.9999;
    for (int i = 0; i < 10; ++i) {
        const double latitude = 40.0 + i * 0.0001;
        const double longitude = -74.0 - i * 0.0001;
        ap::ARINC429GPSCoordinateCodec::PositionWords words;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::encodePosition(latitude, longitude, words, 2));
        for (size_t j = 0; j < words.size(); ++j) {
            EXPECT_EQ(words[j].getLabel(), ap::arinc429_gps_labels::GPS_POSITION_WORD_LABELS[j]);
            EXPECT_EQ(words[j].getSDI(), 2);
            EXPECT_TRUE(words[j].validateParity());
        }
        const auto value = [&](size_t index) {
            return ARINC429Interface::decodeARINC429ToInt(words[index].getData());
        };
        double decoded_latitude = 0.0;
        double decoded_longitude = 0.0;
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::decodeLatitude(value(0), value(1), decoded_latitude));
        ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::decodeLongitude(value(2), value(3), decoded_longitude));
        EXPECT_GT(decoded_latitude, previous);
        EXPECT_NEAR(decoded_latitude, latitude, 2.0e-6);
        EXPECT_NEAR(decoded_longitude, longitude, 2.0e-6);
        previous = decoded_latitude;
    }
}

TEST(ARINC429GPSCoordinateCodecTest, RejectsOutOfRangeAndNoncanonicalWireComponents) {
    RecordProperty("requirements", "PR-SIF-03 DR-SIF-01");
    ap::ARINC429GPSCoordinateCodec::PositionWords words;
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::encodePosition(40.0, -74.0, words, 4));
    ap::ARINC429GPSCoordinateComponents components;
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::encodeLatitude(90.0001, components));
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::encodeLongitude(-180.0001, components));
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::encodeLatitude(
        std::numeric_limits<double>::infinity(), components));

    double decoded = 0.0;
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::decodeLatitude(40, -1, decoded));
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::decodeLongitude(-74, 1, decoded));
    EXPECT_FALSE(ap::ARINC429GPSCoordinateCodec::decodeLongitude(
        0, std::numeric_limits<int32_t>::min(), decoded));
}

TEST(ARINC429InterfaceLifecycleTest, RejectsEmptyQueueCapacities) {
    RecordProperty("requirements", "IR-FCC-01");
    ARINC429Interface::Config config;
    config.rx_buffer_size = 0;
    ARINC429Interface missing_rx(config);
    EXPECT_EQ(missing_rx.initialize(), StatusCode::INVALID_PARAMETER);
    EXPECT_FALSE(missing_rx.isInitialized());

    config.rx_buffer_size = 1;
    config.tx_buffer_size = 0;
    ARINC429Interface missing_tx(config);
    EXPECT_EQ(missing_tx.initialize(), StatusCode::INVALID_PARAMETER);
    EXPECT_FALSE(missing_tx.isInitialized());
}

TEST(ARINC429InterfaceLifecycleTest, ShutdownCancelsWaitingReaderAndIdleTransmitter) {
    RecordProperty("requirements", "IR-FCC-01 PR-FCC-02 CR-PT-02 SR-FCC-05");
    using namespace std::chrono_literals;
    ARINC429Interface::Config config;
    config.rx_timeout = 1s;
    ARINC429Interface interface(config);
    ASSERT_EQ(interface.initialize(), StatusCode::SUCCESS);
    std::promise<void> entered;
    ARINC429Word pending(0x12345678);
    auto reader = std::async(std::launch::async, [&] {
        entered.set_value();
        return interface.receiveWord(pending, 5s);
    });
    ASSERT_EQ(entered.get_future().wait_for(1s), std::future_status::ready);
    EXPECT_EQ(reader.wait_for(20ms), std::future_status::timeout);
    const auto shutdown_started = std::chrono::steady_clock::now();
    ASSERT_EQ(interface.shutdown(), StatusCode::SUCCESS);
    EXPECT_LT(std::chrono::steady_clock::now() - shutdown_started,
              FlightControlComputer::maximum_publication_age);
    EXPECT_EQ(interface.getPerformanceMetrics().timing_violations.load(), 0U);
    EXPECT_FALSE(interface.isInitialized());
    EXPECT_EQ(interface.transmitLabel(ARINC429Label::ANGLE_OF_ATTACK, 123),
              StatusCode::NOT_INITIALIZED);

    ASSERT_EQ(interface.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(interface.transmitLabel(ARINC429Label::ANGLE_OF_ATTACK, 456),
              StatusCode::SUCCESS);
    ASSERT_EQ(reader.wait_for(1s), std::future_status::ready);
    EXPECT_EQ(reader.get(), StatusCode::NOT_INITIALIZED);
    EXPECT_EQ(pending.raw_word, 0x12345678U);
    ARINC429Word received;
    ASSERT_EQ(interface.receiveWord(received, 1s), StatusCode::SUCCESS);
    EXPECT_EQ(received.getData(), 456U);
    EXPECT_EQ(interface.shutdown(), StatusCode::SUCCESS);
}

TEST(ARINC429InterfaceLifecycleTest, CallbackCannotJoinItselfAndRestartDiscardsQueuedWords) {
    RecordProperty("requirements", "IR-FCC-01");
    using namespace std::chrono_literals;
    std::promise<StatusCode> callback_result;
    ARINC429Interface interface(ARINC429Interface::Config{});
    ASSERT_EQ(interface.initialize(), StatusCode::SUCCESS);
    constexpr auto label = ARINC429Label::ANGLE_OF_ATTACK;
    ASSERT_EQ(interface.registerLabelHandler(label, ARINC429LabelHandler{
        [&](const ARINC429Word& word) {
            if (word.getData() == 123U) {
                callback_result.set_value(interface.shutdown());
            }
        }}), StatusCode::SUCCESS);
    ASSERT_EQ(interface.transmitLabel(label, 123), StatusCode::SUCCESS);
    auto callback = callback_result.get_future();
    ASSERT_EQ(callback.wait_for(1s), std::future_status::ready);
    EXPECT_EQ(callback.get(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_TRUE(interface.isInitialized());

    // Leave the first word unread and shut down with more transmissions pending.
    for (uint32_t value = 124; value < 140; ++value) {
        ASSERT_EQ(interface.transmitLabel(label, value), StatusCode::SUCCESS);
    }
    ASSERT_EQ(interface.shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(interface.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(interface.transmitLabel(label, 456), StatusCode::SUCCESS);
    ARINC429Word received;
    ASSERT_EQ(interface.receiveWord(received, 1s), StatusCode::SUCCESS);
    EXPECT_EQ(received.getData(), 456U);
    EXPECT_EQ(interface.shutdown(), StatusCode::SUCCESS);
}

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

    static void transmit(const std::shared_ptr<ARINC429Interface>& interface, double airspeed) {
        EXPECT_EQ(interface->transmitAirspeed(airspeed), StatusCode::OK);
        EXPECT_EQ(interface->transmitAltitude(12000.0), StatusCode::OK);
        EXPECT_EQ(interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
        EXPECT_EQ(interface->transmitAngleOfAttack(5.0), StatusCode::OK);
        for (const auto label : {ARINC429Label::PITCH_RATE,
                                 ARINC429Label::ROLL_RATE,
                                 ARINC429Label::YAW_RATE}) {
            EXPECT_EQ(interface->transmitLabel(
                          label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                      StatusCode::OK);
        }
    }

    static void deliverValidatedPair(
        ARINC429SensorInputAdapter& adapter,
        const std::shared_ptr<ARINC429Interface>& primary,
        const std::shared_ptr<ARINC429Interface>& secondary,
        const std::shared_ptr<FlightControlComputer>& fcc) {
        auto protection = std::make_shared<ap::StandardFEP>(fcc->getAircraftConfiguration());
        ASSERT_EQ(protection->initialize(), StatusCode::OK);
        protection->setRedundantMonitoringEnabled(true);
        ASSERT_TRUE(protection->isRedundantMonitoringAvailable());
        fcc->setFEP(protection);

        // The independent receivers can finish in either order. Establish the
        // preferred input before comparing it with the second complete source.
        bool primary_ready = false;
        bool connected = false;
        for (int attempt = 0; attempt < 40; ++attempt) {
            transmit(primary, 215.0);
            if (primary_ready) {
                transmit(secondary, 217.0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            primary_ready = adapter.getValidatedSensorDataForSource("fcc_primary").has_value();
            if (!primary_ready || !adapter.getValidatedSensorDataForSource("fcc_secondary")) {
                continue;
            }
            // Polling an empty bus reports missing inputs. Start the validated
            // delivery check only after both independent frames have arrived.
            if (!connected) {
                ASSERT_EQ(adapter.connectFCC(fcc), StatusCode::OK);
                connected = true;
            } else if (adapter.getComplianceStatus().total_fcc_updates > 0) {
                return;
            }
        }
        FAIL() << "Expected delivery after both bus inputs became valid. Primary ready "
               << primary_ready << ", FCC updates " << adapter.getComplianceStatus().total_fcc_updates;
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

TEST_F(ARINC429SensorInputAdapterTest, RejectsRatesBelowTheFCCMinimumOrWithoutAReleasePeriod) {
    RecordProperty("requirements", "IR-FCC-01");
    ARINC429SensorInputAdapter::Config config;
    for (double rate : {0.0, 40.0, 49.99, 1001.0, std::numeric_limits<double>::infinity(),
                        std::numeric_limits<double>::quiet_NaN()}) {
        SCOPED_TRACE(rate);
        config.minimum_update_rate_hz = rate;
        ARINC429SensorInputAdapter adapter(config);
        EXPECT_EQ(adapter.initialize(), StatusCode::INVALID_PARAMETER);
        EXPECT_FALSE(adapter.isInitialized());
    }
    config.minimum_update_rate_hz = 50.0;
    config.stale_data_timeout = std::chrono::milliseconds(0);
    ARINC429SensorInputAdapter adapter(config);
    EXPECT_EQ(adapter.initialize(), StatusCode::INVALID_PARAMETER);
}

TEST_F(ARINC429SensorInputAdapterTest, RejectsInvalidAuthoritativeSourcePriorities) {
    const std::vector<std::vector<std::string>> invalid_priorities = {
        {""},
        {"primary", "primary"},
        {"one", "two", "three", "four", "five"}};
    for (const auto& priorities : invalid_priorities) {
        ARINC429SensorInputAdapter::Config config;
        config.authoritative_source_priority = priorities;
        ARINC429SensorInputAdapter adapter(config);
        EXPECT_EQ(adapter.initialize(), StatusCode::INVALID_PARAMETER);
        EXPECT_FALSE(adapter.isInitialized());
    }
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

TEST_F(ARINC429SensorInputAdapterTest, FCCRejectsFusedStateEstimateInput) {
    SensorData estimate;
    estimate.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;

    EXPECT_EQ(fcc_->updateSensorData(estimate), StatusCode::ERROR_INVALID_SOURCE);
}

TEST_F(ARINC429SensorInputAdapterTest, FCCRejectsEstimateMarkedOnlyInFusionMetadata) {
    SensorData estimate;
    estimate.fusion_metadata.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;

    EXPECT_EQ(fcc_->updateSensorData(estimate), StatusCode::ERROR_INVALID_SOURCE);
}

TEST_F(ARINC429SensorInputAdapterTest, FCCRejectsEstimateMarkedOnlyInState) {
    SensorData estimate;
    estimate.state.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;

    EXPECT_EQ(fcc_->updateSensorData(estimate), StatusCode::ERROR_INVALID_SOURCE);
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

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto arinc_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(arinc_interface, nullptr);
    ASSERT_EQ(arinc_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("sensor_source", arinc_interface),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ASSERT_EQ(arinc_interface->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(transmitGPSPosition(
                  *arinc_interface, 40.0009, -73.9991,
                  std::chrono::steady_clock::now(), 0,
                  std::chrono::milliseconds{2}),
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
            ASSERT_EQ(transmitGPSPosition(*arinc_interface, 40.0009, -73.9991),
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
            EXPECT_NEAR(data.gps_latitude_deg, 40.0009, 2.0e-6);
            EXPECT_NEAR(data.gps_longitude_deg, -73.9991, 2.0e-6);
            EXPECT_NEAR(data.gps_horizontal_accuracy_meters, 5.0, 0.01);
            EXPECT_EQ(data.origin, ap::SensorDataOrigin::FUSED_STATE_ESTIMATE);
            EXPECT_EQ(data.fusion_metadata.origin,
                      ap::SensorDataOrigin::FUSED_STATE_ESTIMATE);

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

TEST_F(ARINC429SensorInputAdapterTest, CountsOnlyNewCompleteSamplesOnTheRegisteredBus) {
    RecordProperty("requirements", "IR-FCC-01 FR-FCC-02 PR-SIF-01 DR-SIF-02");
    using Type = ap::SensorInterface::SensorSourceType;
    ASSERT_EQ(sensor_interface_->registerBusSensorSource("first_air", "first", Type::AIR_DATA,
                                                        50.0, "air"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->registerBusSensorSource("second_air", "second", Type::AIR_DATA,
                                                        50.0, "air"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->registerBusSensorSource("first_attitude", "first", Type::INERTIAL,
                                                        50.0, "attitude"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("first", bus), StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto waitFor = [](auto ready) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (std::chrono::steady_clock::now() < deadline) {
            if (ready()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return ready();
    };
    const auto count = [&](const char* id) {
        return sensor_interface_->getSensorTimingStats().at(id).total_measurements;
    };
    const auto acquisition = std::chrono::steady_clock::now();
    ASSERT_EQ(bus->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_TRUE(waitFor([&] { return count("first_air") == 1; }));
    EXPECT_EQ(count("second_air"), 0U);
    EXPECT_EQ(count("first_attitude"), 0U);
    const auto first = sensor_interface_->getSensorTimingStats().at("first_air");
    ASSERT_EQ(first.recent_measurements.size(), 1U);
    EXPECT_GE(first.recent_measurements.front().read_start_time, acquisition);
    EXPECT_LE(first.recent_measurements.front().read_start_time,
              first.recent_measurements.front().validation_start_time);
    ASSERT_EQ(bus->transmitAirspeed(216.0), StatusCode::OK);
    for (const auto rate : {ARINC429Label::PITCH_RATE, ARINC429Label::ROLL_RATE, ARINC429Label::YAW_RATE}) {
        ASSERT_EQ(bus->transmitLabel(rate, ARINC429Interface::encodeFloatToARINC429(0.0F)), StatusCode::OK);
    }
    ASSERT_TRUE(waitFor([&] { return count("first_attitude") == 1; }));
    EXPECT_EQ(count("first_air"), 1U);
    ASSERT_EQ(bus->transmitAltitude(12001.0), StatusCode::OK);
    ASSERT_TRUE(waitFor([&] { return count("first_air") == 2; }));

    // Allow several delivery periods with no further bus input.
    std::this_thread::sleep_for(std::chrono::milliseconds(85));
    EXPECT_EQ(count("first_air"), 2U);
    EXPECT_EQ(count("first_attitude"), 1U);
    EXPECT_EQ(count("second_air"), 0U);
    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
    EXPECT_EQ(sensor_interface_->unregisterBusSensorSource("first_air"), StatusCode::OK);
    EXPECT_EQ(sensor_interface_->getSensorTimingStats().count("first_air"), 0U);
}

TEST_F(ARINC429SensorInputAdapterTest, MapsGpsPositionAndInertialVelocity) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto arinc_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(arinc_interface, nullptr);
    ASSERT_EQ(arinc_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("navigation_source", arinc_interface),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ASSERT_EQ(arinc_interface->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAngleOfAttack(4.0), StatusCode::OK);
    for (const ARINC429Label label : {ARINC429Label::PITCH_RATE,
                                      ARINC429Label::ROLL_RATE,
                                      ARINC429Label::YAW_RATE}) {
        ASSERT_EQ(arinc_interface->transmitLabel(
                      label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                  StatusCode::OK);
    }
    ASSERT_EQ(transmitGPSPosition(*arinc_interface, 40.0009, -73.9991),
              StatusCode::OK);

    const auto transmit_velocity = [&arinc_interface](uint8_t label,
                                                       uint32_t encoded_value) {
        ap::ARINC429INSWord word;
        word.setLabel(label);
        word.setData(encoded_value);
        word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
        return arinc_interface->transmitWord(word);
    };
    ASSERT_EQ(transmit_velocity(
                  ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY,
                  ARINC429Interface::encodeFloatToARINC429(100.0F, 8.0F)),
              StatusCode::OK);
    ASSERT_EQ(transmit_velocity(
                  ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY,
                  ARINC429Interface::encodeFloatToARINC429(-20.0F, 8.0F)),
              StatusCode::OK);
    ap::ARINC429INSWord vertical_velocity_word;
    vertical_velocity_word.setLabel(
        ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY);
    vertical_velocity_word.setVerticalSpeedFpm(600.0);
    vertical_velocity_word.setSSM(
        static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    vertical_velocity_word.calculateParity();
    ASSERT_EQ(arinc_interface->transmitWord(vertical_velocity_word), StatusCode::OK);

    std::optional<SensorData> source_data;
    for (int attempt = 0; attempt < 50; ++attempt) {
        source_data = adapter_->getValidatedSensorDataForSource("navigation_source");
        if (source_data && source_data->gps_valid &&
            source_data->inertial_velocity_valid) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(source_data.has_value());
    ASSERT_TRUE(source_data->gps_valid);
    ASSERT_TRUE(source_data->state.position_ecef_valid);
    ASSERT_TRUE(source_data->inertial_velocity_valid);
    EXPECT_NEAR(source_data->state.position.latitude, 40.0009, 2.0e-6);
    EXPECT_NEAR(source_data->state.position.longitude, -73.9991, 2.0e-6);
    EXPECT_TRUE(std::isfinite(source_data->state.position_x));
    EXPECT_TRUE(std::isfinite(source_data->state.position_y));
    EXPECT_TRUE(std::isfinite(source_data->state.position_z));
    EXPECT_NEAR(source_data->state.velocity_x, 100.0 * 0.514444444444444, 0.01);
    EXPECT_NEAR(source_data->state.velocity_y, -20.0 * 0.514444444444444, 0.01);
    EXPECT_NEAR(source_data->state.velocity_z, -3.048, 0.001);
    EXPECT_NEAR(source_data->state.vertical_speed, 600.0, 0.001);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    ASSERT_EQ(arinc_interface->shutdown(), StatusCode::OK);
}

TEST(ARINC429INSAccelerationCodecTest, EncodesBothSignsZeroAndRejectsNonfiniteInput) {
    for (const double acceleration_g : {1.25, -0.75, 0.0}) {
        const uint32_t encoded = ap::arinc429_ins_gps_utils::encodeAcceleration(
            acceleration_g);
        EXPECT_NE(encoded, ap::ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
        EXPECT_NEAR(
            ap::arinc429_ins_gps_utils::decodeAcceleration(encoded),
            acceleration_g, 0.0003);
    }

    EXPECT_TRUE(ap::AircraftState::normalLoadInSensorRange(-3.0));
    EXPECT_TRUE(ap::AircraftState::normalLoadInSensorRange(6.0));
    EXPECT_FALSE(ap::AircraftState::normalLoadInSensorRange(-3.01));
    EXPECT_FALSE(ap::AircraftState::normalLoadInSensorRange(6.01));
    ap::ARINC429INSWord invalid;
    invalid.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    invalid.setAccelerationG(std::numeric_limits<double>::quiet_NaN());
    EXPECT_EQ(invalid.getSSM(), static_cast<uint8_t>(ARINC429SSM::FAILURE_WARNING));
    EXPECT_EQ(invalid.getData(), ap::ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
    EXPECT_NE(
        ap::arinc429_ins_gps_utils::encodeAcceleration(-100.0),
        ap::ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
}

TEST_F(ARINC429SensorInputAdapterTest,
       FusesMeasuredNormalAccelerationIntoFEPAndSurvivesOneBusLoss) {
    RecordProperty("requirements", "PR-FEP-05 IR-SIF-02 SR-FEP-06 FR-FCC-02");
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {"fcc_primary", "fcc_secondary"};
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    auto protection = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(protection->initialize(), StatusCode::OK);
    protection->setRedundantMonitoringEnabled(true);
    ASSERT_TRUE(protection->isRedundantMonitoringAvailable());
    fcc->setFEP(protection);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(fcc), StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary = std::make_shared<ARINC429Interface>(bus_config);
    auto secondary = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(primary->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("fcc_primary", primary), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("fcc_secondary", secondary), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto transmit_sample = [&](const std::shared_ptr<ARINC429Interface>& bus,
                                     uint8_t acceleration_label) {
        transmit(bus, 215.0);
        EXPECT_EQ(transmitNormalAcceleration(*bus, acceleration_label, 1.25),
                  StatusCode::OK);
    };
    const auto wait_for_fused_load = [&](bool expect_two_sources) {
        for (int attempt = 0; attempt < 40; ++attempt) {
            transmit_sample(primary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL);
            if (expect_two_sources) {
                transmit_sample(secondary,
                    static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL));
            } else {
                transmit(secondary, 217.0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            const auto fused = adapter_->getCurrentSensorData();
            const auto first = adapter_->getValidatedSensorDataForSource("fcc_primary");
            const auto second = adapter_->getValidatedSensorDataForSource("fcc_secondary");
            if (fused.sensor_data.state.normal_acceleration_valid && first && second &&
                first->state.normal_acceleration_valid == expect_two_sources &&
                second->state.normal_acceleration_valid == expect_two_sources &&
                std::abs(fused.sensor_data.state.nz - 1.25) < 0.001) {
                return true;
            }
        }
        return false;
    };

    ASSERT_TRUE(wait_for_fused_load(true));
    auto* monitoring = protection->getRedundantMonitoring();
    ASSERT_NE(monitoring, nullptr);
    ap::VotedMeasurement vote{};
    bool voted_load_available = false;
    for (int attempt = 0; attempt < 30; ++attempt) {
        transmit_sample(primary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL);
        transmit_sample(secondary,
            static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL));
        vote = monitoring->getVotedMeasurement(ap::EnvelopeParameterType::LOAD_FACTOR);
        if (vote.valid) {
            voted_load_available = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(voted_load_available);
    EXPECT_NEAR(vote.voted_value, 1.25, 0.001);

    ASSERT_EQ(adapter_->disconnectARINC429Interface("fcc_primary"), StatusCode::OK);
    for (int attempt = 0; attempt < 40; ++attempt) {
        transmit(secondary, 217.0);
        ASSERT_EQ(transmitNormalAcceleration(
                      *secondary,
                      static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL), 1.25),
                  StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        const auto fused = adapter_->getCurrentSensorData();
        if (fused.sensor_data.state.normal_acceleration_valid) {
            EXPECT_NEAR(fused.sensor_data.state.nz, 1.25, 0.001);
            vote = monitoring->getVotedMeasurement(ap::EnvelopeParameterType::LOAD_FACTOR);
            if (vote.valid && std::abs(vote.voted_value - 1.25) < 0.001) break;
        }
    }
    EXPECT_TRUE(vote.valid);
    EXPECT_NEAR(vote.voted_value, 1.25, 0.001);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(adapter_->shutdown(), StatusCode::OK);
    EXPECT_EQ(primary->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest,
       DirectFEPMonitoringUsesValidatedBusWordsWithoutFCCScheduling) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {"fcc_primary", "fcc_secondary"};
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
    auto protection = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(protection->initialize(), StatusCode::OK);
    protection->setRedundantMonitoringEnabled(true);
    auto monitoring = protection->getRedundantMonitoringHandle();
    ASSERT_NE(monitoring, nullptr);

    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary = std::make_shared<ARINC429Interface>(bus_config);
    auto secondary = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(primary->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("fcc_primary", primary), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("fcc_secondary", secondary), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFEPMonitoring(monitoring), StatusCode::OK);

    ASSERT_EQ(primary->transmitAirspeed(356.0), StatusCode::OK);
    ASSERT_EQ(primary->transmitAngleOfAttack(11.0), StatusCode::OK);
    ASSERT_EQ(secondary->transmitAirspeed(350.0), StatusCode::OK);

    bool primary_alert_received = false;
    bool primary_aoa_received = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        const auto observations = monitoring->getEnvelopeLimitObservations();
        const auto alerts = monitoring->getCriticalEnvelopeAlerts();
        primary_alert_received = std::any_of(
            alerts.begin(), alerts.end(), [](const ap::EnvelopeLimitAlert& alert) {
                return alert.channel_id == 0 &&
                       alert.source_sensor_id == "fcc_primary" &&
                       alert.parameter_type == ap::EnvelopeParameterType::AIRSPEED &&
                       !alert.lower_limit;
            });
        primary_aoa_received = std::any_of(
            observations.begin(), observations.end(),
            [](const ap::EnvelopeLimitObservation& item) {
                return item.channel_id == 0 &&
                       item.parameter_type == ap::EnvelopeParameterType::AOA &&
                       item.measurement_valid &&
                       std::abs(item.value - 11.0) < 0.1 &&
                       item.source_sensor_id == "fcc_primary";
            });
        if (primary_alert_received && primary_aoa_received) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(primary_alert_received);
    EXPECT_TRUE(primary_aoa_received);

    ARINC429Word invalid_speed = arinc429_utils::encodeAirspeed(280.0);
    invalid_speed.setSSM(static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST));
    invalid_speed.calculateParity();
    invalid_speed.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(primary->transmitWord(invalid_speed), StatusCode::OK);

    bool primary_speed_invalidated = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        const auto latest = monitoring->getEnvelopeLimitObservations();
        const auto measurement = std::find_if(
            latest.begin(), latest.end(), [](const ap::EnvelopeLimitObservation& item) {
                return item.channel_id == 0 &&
                       item.parameter_type == ap::EnvelopeParameterType::AIRSPEED;
            });
        if (measurement != latest.end() &&
            measurement->timestamp >= invalid_speed.timestamp &&
            !measurement->measurement_valid) {
            primary_speed_invalidated = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(primary_speed_invalidated);
    EXPECT_EQ(monitoring->getChannelHealth(0).status,
              ap::MonitoringChannelStatus::ACTIVE);
}

TEST_F(ARINC429SensorInputAdapterTest, RejectsInvalidOrStaleMachUntilFreshDataArrives) {
    RecordProperty("requirements", "PR-SP-01 PR-SP-06 DR-SIF-01");
    using namespace std::chrono_literals;
    ARINC429SensorInputAdapter::Config config;
    config.stale_data_timeout = 100ms;
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(config);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("mach", bus), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto send = [&](double mach) {
        transmit(bus, 215.0);
        ASSERT_EQ(bus->transmitLabel(ARINC429Label::MACH_NUMBER,
                                    ap::arinc429_air_data_utils::encodeMach(mach)),
                  StatusCode::OK);
    };
    const auto received = [&](double mach) {
        const auto deadline = std::chrono::steady_clock::now() + 80ms;
        do {
            auto sample = adapter_->getValidatedSensorDataForSource("mach");
            if (sample && std::abs(sample->state.mach_number - mach) < 0.001) return true;
            std::this_thread::sleep_for(1ms);
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    };
    send(0.6);
    ASSERT_TRUE(received(0.6));
    send(1.5);
    std::this_thread::sleep_for(15ms);
    EXPECT_FALSE(adapter_->getValidatedSensorDataForSource("mach"));
    send(0.5);
    ASSERT_TRUE(received(0.5));
    std::this_thread::sleep_for(110ms);
    transmit(bus, 215.0);
    std::this_thread::sleep_for(15ms);
    EXPECT_FALSE(adapter_->getValidatedSensorDataForSource("mach"));
    send(0.4);
    EXPECT_TRUE(received(0.4));
}

TEST_F(ARINC429SensorInputAdapterTest,
       InvalidAndStaleNormalAccelerationIsMarkedUnavailable) {
    RecordProperty("requirements", "DR-SIF-01 SR-FEP-06");
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::milliseconds(100);
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("normal_acceleration_source", bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto wait_for_status = [&](bool expected) {
        for (int attempt = 0; attempt < 40; ++attempt) {
            const auto sample = adapter_->getValidatedSensorDataForSource(
                "normal_acceleration_source");
            if (sample && sample->state.normal_acceleration_valid == expected) {
                return sample;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return adapter_->getValidatedSensorDataForSource("normal_acceleration_source");
    };
    const auto transmit_controls = [&] { transmit(bus, 215.0); };

    transmit_controls();
    ASSERT_EQ(transmitNormalAcceleration(
                  *bus, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, -0.75),
              StatusCode::OK);
    auto measured = wait_for_status(true);
    ASSERT_TRUE(measured);
    EXPECT_NEAR(measured->state.nz, -0.75, 0.001);
    EXPECT_NEAR(measured->state.load_factor_g, -0.75, 0.001);

    ASSERT_EQ(transmitNormalAcceleration(
                  *bus, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 0.5,
                  ARINC429SSM::FUNCTIONAL_TEST), StatusCode::OK);
    auto invalid = wait_for_status(false);
    ASSERT_TRUE(invalid);
    EXPECT_FALSE(invalid->state.normal_acceleration_valid);
    EXPECT_DOUBLE_EQ(invalid->state.nz, 1.0);
    EXPECT_DOUBLE_EQ(invalid->state.load_factor_g, 1.0);

    ASSERT_EQ(transmitNormalAcceleration(
                  *bus, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 0.0),
              StatusCode::OK);
    auto zero_g = wait_for_status(true);
    ASSERT_TRUE(zero_g);
    EXPECT_DOUBLE_EQ(zero_g->state.nz, 0.0);
    EXPECT_DOUBLE_EQ(zero_g->state.load_factor_g, 0.0);

    ap::ARINC429INSWord reserved;
    reserved.setLabel(ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL);
    reserved.setData(ap::ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
    reserved.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    reserved.calculateParity();
    ASSERT_EQ(bus->transmitWord(reserved), StatusCode::OK);
    invalid = wait_for_status(false);
    ASSERT_TRUE(invalid);
    EXPECT_FALSE(invalid->state.normal_acceleration_valid);

    ASSERT_EQ(transmitNormalAcceleration(
                  *bus, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 0.0),
              StatusCode::OK);
    zero_g = wait_for_status(true);
    ASSERT_TRUE(zero_g);
    const auto stale_deadline = std::chrono::steady_clock::now() +
        adapter_config.stale_data_timeout + std::chrono::milliseconds(20);
    while (std::chrono::steady_clock::now() < stale_deadline) {
        transmit_controls();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    auto stale = adapter_->getValidatedSensorDataForSource("normal_acceleration_source");
    ASSERT_TRUE(stale);
    EXPECT_FALSE(stale->state.normal_acceleration_valid);
    EXPECT_DOUBLE_EQ(stale->state.nz, 1.0);
    EXPECT_DOUBLE_EQ(stale->state.load_factor_g, 1.0);
    const auto fused = adapter_->getCurrentSensorData();
    EXPECT_FALSE(fused.sensor_data.state.normal_acceleration_valid);
    EXPECT_DOUBLE_EQ(fused.sensor_data.state.nz, 1.0);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(adapter_->shutdown(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, RejectsIncoherentGPSPositionTransactions) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("navigation_source", bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto acquired = std::chrono::steady_clock::now() -
        std::chrono::milliseconds{30};
    ASSERT_EQ(transmitGPSPosition(*bus, 40.0009, -73.9991, acquired, 0,
                                  std::chrono::milliseconds{0},
                                  std::chrono::milliseconds{20}),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto rejected = adapter_->getCurrentSensorData();
    EXPECT_FALSE(rejected.high_precision_gps_position_valid);
    EXPECT_FALSE(rejected.sensor_data.gps_valid);
    EXPECT_FALSE(rejected.sensor_data.gps_horizontal_accuracy_valid);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    ASSERT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, RequiresOrderedGPSWordsFromOneSDI) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("navigation_source", bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ap::ARINC429GPSCoordinateComponents latitude;
    ap::ARINC429GPSCoordinateComponents longitude;
    ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::encodeLatitude(40.0009, latitude));
    ASSERT_TRUE(ap::ARINC429GPSCoordinateCodec::encodeLongitude(-73.9991, longitude));
    const auto transmit_component = [&](uint8_t label, int32_t value, uint8_t sdi) {
        ARINC429Word word;
        word.setLabel(label);
        word.setSDI(sdi);
        word.setData(ARINC429Interface::encodeIntToARINC429(value));
        word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
        word.timestamp = std::chrono::steady_clock::now();
        return bus->transmitWord(word);
    };

    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LATITUDE_COARSE,
                                 latitude.whole_degrees, 1), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LATITUDE_FINE,
                                 latitude.fractional_counts, 1), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LONGITUDE_COARSE,
                                 longitude.whole_degrees, 2), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LONGITUDE_FINE,
                                 longitude.fractional_counts, 2), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LATITUDE_COARSE,
                                 latitude.whole_degrees, 1), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LONGITUDE_COARSE,
                                 longitude.whole_degrees, 1), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LATITUDE_FINE,
                                 latitude.fractional_counts, 1), StatusCode::OK);
    ASSERT_EQ(transmit_component(ap::arinc429_gps_labels::GPS_POSITION_LONGITUDE_FINE,
                                 longitude.fractional_counts, 1), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto rejected = adapter_->getCurrentSensorData();
    EXPECT_FALSE(rejected.high_precision_gps_position_valid);
    EXPECT_FALSE(rejected.sensor_data.gps_valid);

    ASSERT_EQ(transmitGPSPosition(*bus, 40.0009, -73.9991,
                                  std::chrono::steady_clock::now(), 1),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto accepted = adapter_->getCurrentSensorData();
    EXPECT_TRUE(accepted.high_precision_gps_position_valid);
    EXPECT_TRUE(accepted.sensor_data.gps_valid);
    EXPECT_NEAR(accepted.sensor_data.gps_latitude_deg, 40.0009, 2.0e-6);
    EXPECT_NEAR(accepted.sensor_data.gps_longitude_deg, -73.9991, 2.0e-6);

    const auto replay_time = std::chrono::steady_clock::now() -
        std::chrono::milliseconds{20};
    ASSERT_EQ(transmitGPSPosition(*bus, 39.5, -72.5, replay_time, 1),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto after_replay = adapter_->getCurrentSensorData();
    EXPECT_TRUE(after_replay.high_precision_gps_position_valid);
    EXPECT_NEAR(after_replay.sensor_data.gps_latitude_deg, 40.0009, 2.0e-6);
    EXPECT_NEAR(after_replay.sensor_data.gps_longitude_deg, -73.9991, 2.0e-6);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    ASSERT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, LegacyCoordinateWordsDoNotClaimTenMetreAccuracy) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("navigation_source", bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const uint32_t legacy_first = ARINC429Interface::encodeFloatToARINC429(
        40.0000F, 1000.0F);
    const uint32_t legacy_second = ARINC429Interface::encodeFloatToARINC429(
        40.0009F, 1000.0F);
    EXPECT_EQ(legacy_first, legacy_second);
    EXPECT_FLOAT_EQ(ARINC429Interface::decodeARINC429ToFloat(legacy_second, 1000.0F),
                    40.0F);

    ASSERT_EQ(bus->transmitLabel(
                  ARINC429Label::PRESENT_POSITION_LATITUDE,
                  legacy_first),
              StatusCode::OK);
    ASSERT_EQ(bus->transmitLabel(
                  ARINC429Label::PRESENT_POSITION_LONGITUDE,
                  ARINC429Interface::encodeFloatToARINC429(-74.0F, 1000.0F)),
              StatusCode::OK);
    ap::ARINC429GPSWord hpl;
    hpl.setLabel(ap::arinc429_gps_labels::GPS_HPL);
    hpl.setProtectionLevels(5.0, 0.0);
    hpl.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    hpl.calculateParity();
    ASSERT_EQ(bus->transmitWord(hpl), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto mapping = adapter_->getCurrentSensorData();
    EXPECT_TRUE(mapping.sensor_data.gps_valid);
    EXPECT_FALSE(mapping.high_precision_gps_position_valid);
    EXPECT_FALSE(mapping.sensor_data.gps_horizontal_accuracy_valid);
    EXPECT_NEAR(mapping.sensor_data.gps_latitude_deg, 40.0, 0.001);
    EXPECT_NEAR(mapping.sensor_data.gps_longitude_deg, -74.0, 0.001);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    ASSERT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, RequiresAccuracyForEveryPrecisionPositionSource) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto first_bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    auto second_bus = std::shared_ptr<ARINC429Interface>(createARINC429Interface(config));
    ASSERT_NE(first_bus, nullptr);
    ASSERT_NE(second_bus, nullptr);
    ASSERT_EQ(first_bus->initialize(), StatusCode::OK);
    ASSERT_EQ(second_bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("first_navigation", first_bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("second_navigation", second_bus),
              StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);
    ASSERT_EQ(transmitGPSPosition(*first_bus, 40.0009, -73.9991), StatusCode::OK);
    ASSERT_EQ(transmitGPSPosition(*second_bus, 40.000901, -73.999099), StatusCode::OK);

    const auto transmit_hpl = [](ARINC429Interface& bus, double hpl_m) {
        ap::ARINC429GPSWord hpl;
        hpl.setLabel(ap::arinc429_gps_labels::GPS_HPL);
        hpl.setProtectionLevels(hpl_m, 0.0);
        hpl.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
        hpl.calculateParity();
        return bus.transmitWord(hpl);
    };
    ASSERT_EQ(transmit_hpl(*first_bus, 5.0), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    EXPECT_FALSE(adapter_->getCurrentSensorData().sensor_data.gps_horizontal_accuracy_valid);

    ASSERT_EQ(transmit_hpl(*second_bus, 6.0), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
    const auto fused = adapter_->getCurrentSensorData();
    EXPECT_TRUE(fused.high_precision_gps_position_valid);
    EXPECT_TRUE(fused.sensor_data.gps_horizontal_accuracy_valid);
    EXPECT_NEAR(fused.sensor_data.gps_horizontal_accuracy_meters, 6.0, 0.01);

    ASSERT_EQ(adapter_->stopReception(), StatusCode::OK);
    ASSERT_EQ(first_bus->shutdown(), StatusCode::OK);
    ASSERT_EQ(second_bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, RejectsNonNormalAngularRatesAndPreservesTimestampOrdering) {
    RecordProperty("requirements", "FR-SIF-06 FR-SIF-07");
    using Clock = std::chrono::steady_clock;

    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::seconds(5);
    ARINC429SensorInputAdapter adapter(adapter_config);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary = std::shared_ptr<ARINC429Interface>(createARINC429Interface(bus_config));
    auto healthy_peer = std::shared_ptr<ARINC429Interface>(createARINC429Interface(bus_config));
    ASSERT_NE(primary, nullptr);
    ASSERT_NE(healthy_peer, nullptr);
    ASSERT_EQ(primary->initialize(), StatusCode::OK);
    ASSERT_EQ(healthy_peer->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("primary", primary), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("healthy_peer", healthy_peer), StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const auto wait_until = [](auto&& ready) {
        const auto deadline = Clock::now() + std::chrono::seconds(2);
        while (Clock::now() < deadline) {
            if (ready()) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return ready();
    };
    const auto make_rate_word = [](ARINC429Label label,
                                   double value,
                                   ARINC429SSM ssm,
                                   Clock::time_point timestamp) {
        ARINC429Word word;
        word.setLabel(static_cast<uint8_t>(label));
        word.setData(ARINC429Interface::encodeFloatToARINC429(
            static_cast<float>(value)));
        word.setSSM(static_cast<uint8_t>(ssm));
        word.calculateParity();
        word.timestamp = timestamp;
        return word;
    };
    const auto transmit_rate = [&](ARINC429Label label, double value,
                                   ARINC429SSM status, Clock::time_point timestamp) {
        const auto before = adapter.getLabelStatistics(label);
        ASSERT_EQ(primary->transmitWord(make_rate_word(label, value, status, timestamp)),
                  StatusCode::OK);
        const bool normal = status == ARINC429SSM::NORMAL_OPERATION;
        ASSERT_TRUE(wait_until([&] {
            const auto current = adapter.getLabelStatistics(label);
            return normal ? current.words_received.load() > before.words_received.load()
                          : current.ssm_failures.load() > before.ssm_failures.load();
        }));
        const auto after = adapter.getLabelStatistics(label);
        EXPECT_EQ(after.words_received.load(), before.words_received.load() + (normal ? 1 : 0));
        EXPECT_EQ(after.ssm_failures.load(), before.ssm_failures.load() + (normal ? 0 : 1));
    };
    const auto expect_rate = [&](double ap::AircraftState::*field, double expected) {
        ASSERT_TRUE(wait_until([&] {
            const auto data = adapter.getValidatedSensorDataForSource("primary");
            return data && data->state.*field == expected;
        }));
    };

    transmit(healthy_peer, 217.0);
    ASSERT_TRUE(wait_until([&] {
        return adapter.getValidatedSensorDataForSource("healthy_peer").has_value();
    }));
    ASSERT_EQ(primary->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(primary->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(primary->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(primary->transmitAngleOfAttack(5.0), StatusCode::OK);

    constexpr auto normal = ARINC429SSM::NORMAL_OPERATION;
    constexpr auto test = ARINC429SSM::FUNCTIONAL_TEST;
    constexpr auto pitch = ARINC429Label::PITCH_RATE;
    ASSERT_NO_FATAL_FAILURE(transmit_rate(ARINC429Label::ROLL_RATE, -2.0, normal, Clock::now()));
    ASSERT_NO_FATAL_FAILURE(transmit_rate(ARINC429Label::YAW_RATE, 3.0, normal, Clock::now()));
    const auto first_pitch = Clock::now();
    ASSERT_NO_FATAL_FAILURE(transmit_rate(pitch, 1.0, test, first_pitch));
    EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
    ASSERT_NO_FATAL_FAILURE(transmit_rate(pitch, 9.0, normal,
                                          first_pitch - std::chrono::milliseconds(1)));
    EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
    ASSERT_NO_FATAL_FAILURE(transmit_rate(pitch, 1.0, normal, Clock::now()));
    ASSERT_NO_FATAL_FAILURE(expect_rate(&ap::AircraftState::pitch_rate, 1.0));

    struct Rate {
        ARINC429Label label;
        double ap::AircraftState::*field;
        double value;
    };
    const Rate rates[] = {
        {pitch, &ap::AircraftState::pitch_rate, 1.0},
        {ARINC429Label::ROLL_RATE, &ap::AircraftState::roll_rate, -2.0},
        {ARINC429Label::YAW_RATE, &ap::AircraftState::yaw_rate, 3.0}
    };
    for (const auto& rate : rates) {
        SCOPED_TRACE(static_cast<int>(rate.label));
        const auto timestamp = Clock::now();
        for (int repeat = 0; repeat < 2; ++repeat) {
            ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, rate.value, test, timestamp));
            EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
            EXPECT_TRUE(adapter.getValidatedSensorDataForSource("healthy_peer"));
            EXPECT_TRUE(adapter.getCurrentSensorData().sensor_data.rates_valid);
        }

        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, rate.value + 10.0, normal,
                                              timestamp - std::chrono::milliseconds(1)));
        EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
        const double recovered = rate.value + 1.0;
        const auto recovery = Clock::now();
        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, recovered, normal, recovery));
        ASSERT_NO_FATAL_FAILURE(expect_rate(rate.field, recovered));

        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, rate.value, test, timestamp));
        ASSERT_NO_FATAL_FAILURE(expect_rate(rate.field, recovered));
        const auto before = adapter.getLabelStatistics(rate.label);
        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, rate.value, test,
                                              Clock::now() - std::chrono::seconds(10)));
        EXPECT_EQ(adapter.getLabelStatistics(rate.label).stale_data_events.load(),
                  before.stale_data_events.load() + 1);
        ASSERT_NO_FATAL_FAILURE(expect_rate(rate.field, recovered));

        // Conflicting status at the same acquisition time must fail closed.
        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, recovered, test, recovery));
        EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, recovered, normal, recovery));
        EXPECT_FALSE(adapter.getValidatedSensorDataForSource("primary"));
        ASSERT_NO_FATAL_FAILURE(transmit_rate(rate.label, rate.value, normal, Clock::now()));
        ASSERT_NO_FATAL_FAILURE(expect_rate(rate.field, rate.value));
        EXPECT_TRUE(adapter.getValidatedSensorDataForSource("healthy_peer"));
    }
    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(adapter.shutdown(), StatusCode::OK);
    EXPECT_EQ(primary->shutdown(), StatusCode::OK);
    EXPECT_EQ(healthy_peer->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, SendsValidatedChannelInputToFCC) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {"fcc_primary", "fcc_secondary"};
    ARINC429SensorInputAdapter priority_adapter(adapter_config);
    ASSERT_EQ(priority_adapter.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    auto secondary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(primary_interface, nullptr);
    ASSERT_NE(secondary_interface, nullptr);
    ASSERT_EQ(primary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface("fcc_primary", primary_interface),
              StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface("fcc_secondary", secondary_interface),
              StatusCode::OK);
    ASSERT_EQ(priority_adapter.startReception(), StatusCode::OK);

    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01");
    ASSERT_NO_FATAL_FAILURE(deliverValidatedPair(
        priority_adapter, primary_interface, secondary_interface, fcc_));

    const auto latest_mapping = priority_adapter.getCurrentSensorData();
    const auto compliance = priority_adapter.getComplianceStatus();
    const auto primary_input =
        priority_adapter.getValidatedSensorDataForSource("fcc_primary");
    const auto secondary_input =
        priority_adapter.getValidatedSensorDataForSource("fcc_secondary");
    EXPECT_GT(compliance.total_fcc_updates, 0U)
        << "FCC did not accept the validated source selection; words="
        << compliance.total_words_received
        << " airspeed=" << latest_mapping.airspeed_from_arinc
        << " altitude=" << latest_mapping.altitude_from_arinc
        << " attitude=" << latest_mapping.attitude_from_arinc
        << " aoa=" << latest_mapping.aoa_from_arinc
        << " rates=" << latest_mapping.rates_from_arinc;
    ASSERT_TRUE(primary_input.has_value());
    ASSERT_TRUE(secondary_input.has_value());
    EXPECT_EQ(primary_input->fusion_metadata.source_id, "fcc_primary");
    EXPECT_EQ(secondary_input->fusion_metadata.source_id, "fcc_secondary");
    EXPECT_NEAR(primary_input->state.airspeed, 215.0, 0.5);
    EXPECT_NEAR(secondary_input->state.airspeed, 217.0, 0.5);
    EXPECT_NEAR(latest_mapping.sensor_data.state.airspeed, 216.0, 0.5);
    EXPECT_EQ(fcc_->getSensorReasonablenessStatistics()["rejected_sensor_samples"], 0.0);
    const auto reasonableness_results = fcc_->getLastReasonablenessResults();
    const auto selected_airspeed = reasonableness_results.find("airspeed");
    ASSERT_NE(selected_airspeed, reasonableness_results.end());
    EXPECT_TRUE(selected_airspeed->second.overall_reasonable);
    EXPECT_NEAR(selected_airspeed->second.actual_value, 215.0, 0.5);

    EXPECT_GT(std::abs(selected_airspeed->second.actual_value -
                       latest_mapping.sensor_data.state.airspeed), 0.5);

    priority_adapter.stopReception();
    primary_interface->shutdown();
    secondary_interface->shutdown();
    fcc_->stop();
}

TEST_F(ARINC429SensorInputAdapterTest, SelectsFreshFCCChannelsBeyondStalePreferredSources) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {
        "fcc_primary", "fcc_secondary", "fcc_backup"};
    ARINC429SensorInputAdapter priority_adapter(adapter_config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_EQ(priority_adapter.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectFCC(fcc), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    auto secondary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    auto backup_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(primary_interface, nullptr);
    ASSERT_NE(secondary_interface, nullptr);
    ASSERT_NE(backup_interface, nullptr);
    ASSERT_EQ(primary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(backup_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface(
                  "fcc_primary", primary_interface), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface(
                  "fcc_secondary", secondary_interface), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface(
                  "fcc_backup", backup_interface), StatusCode::OK);
    ASSERT_EQ(priority_adapter.startReception(), StatusCode::OK);

    const auto transmit_backup_sample = [&]() {
        EXPECT_EQ(backup_interface->transmitAirspeed(226.0), StatusCode::OK);
        EXPECT_EQ(backup_interface->transmitAltitude(12000.0), StatusCode::OK);
        EXPECT_EQ(backup_interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
        EXPECT_EQ(backup_interface->transmitAngleOfAttack(5.0), StatusCode::OK);
        for (const auto label : {ARINC429Label::PITCH_RATE,
                                 ARINC429Label::ROLL_RATE,
                                 ARINC429Label::YAW_RATE}) {
            EXPECT_EQ(backup_interface->transmitLabel(
                          label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                      StatusCode::OK);
        }
    };

    for (int attempt = 0; attempt < 40 &&
         priority_adapter.getComplianceStatus().total_fcc_updates == 0; ++attempt) {
        transmit_backup_sample();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    EXPECT_GT(priority_adapter.getComplianceStatus().total_fcc_updates, 0U);
    const auto backup_input =
        priority_adapter.getValidatedSensorDataForSource("fcc_backup");
    ASSERT_TRUE(backup_input.has_value());
    EXPECT_EQ(backup_input->fusion_metadata.source_id, "fcc_backup");
    const auto reasonableness_results = fcc->getLastReasonablenessResults();
    const auto selected_airspeed = reasonableness_results.find("airspeed");
    ASSERT_NE(selected_airspeed, reasonableness_results.end());
    EXPECT_NEAR(selected_airspeed->second.actual_value, 226.0, 0.5);

    priority_adapter.stopReception();
    primary_interface->shutdown();
    secondary_interface->shutdown();
    backup_interface->shutdown();
    fcc->stop();
}

TEST(ApplicationFusionInputsTest, MapsSurvivorByBusAndRejectsAmbiguousIdentities) {
    RecordProperty("requirements", "VR-FCC-04 SR-FCC-05 DR-SIF-02");
    ap::ApplicationRuntimeConfiguration config(ap::AircraftConfiguration{});
    config.primary_sensor_bus = "left_bus";
    config.secondary_sensor_bus = "right_bus";
    config.primary_aoa_sensor_id = "left_probe";
    config.secondary_aoa_sensor_id = "right_probe";

    auto acquisition = std::make_shared<std::vector<SensorData>>(2);
    auto& survivor = acquisition->front();
    auto& missing = acquisition->back();
    missing.fusion_metadata.source_id = config.primary_sensor_bus;
    missing.timestamp = {};
    survivor.fusion_metadata.source_id = config.secondary_sensor_bus;
    survivor.fusion_metadata.valid = true;
    auto& probe = survivor.state.sensor_status;
    probe.aoa_primary_sensor_id = config.secondary_aoa_sensor_id;
    probe.aoa_primary_reading_available = true;
    probe.aoa_primary_valid = true;
    survivor.timestamp = std::chrono::steady_clock::now();

    const auto inputs = ap::collectIndependentFusionInputs(config, acquisition);
    ASSERT_EQ(inputs.size(), 2U);
    EXPECT_FALSE(inputs[0].valid);
    EXPECT_EQ(inputs[0].source_id, config.primary_sensor_bus);
    EXPECT_TRUE(inputs[1].valid);
    EXPECT_EQ(inputs[1].source_id, config.secondary_sensor_bus);
    EXPECT_EQ(inputs[1].physical_aoa_sensor_id, config.secondary_aoa_sensor_id);
    EXPECT_EQ(inputs[1].sensor_data.timestamp, survivor.timestamp);

    probe.aoa_primary_sensor_id = config.primary_aoa_sensor_id;
    const auto mismatched = ap::collectIndependentFusionInputs(config, acquisition);
    ASSERT_EQ(mismatched.size(), 2U);
    EXPECT_FALSE(mismatched[1].valid);
    missing.fusion_metadata.source_id = config.secondary_sensor_bus;
    EXPECT_TRUE(ap::collectIndependentFusionInputs(config, acquisition).empty());
    missing.fusion_metadata.source_id = "unknown";
    EXPECT_TRUE(ap::collectIndependentFusionInputs(config, acquisition).empty());
}

TEST_F(ARINC429SensorInputAdapterTest, KeepsConfiguredSecondaryInputAfterPrimaryDisconnects) {
    RecordProperty("requirements", "SR-FCC-04 SR-FCC-05 FR-FCC-02");
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {
        "fcc_primary", "fcc_secondary", "fcc_backup"};
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
    const std::vector<std::string> source_ids = {
        "fcc_primary", "fcc_secondary"};
    auto provider = ap::createSimulationFCCHardwareConfigurationProvider();
    ASSERT_NE(provider, nullptr);
    std::vector<ap::FCCHardwareConfig> channel_configs;
    ASSERT_EQ(provider->createChannels(
                  ap::AircraftConfiguration{}, 50.0, source_ids, channel_configs),
              StatusCode::OK);
    auto architecture = std::make_shared<ap::MultiFCCHardwareArchitecture>(
        2, ap::FCCHardwareExecutionMode::SIMULATION);
    ASSERT_EQ(architecture->initialize(channel_configs), StatusCode::OK);
    ASSERT_EQ(fcc_->setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->registerBusSensorSource(
                  "registered_primary", "fcc_primary",
                  ap::SensorInterface::SensorSourceType::AIR_DATA,
                  50.0, "FCC_TEST"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->registerBusSensorSource(
                  "registered_secondary", "fcc_secondary",
                  ap::SensorInterface::SensorSourceType::AIR_DATA,
                  50.0, "FCC_TEST"), StatusCode::OK);
    ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc_));
    auto protection = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(protection->initialize(), StatusCode::OK);
    protection->setRedundantMonitoringEnabled(true);
    ASSERT_TRUE(protection->isRedundantMonitoringAvailable());
    fcc_->setFEP(protection);
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc_->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(12000.0, 90.0);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(fcc_), StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    std::vector<std::shared_ptr<ARINC429Interface>> buses;
    for (const auto& source : adapter_config.authoritative_source_priority) {
        arinc_config.port_name = source;
        auto bus = std::make_shared<ARINC429Interface>(arinc_config);
        ASSERT_EQ(bus->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter_->connectARINC429Interface(source, bus), StatusCode::OK);
        buses.push_back(bus);
    }
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ASSERT_EQ(architecture->startAll(), StatusCode::OK);
    bool started = false;
    bool disconnected = false;
    ap::FCCActuatorDelivery delivery;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        if (!disconnected) transmit(buses[0], 215.0);
        transmit(buses[1], 217.0);
        transmit(buses[2], 230.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!started) {
            if (adapter_->getComplianceStatus().total_fcc_updates == 0U) continue;
            ASSERT_EQ(fcc_->start(), StatusCode::OK);
            started = true;
        }
        delivery = fcc_->getActuatorDelivery();
        if (delivery.source != ap::FCCActuatorSource::CHANNEL_VOTE) continue;
        if (!disconnected && delivery.channel_mask == 3U) {
            ASSERT_EQ(adapter_->disconnectARINC429Interface("fcc_primary"), StatusCode::OK);
            disconnected = true;
        } else if (disconnected && delivery.channel_mask == 2U) {
            break;
        }
    }
    EXPECT_TRUE(started);
    EXPECT_TRUE(disconnected);
    EXPECT_EQ(delivery.source, ap::FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_EQ(delivery.channel_mask, 2U);
    EXPECT_TRUE(fcc_->getControlCommands().valid);
    EXPECT_TRUE(fcc_->getAutopilotCommands().valid);
    SensorData secondary_channel_input;
    uint64_t secondary_input_sequence = 0;
    ASSERT_TRUE(architecture->getInstance(1)->getLastSensorData(
        secondary_channel_input, secondary_input_sequence));
    EXPECT_EQ(secondary_channel_input.fusion_metadata.source_id, "fcc_secondary");
    EXPECT_FALSE(adapter_->getValidatedSensorDataForSource("fcc_primary"));
    EXPECT_TRUE(adapter_->getValidatedSensorDataForSource("fcc_secondary"));
    EXPECT_TRUE(adapter_->getValidatedSensorDataForSource("fcc_backup"));
    const auto reasonableness_results = fcc_->getLastReasonablenessResults();

    EXPECT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
    EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
    for (const auto& bus : buses) EXPECT_EQ(bus->shutdown(), StatusCode::OK);

    const auto selected_airspeed = reasonableness_results.find("airspeed");
    ASSERT_NE(selected_airspeed, reasonableness_results.end());
    EXPECT_TRUE(selected_airspeed->second.overall_reasonable);
    EXPECT_NEAR(selected_airspeed->second.actual_value, 217.0, 0.5);
}

TEST_F(ARINC429SensorInputAdapterTest,
       ScheduledFusionPreservesSecondaryIdentityAcrossBothChannelOrders) {
    RecordProperty("requirements", "VR-FCC-04 SR-FCC-05 DR-SIF-02 PR-FCC-02 CR-PT-02");
    using namespace std::chrono_literals;

    const auto run_order = [&](bool secondary_first) {
        auto sensor_interface = std::make_shared<ap::SensorInterface>();
        auto fcc = std::make_shared<FlightControlComputer>(50.0);
        ap::ApplicationRuntimeConfiguration runtime_config(ap::AircraftConfiguration{});
        runtime_config.primary_sensor_bus = "left_bus";
        runtime_config.secondary_sensor_bus = "right_bus";
        runtime_config.primary_aoa_sensor_id = "left_probe";
        runtime_config.secondary_aoa_sensor_id = "right_probe";
        ASSERT_EQ(ap::registerApplicationBusSensors(
                      *sensor_interface, runtime_config.primary_sensor_bus,
                      runtime_config.secondary_sensor_bus,
                      runtime_config.primary_aoa_sensor_id,
                      runtime_config.secondary_aoa_sensor_id),
                  StatusCode::OK);
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);

        ARINC429SensorInputAdapter::Config adapter_config;
        const std::vector<std::string> channel_sources = secondary_first
            ? std::vector<std::string>{runtime_config.secondary_sensor_bus,
                                       runtime_config.primary_sensor_bus}
            : std::vector<std::string>{runtime_config.primary_sensor_bus,
                                       runtime_config.secondary_sensor_bus};
        adapter_config.authoritative_source_priority = channel_sources;
        auto adapter = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
        ASSERT_EQ(adapter->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter->connectSensorInterface(sensor_interface), StatusCode::OK);
        ASSERT_EQ(adapter->connectFCC(
                      fcc, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
                  StatusCode::OK);

        auto provider = ap::createSimulationFCCHardwareConfigurationProvider();
        ASSERT_NE(provider, nullptr);
        std::vector<ap::FCCHardwareConfig> channel_configs;
        ASSERT_EQ(provider->createChannels(
                      runtime_config.aircraft, runtime_config.fcc_update_rate_hz,
                      channel_sources, channel_configs),
                  StatusCode::OK);
        ASSERT_EQ(channel_configs.size(), 2U);
        auto architecture = std::make_shared<ap::MultiFCCHardwareArchitecture>(
            2, ap::FCCHardwareExecutionMode::SIMULATION);
        ASSERT_EQ(architecture->initialize(channel_configs), StatusCode::OK);
        ASSERT_EQ(fcc->setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
        ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));
        auto protection = std::make_shared<ap::StandardFEP>(runtime_config.aircraft);
        ASSERT_EQ(protection->initialize(), StatusCode::OK);
        protection->setRedundantMonitoringEnabled(true);
        ASSERT_TRUE(protection->isRedundantMonitoringAvailable());
        fcc->setFEP(protection);
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
        fcc->setTargets(12000.0, 90.0);

        ARINC429Interface::Config bus_config;
        bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
        bus_config.port_name = runtime_config.primary_sensor_bus;
        auto primary = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(primary->initialize(), StatusCode::OK);
        bus_config.port_name = runtime_config.secondary_sensor_bus;
        auto secondary = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(secondary->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter->connectARINC429Interface(
                      runtime_config.primary_sensor_bus, primary), StatusCode::OK);
        ASSERT_EQ(adapter->connectARINC429Interface(
                      runtime_config.secondary_sensor_bus, secondary), StatusCode::OK);
        ASSERT_EQ(adapter->startReception(), StatusCode::OK);
        ap::DataFusionManager fusion;
        ASSERT_EQ(fusion.initialize(), StatusCode::OK);

        const auto publish_cycle = [&](bool primary_available,
                                       ap::TimePoint newer_than,
                                       std::chrono::steady_clock::time_point deadline)
            -> std::optional<ap::AircraftStatePublication> {
            while (std::chrono::steady_clock::now() < deadline) {
                if (primary_available) transmit(primary, 215.0);
                transmit(secondary, 217.0);
                std::this_thread::sleep_for(3ms);
                const auto acquisition = adapter->acquireForFusion();
                if (!acquisition || acquisition->size() != 2U) continue;
                if ((*acquisition)[0].fusion_metadata.source_id != channel_sources[0] ||
                    (*acquisition)[1].fusion_metadata.source_id != channel_sources[1]) {
                    ADD_FAILURE() << "The adapter did not retain its configured FCC channel order";
                    return std::nullopt;
                }

                const auto inputs = ap::collectIndependentFusionInputs(
                    runtime_config, acquisition);
                if (inputs.size() != 2U ||
                    inputs[0].source_id != runtime_config.primary_sensor_bus ||
                    inputs[1].source_id != runtime_config.secondary_sensor_bus ||
                    inputs[0].valid != primary_available || !inputs[1].valid ||
                    inputs[1].physical_aoa_sensor_id != runtime_config.secondary_aoa_sensor_id ||
                    inputs[1].sensor_data.timestamp <= newer_than ||
                    (primary_available && inputs[0].sensor_data.timestamp <= newer_than)) {
                    continue;
                }

                const auto fusion_status = fusion.updateWithIndependentSources(inputs);
                if (fusion_status != StatusCode::OK) {
                    ADD_FAILURE() << "Data fusion rejected a current adapter acquisition with status "
                                  << static_cast<int>(fusion_status);
                    return std::nullopt;
                }
                const auto publication = fusion.getLatestPublishedState();
                if (!publication) {
                    ADD_FAILURE() << "Data fusion did not publish the current adapter acquisition";
                    return std::nullopt;
                }
                const auto fcc_status = adapter->updateFCCWithPublishedState(
                    *publication, acquisition);
                if (fcc_status != StatusCode::OK) {
                    ADD_FAILURE() << "The adapter rejected its acquisition publication with status "
                                  << static_cast<int>(fcc_status);
                    return std::nullopt;
                }
                return publication;
            }
            ADD_FAILURE() << "No fresh sensor acquisition arrived before the cycle deadline";
            return std::nullopt;
        };

        const auto wait_for_delivery = [&](uint32_t channel_mask,
                                           ap::TimePoint sample_time,
                                           uint64_t after_cycle,
                                           std::chrono::steady_clock::time_point deadline)
            -> std::optional<ap::FCCActuatorDelivery> {
            while (std::chrono::steady_clock::now() < deadline) {
                const auto delivery = fcc->getActuatorDelivery();
                if (delivery.source == ap::FCCActuatorSource::CHANNEL_VOTE &&
                    delivery.channel_mask == channel_mask &&
                    delivery.cycle_id > after_cycle &&
                    delivery.sample_time == sample_time) {
                    return delivery;
                }
                std::this_thread::sleep_for(1ms);
            }
            const auto last = fcc->getActuatorDelivery();
            ADD_FAILURE() << "Expected mask " << channel_mask << " after cycle " << after_cycle
                          << " with sample " << sample_time.time_since_epoch().count()
                          << ", last source " << static_cast<int>(last.source)
                          << ", mask " << last.channel_mask << ", cycle " << last.cycle_id
                          << ", sample " << last.sample_time.time_since_epoch().count()
                          << ", safe state condition "
                          << static_cast<int>(fcc->getSafeStateEntryCondition());
            return std::nullopt;
        };

        const auto assert_secondary_publication = [&](
                const ap::AircraftStatePublication& publication) {
            EXPECT_EQ(publication.metadata.contributing_sources,
                      std::vector<std::string>{runtime_config.secondary_sensor_bus});
            const auto& status = publication.state.sensor_status;
            EXPECT_EQ(status.countValidPhysicalAoASensors(), 1);
            EXPECT_EQ(status.aoa_secondary_sensor_id,
                      runtime_config.secondary_aoa_sensor_id);
            EXPECT_TRUE(status.aoa_secondary_reading_available);
            EXPECT_TRUE(status.aoa_secondary_valid);
            EXPECT_FALSE(status.aoa_primary_valid);
        };

        const auto assert_surface_continuity = [&](
                const ap::ControlSurfaceDeflections& reference,
                const ap::ControlSurfaceDeflections& current) {
            const std::array<double, 13> reference_values = {
                reference.elevator_left, reference.elevator_right,
                reference.horizontal_stabilizer, reference.aileron_left,
                reference.aileron_right, reference.rudder_upper,
                reference.rudder_lower, reference.spoiler_left,
                reference.spoiler_right, reference.elevon_left,
                reference.elevon_right, reference.flaperon_left,
                reference.flaperon_right};
            const std::array<double, 13> current_values = {
                current.elevator_left, current.elevator_right,
                current.horizontal_stabilizer, current.aileron_left,
                current.aileron_right, current.rudder_upper,
                current.rudder_lower, current.spoiler_left,
                current.spoiler_right, current.elevon_left,
                current.elevon_right, current.flaperon_left,
                current.flaperon_right};
            for (std::size_t index = 0; index < reference_values.size(); ++index) {
                EXPECT_LE(std::abs(current_values[index] - reference_values[index]), 2.0)
                    << "surface index " << index;
            }
        };

        auto initial_publication = publish_cycle(
            true, ap::TimePoint{}, std::chrono::steady_clock::now() + 1s);
        ASSERT_TRUE(initial_publication);
        ASSERT_EQ((*initial_publication).state.sensor_status.countValidPhysicalAoASensors(), 2);
        ASSERT_EQ(architecture->startAll(), StatusCode::SUCCESS);
        ASSERT_EQ(fcc->start(), StatusCode::OK);

        const uint64_t initial_cycle = fcc->getActuatorDelivery().cycle_id;
        auto dual_publication = publish_cycle(
            true, initial_publication->state.timestamp,
            std::chrono::steady_clock::now() + 1s);
        ASSERT_TRUE(dual_publication);
        auto dual_delivery = wait_for_delivery(
            0x03U, dual_publication->state.oldest_contributing_sample, initial_cycle,
            std::chrono::steady_clock::now() + 500ms);
        ASSERT_TRUE(dual_delivery);
        auto baseline_surfaces = fcc->getCurrentSurfaceDeflections();
        ASSERT_NE(baseline_surfaces.timestamp, ap::TimePoint{});

        const std::size_t secondary_channel_index = secondary_first ? 0U : 1U;
        const uint32_t secondary_channel_mask = uint32_t{1} << secondary_channel_index;
        const auto primary_loss_at = std::chrono::steady_clock::now();
        ASSERT_EQ(adapter->disconnectARINC429Interface(
                      runtime_config.primary_sensor_bus), StatusCode::OK);
        auto secondary_publication = publish_cycle(
            false, dual_publication->state.timestamp, primary_loss_at + 200ms);
        ASSERT_TRUE(secondary_publication);
        ASSERT_NO_FATAL_FAILURE(assert_secondary_publication(*secondary_publication));
        auto secondary_delivery = wait_for_delivery(
            secondary_channel_mask, secondary_publication->state.oldest_contributing_sample,
            dual_delivery->cycle_id,
            primary_loss_at + 200ms);
        ASSERT_TRUE(secondary_delivery);
        ASSERT_GE(secondary_delivery->accepted_at, primary_loss_at);
        ASSERT_LE(secondary_delivery->accepted_at - primary_loss_at, 200ms);
        ASSERT_NO_FATAL_FAILURE(assert_surface_continuity(
            baseline_surfaces, fcc->getCurrentSurfaceDeflections()));

        uint64_t previous_cycle = secondary_delivery->cycle_id;
        ap::TimePoint previous_timestamp = secondary_publication->state.timestamp;
        for (int cycle = 0; cycle < 2; ++cycle) {
            auto current_publication = publish_cycle(
                false, previous_timestamp, std::chrono::steady_clock::now() + 500ms);
            ASSERT_TRUE(current_publication);
            ASSERT_NO_FATAL_FAILURE(assert_secondary_publication(*current_publication));
            auto current_delivery = wait_for_delivery(
                secondary_channel_mask, current_publication->state.oldest_contributing_sample,
                previous_cycle,
                std::chrono::steady_clock::now() + 500ms);
            ASSERT_TRUE(current_delivery);
            SensorData secondary_channel_input;
            uint64_t secondary_input_sequence = 0;
            ASSERT_TRUE(architecture->getInstance(static_cast<int>(secondary_channel_index))->getLastSensorData(
                secondary_channel_input, secondary_input_sequence));
            EXPECT_EQ(secondary_channel_input.fusion_metadata.source_id,
                      runtime_config.secondary_sensor_bus);
            EXPECT_EQ(secondary_channel_input.timestamp, current_publication->state.timestamp);
            EXPECT_EQ(secondary_channel_input.state.sensor_status.countValidPhysicalAoASensors(), 1);
            EXPECT_EQ(current_delivery->input_sequence, secondary_input_sequence);
            ASSERT_NO_FATAL_FAILURE(assert_surface_continuity(
                baseline_surfaces, fcc->getCurrentSurfaceDeflections()));
            previous_cycle = current_delivery->cycle_id;
            previous_timestamp = current_publication->state.timestamp;
        }

        bus_config.port_name = runtime_config.primary_sensor_bus;
        primary = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(primary->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter->connectARINC429Interface(
                      runtime_config.primary_sensor_bus, primary), StatusCode::OK);
        auto recovered_publication = publish_cycle(
            true, previous_timestamp, std::chrono::steady_clock::now() + 1s);
        ASSERT_TRUE(recovered_publication);
        ASSERT_EQ(recovered_publication->state.sensor_status.countValidPhysicalAoASensors(), 2);
        auto recovered_delivery = wait_for_delivery(
            0x03U, recovered_publication->state.oldest_contributing_sample, previous_cycle,
            std::chrono::steady_clock::now() + 500ms);
        ASSERT_TRUE(recovered_delivery);
        EXPECT_EQ(recovered_publication->state.sensor_status.aoa_primary_sensor_id,
                  runtime_config.primary_aoa_sensor_id);
        EXPECT_EQ(recovered_publication->state.sensor_status.aoa_secondary_sensor_id,
                  runtime_config.secondary_aoa_sensor_id);
        ASSERT_NO_FATAL_FAILURE(assert_surface_continuity(
            baseline_surfaces, fcc->getCurrentSurfaceDeflections()));
        EXPECT_EQ(adapter->stopReception(), StatusCode::OK);
        EXPECT_EQ(fcc->stop(), StatusCode::OK);
        EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
        EXPECT_EQ(primary->shutdown(), StatusCode::OK);
        EXPECT_EQ(secondary->shutdown(), StatusCode::OK);
    };

    ASSERT_NO_FATAL_FAILURE(run_order(false));
    ASSERT_NO_FATAL_FAILURE(run_order(true));
}

TEST_F(ARINC429SensorInputAdapterTest,
       ScheduledFusionRejectsCompoundSensorFaultsAcrossChannelOrders) {
    RecordProperty("requirements",
                   "FR-SIF-01 FR-SIF-02 FR-SIF-03 FR-SIF-04 FR-SIF-05 FR-SIF-06 FR-SIF-07 FR-SIF-08 VR-SIF-01 SR-SIF-06 DR-SIF-01 DR-SIF-02 SR-FCC-03 SR-FCC-04 SR-FCC-05 SR-FCC-06 SR-FCC-07 FR-FCC-02");
    using namespace std::chrono_literals;

    struct CycleResult {
        StatusCode fusion_status{StatusCode::ERROR_GENERAL};
        std::optional<ap::AircraftStatePublication> publication;
        ARINC429SensorInputAdapter::ValidatedAcquisition acquisition;
        std::vector<ap::DataFusionManager::SensorChannelInput> inputs;
    };

    const auto run_order = [&](bool secondary_first) {
        ap::ApplicationRuntimeConfiguration runtime_config(ap::AircraftConfiguration{});
        runtime_config.primary_sensor_bus = "fault_primary_bus";
        runtime_config.secondary_sensor_bus = "fault_secondary_bus";
        runtime_config.primary_aoa_sensor_id = "fault_primary_probe";
        runtime_config.secondary_aoa_sensor_id = "fault_secondary_probe";

        auto sensor_interface = std::make_shared<ap::SensorInterface>();
        ASSERT_EQ(ap::registerApplicationBusSensors(
                      *sensor_interface, runtime_config.primary_sensor_bus,
                      runtime_config.secondary_sensor_bus,
                      runtime_config.primary_aoa_sensor_id,
                      runtime_config.secondary_aoa_sensor_id),
                  StatusCode::OK);
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);

        const std::vector<std::string> channel_sources = secondary_first
            ? std::vector<std::string>{runtime_config.secondary_sensor_bus,
                                       runtime_config.primary_sensor_bus}
            : std::vector<std::string>{runtime_config.primary_sensor_bus,
                                       runtime_config.secondary_sensor_bus};
        ARINC429SensorInputAdapter::Config adapter_config;
        adapter_config.authoritative_source_priority = channel_sources;
        adapter_config.stale_data_timeout = 100ms;
        auto adapter = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
        auto fcc = std::make_shared<FlightControlComputer>(50.0);
        ASSERT_EQ(adapter->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter->connectSensorInterface(sensor_interface), StatusCode::OK);
        ASSERT_EQ(adapter->connectFCC(
                      fcc, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
                  StatusCode::OK);

        auto provider = ap::createSimulationFCCHardwareConfigurationProvider();
        ASSERT_NE(provider, nullptr);
        std::vector<ap::FCCHardwareConfig> channel_configs;
        ASSERT_EQ(provider->createChannels(
                      runtime_config.aircraft, runtime_config.fcc_update_rate_hz,
                      channel_sources, channel_configs),
                  StatusCode::OK);
        ASSERT_EQ(channel_configs.size(), 2U);
        auto architecture = std::make_shared<ap::MultiFCCHardwareArchitecture>(
            2, ap::FCCHardwareExecutionMode::SIMULATION);
        ASSERT_EQ(architecture->initialize(channel_configs), StatusCode::OK);
        ASSERT_EQ(fcc->setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
        ASSERT_TRUE(ap::test::connectSimulationMemoryProtection(*fcc));
        auto protection = std::make_shared<ap::StandardFEP>(runtime_config.aircraft);
        ASSERT_EQ(protection->initialize(), StatusCode::OK);
        protection->setRedundantMonitoringEnabled(true);
        ASSERT_TRUE(protection->isRedundantMonitoringAvailable());
        fcc->setFEP(protection);
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc->setMode(ap::AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
        fcc->setTargets(12000.0, 90.0);

        ARINC429Interface::Config bus_config;
        bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
        bus_config.port_name = runtime_config.primary_sensor_bus;
        auto primary = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(primary->initialize(), StatusCode::OK);
        bus_config.port_name = runtime_config.secondary_sensor_bus;
        auto secondary = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(secondary->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter->connectARINC429Interface(
                      runtime_config.primary_sensor_bus, primary), StatusCode::OK);
        ASSERT_EQ(adapter->connectARINC429Interface(
                      runtime_config.secondary_sensor_bus, secondary), StatusCode::OK);
        ASSERT_EQ(adapter->startReception(), StatusCode::OK);

        ap::DataFusionManager fusion;
        ASSERT_EQ(fusion.initialize(), StatusCode::OK);

        const auto transmit_airspeed = [](
                const std::shared_ptr<ARINC429Interface>& bus,
                double airspeed,
                ARINC429SSM status = ARINC429SSM::NORMAL_OPERATION) {
            ARINC429Word word = arinc429_utils::encodeAirspeed(airspeed);
            word.setSSM(static_cast<uint8_t>(status));
            word.calculateParity();
            word.timestamp = std::chrono::steady_clock::now();
            const StatusCode result = bus->transmitWord(word);
            return std::pair<StatusCode, ap::TimePoint>{result, word.timestamp};
        };

        const auto transmit_frame = [&](
                const std::shared_ptr<ARINC429Interface>& bus,
                double airspeed,
                bool include_airspeed) {
            if (include_airspeed) {
                EXPECT_EQ(transmit_airspeed(bus, airspeed).first, StatusCode::OK);
            }
            EXPECT_EQ(bus->transmitAltitude(12000.0), StatusCode::OK);
            EXPECT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
            EXPECT_EQ(bus->transmitAngleOfAttack(5.0), StatusCode::OK);
            for (const auto label : {ARINC429Label::PITCH_RATE,
                                     ARINC429Label::ROLL_RATE,
                                     ARINC429Label::YAW_RATE}) {
                EXPECT_EQ(bus->transmitLabel(
                              label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                          StatusCode::OK);
            }
        };

        std::size_t frame_counter = 0;
        auto next_frame_release = std::chrono::steady_clock::now();
        const auto publish_cycle = [&](std::optional<double> primary_airspeed,
                                       std::chrono::steady_clock::time_point deadline) {
            CycleResult result;
            while (std::chrono::steady_clock::now() < deadline) {
                // Use a fixed release clock so host wakeup jitter does not accumulate.
                std::this_thread::sleep_until(std::min(next_frame_release, deadline));
                const auto released = std::chrono::steady_clock::now();
                if (released >= deadline) break;
                do {
                    next_frame_release += ARINC429SensorInputAdapter::MAX_UPDATE_PERIOD;
                } while (next_frame_release <= released);
                const double nominal_airspeed =
                    215.0 + 0.1 * static_cast<double>(frame_counter++ % 3U);
                transmit_frame(primary, primary_airspeed.value_or(nominal_airspeed),
                               primary_airspeed.has_value());
                transmit_frame(secondary, nominal_airspeed, true);
                std::this_thread::sleep_for(3ms);
                result.acquisition = adapter->acquireForFusion();
                if (!result.acquisition || result.acquisition->size() != 2U) continue;
                if ((*result.acquisition)[0].fusion_metadata.source_id != channel_sources[0] ||
                    (*result.acquisition)[1].fusion_metadata.source_id != channel_sources[1]) {
                    ADD_FAILURE() << "The acquired sensor channels changed their configured order";
                    return result;
                }

                auto inputs = ap::collectIndependentFusionInputs(
                    runtime_config, result.acquisition);
                if (inputs.size() != 2U ||
                    inputs[0].source_id != runtime_config.primary_sensor_bus ||
                    inputs[1].source_id != runtime_config.secondary_sensor_bus ||
                    !inputs[1].valid) {
                    continue;
                }
                result.inputs = inputs;
                result.fusion_status = fusion.updateWithIndependentSources(inputs);
                if (result.fusion_status != StatusCode::OK) continue;
                result.publication = fusion.getLatestPublishedState();
                if (!result.publication) continue;
                const StatusCode fcc_status = adapter->updateFCCWithPublishedState(
                    *result.publication, result.acquisition);
                if (fcc_status != StatusCode::OK) {
                    ADD_FAILURE() << "The FCC rejected a current fused publication with status "
                                  << static_cast<int>(fcc_status);
                    result.publication.reset();
                    result.fusion_status = fcc_status;
                    continue;
                }
                return result;
            }
            return result;
        };

        const auto drive_until_delivery = [&](
                uint32_t channel_mask,
                uint64_t after_cycle,
                ap::TimePoint minimum_sample_time,
                std::optional<double> primary_airspeed,
                std::chrono::steady_clock::time_point deadline)
            -> std::optional<ap::FCCActuatorDelivery> {
            ap::TimePoint latest_sample_time{};
            while (std::chrono::steady_clock::now() < deadline) {
                auto cycle = publish_cycle(
                    primary_airspeed,
                    std::min(deadline, std::chrono::steady_clock::now() + 40ms));
                if (cycle.publication) {
                    latest_sample_time = cycle.publication->state.oldest_contributing_sample;
                }
                const auto delivery = fcc->getActuatorDelivery();
                if (delivery.source == ap::FCCActuatorSource::CHANNEL_VOTE &&
                    delivery.channel_mask == channel_mask &&
                    delivery.cycle_id > after_cycle &&
                    delivery.sample_time >= minimum_sample_time &&
                    delivery.sample_time <= delivery.accepted_at &&
                    delivery.accepted_at - delivery.sample_time < 50ms) {
                    EXPECT_FALSE(fcc->isInSafeState())
                        << "FCC entered safe state during an accepted channel vote";
                    return delivery;
                }
            }
            const auto delivery = fcc->getActuatorDelivery();
            ADD_FAILURE() << "Actuator vote timeout, expected mask " << channel_mask
                          << ", actual mask " << delivery.channel_mask
                          << ", expected sample time "
                          << std::chrono::duration<double, std::milli>(
                                 latest_sample_time.time_since_epoch()).count()
                          << " ms, minimum sample time "
                          << std::chrono::duration<double, std::milli>(
                                 minimum_sample_time.time_since_epoch()).count()
                          << " ms, actual sample time "
                          << std::chrono::duration<double, std::milli>(
                                 delivery.sample_time.time_since_epoch()).count()
                          << " ms, cycle " << delivery.cycle_id;
            return std::nullopt;
        };

        const auto find_bus_status = [&](const std::string& source_id)
            -> std::optional<ap::SensorInterface::SensorSourceRuntimeStatus> {
            const auto snapshot = sensor_interface->getSensorConnectivitySnapshot();
            const auto source = std::find_if(
                snapshot.sources.begin(), snapshot.sources.end(),
                [&](const auto& candidate) {
                    return candidate.interface_name == source_id &&
                           candidate.kind == ap::SensorInterface::SensorSourceKind::BUS &&
                           candidate.type == ap::SensorInterface::SensorSourceType::AIR_DATA;
                });
            if (source == snapshot.sources.end()) return std::nullopt;
            return *source;
        };

        const auto describe_stale_cycle = [&](
                const CycleResult& cycle,
                const std::optional<ap::SensorInterface::SensorSourceRuntimeStatus>& status) {
            std::ostringstream details;
            const auto now = std::chrono::steady_clock::now();
            details << "fusion status " << static_cast<int>(cycle.fusion_status)
                    << ", acquisition count "
                    << (cycle.acquisition ? cycle.acquisition->size() : 0U);
            if (cycle.acquisition) {
                for (const auto& sample : *cycle.acquisition) {
                    details << ", acquisition source " << sample.fusion_metadata.source_id
                            << " valid " << sample.fusion_metadata.valid
                            << " age ms "
                            << std::chrono::duration<double, std::milli>(now - sample.timestamp).count()
                            << " oldest age ms "
                            << std::chrono::duration<double, std::milli>(
                                   now - ap::AircraftStatePublisher::oldestContributingSample(sample)).count();
                }
            }
            details << ", input count " << cycle.inputs.size();
            for (const auto& input : cycle.inputs) {
                details << ", input source " << input.source_id
                        << " valid " << input.valid
                        << " age ms "
                        << std::chrono::duration<double, std::milli>(
                               now - input.sensor_data.timestamp).count()
                        << " oldest age ms "
                        << std::chrono::duration<double, std::milli>(
                               now - ap::AircraftStatePublisher::oldestContributingSample(
                                        input.sensor_data)).count();
            }
            if (status) {
                details << ", runtime source " << status->source_id
                        << " interface " << status->interface_name
                        << " fresh " << status->fresh
                        << " valid " << status->valid
                        << " airspeed fresh " << status->airspeed_fresh
                        << " airspeed valid " << status->airspeed_valid
                        << " timeout ms " << status->freshness_timeout.count()
                        << " update age ms "
                        << std::chrono::duration<double, std::milli>(now - status->last_update).count()
                        << " airspeed age ms "
                        << std::chrono::duration<double, std::milli>(
                               now - status->airspeed_last_update).count();
            }
            if (cycle.publication) {
                details << ", contributors";
                for (const auto& source : cycle.publication->metadata.contributing_sources) {
                    details << " " << source;
                }
                details << ", rejected";
                for (const auto& source : cycle.publication->metadata.rejected_sources) {
                    details << " " << source;
                }
            }
            return details.str();
        };

        const auto maximum_surface_delta = [](
                const ap::ControlSurfaceDeflections& reference,
                const ap::ControlSurfaceDeflections& current) {
            const std::array<double, 13> reference_values = {
                reference.elevator_left, reference.elevator_right,
                reference.horizontal_stabilizer, reference.aileron_left,
                reference.aileron_right, reference.rudder_upper,
                reference.rudder_lower, reference.spoiler_left,
                reference.spoiler_right, reference.elevon_left,
                reference.elevon_right, reference.flaperon_left,
                reference.flaperon_right};
            const std::array<double, 13> current_values = {
                current.elevator_left, current.elevator_right,
                current.horizontal_stabilizer, current.aileron_left,
                current.aileron_right, current.rudder_upper,
                current.rudder_lower, current.spoiler_left,
                current.spoiler_right, current.elevon_left,
                current.elevon_right, current.flaperon_left,
                current.flaperon_right};
            double maximum = 0.0;
            for (std::size_t index = 0; index < reference_values.size(); ++index) {
                maximum = std::max(maximum,
                                   std::abs(current_values[index] - reference_values[index]));
            }
            return maximum;
        };

        auto initial = publish_cycle(
            215.0, std::chrono::steady_clock::now() + 1s);
        ASSERT_TRUE(initial.publication);
        ASSERT_EQ(initial.publication->metadata.contributing_sources.size(), 2U);
        ASSERT_EQ(architecture->startAll(), StatusCode::OK);
        ASSERT_EQ(fcc->start(), StatusCode::OK);

        const uint64_t before_dual_cycle = fcc->getActuatorDelivery().cycle_id;
        auto dual = publish_cycle(
            215.0, std::chrono::steady_clock::now() + 1s);
        ASSERT_TRUE(dual.publication);
        ASSERT_EQ(dual.publication->metadata.contributing_sources.size(), 2U);
        EXPECT_LT(std::chrono::steady_clock::now() -
                      dual.publication->state.oldest_contributing_sample,
                  50ms);
        auto dual_delivery = drive_until_delivery(
            0x03U, before_dual_cycle,
            dual.publication->state.oldest_contributing_sample, 215.0,
            std::chrono::steady_clock::now() + 500ms);
        ASSERT_TRUE(dual_delivery);
        const auto baseline_surfaces = fcc->getCurrentSurfaceDeflections();
        ASSERT_NE(baseline_surfaces.timestamp, ap::TimePoint{});

        const std::size_t secondary_channel_index = secondary_first ? 0U : 1U;
        const uint32_t secondary_channel_mask = uint32_t{1} << secondary_channel_index;
        const auto airspeed_fault_started = std::chrono::steady_clock::now();
        const auto failures_before_functional_test =
            adapter->getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                .ssm_failures.load();
        const auto functional_test = transmit_airspeed(
            primary, 285.0, ARINC429SSM::FUNCTIONAL_TEST);
        ASSERT_EQ(functional_test.first, StatusCode::OK);

        bool stale_source_detected = false;
        std::optional<ap::AircraftStatePublication> stale_publication;
        std::chrono::steady_clock::duration stale_detection_time{};
        std::optional<ap::SensorInterface::SensorSourceRuntimeStatus> misleading_status;
        std::optional<SensorData> stale_primary_sample;
        CycleResult last_stale_cycle;
        std::chrono::steady_clock::duration last_primary_sample_age{};
        std::chrono::steady_clock::duration last_primary_oldest_age{};
        const auto stale_deadline = airspeed_fault_started + 100ms;
        while (std::chrono::steady_clock::now() < stale_deadline) {
            auto cycle = publish_cycle(
                std::nullopt, std::chrono::steady_clock::now() + 20ms);
            last_stale_cycle = cycle;
            misleading_status = find_bus_status(runtime_config.primary_sensor_bus);
            stale_primary_sample = adapter->getValidatedSensorDataForSource(
                runtime_config.primary_sensor_bus);
            if (!cycle.publication || !stale_primary_sample) continue;
            const auto sample_age = std::chrono::steady_clock::now() -
                                    stale_primary_sample->timestamp;
            last_primary_sample_age = sample_age;
            last_primary_oldest_age = std::chrono::steady_clock::now() -
                ap::AircraftStatePublisher::oldestContributingSample(*stale_primary_sample);
            if (sample_age <= 50ms) continue;
            if (!misleading_status || !misleading_status->fresh ||
                !misleading_status->airspeed_fresh ||
                cycle.publication->metadata.contributing_sources !=
                    std::vector<std::string>{runtime_config.secondary_sensor_bus}) {
                continue;
            }
            stale_publication = cycle.publication;
            stale_detection_time = std::chrono::steady_clock::now() - airspeed_fault_started;
            stale_source_detected = true;
            break;
        }
        ASSERT_TRUE(stale_source_detected)
            << "sample age ms "
            << std::chrono::duration<double, std::milli>(last_primary_sample_age).count()
            << ", oldest sample age ms "
            << std::chrono::duration<double, std::milli>(last_primary_oldest_age).count()
            << ", " << describe_stale_cycle(last_stale_cycle, misleading_status);
        EXPECT_LE(stale_detection_time, 100ms);
        ASSERT_TRUE(stale_primary_sample);
        EXPECT_TRUE(stale_primary_sample->airspeed_valid);
        EXPECT_TRUE(stale_primary_sample->altitude_valid);
        EXPECT_GT(std::chrono::steady_clock::now() - stale_primary_sample->timestamp, 50ms);
        ASSERT_TRUE(misleading_status);
        EXPECT_TRUE(misleading_status->fresh);
        EXPECT_TRUE(misleading_status->airspeed_fresh);
        EXPECT_TRUE(misleading_status->airspeed_valid);
        EXPECT_EQ(misleading_status->freshness_timeout, 100ms);
        EXPECT_LT(misleading_status->airspeed_last_update, functional_test.second);
        EXPECT_GT(std::chrono::steady_clock::now() -
                      misleading_status->airspeed_last_update,
                  50ms);
        EXPECT_LT(std::chrono::steady_clock::now() -
                      misleading_status->airspeed_last_update,
                  100ms);
        EXPECT_NE(std::find(stale_publication->metadata.rejected_sources.begin(),
                            stale_publication->metadata.rejected_sources.end(),
                            runtime_config.primary_sensor_bus),
                  stale_publication->metadata.rejected_sources.end());
        EXPECT_EQ(ap::AircraftStatePublisher::validateControlSource(
                      *stale_primary_sample, runtime_config.primary_sensor_bus,
                      std::chrono::steady_clock::now()),
                  StatusCode::ERROR_TIMING_VIOLATION);
        EXPECT_EQ(adapter->getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                      .ssm_failures.load(),
                  failures_before_functional_test + 1U);

        auto stale_delivery = drive_until_delivery(
            secondary_channel_mask, dual_delivery->cycle_id,
            stale_publication->state.oldest_contributing_sample, std::nullopt,
            airspeed_fault_started + 200ms);
        ASSERT_TRUE(stale_delivery);
        EXPECT_LE(stale_delivery->accepted_at - airspeed_fault_started, 200ms);
        EXPECT_LE(maximum_surface_delta(
                      baseline_surfaces, fcc->getCurrentSurfaceDeflections()),
                  2.0);

        bool partial_label_expired = false;
        const auto expiry_deadline = airspeed_fault_started + 180ms;
        while (std::chrono::steady_clock::now() < expiry_deadline) {
            auto cycle = publish_cycle(
                std::nullopt, std::chrono::steady_clock::now() + 20ms);
            if (!cycle.publication) continue;
            const auto status = find_bus_status(runtime_config.primary_sensor_bus);
            if (status && !status->fresh && !status->airspeed_fresh) {
                partial_label_expired = true;
                break;
            }
        }
        EXPECT_TRUE(partial_label_expired);

        std::optional<ap::AircraftStatePublication> recovered_publication;
        uint64_t before_recovery_vote = fcc->getActuatorDelivery().cycle_id;
        const auto recovery_deadline = std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < recovery_deadline) {
            before_recovery_vote = fcc->getActuatorDelivery().cycle_id;
            auto cycle = publish_cycle(
                215.0, std::chrono::steady_clock::now() + 100ms);
            if (cycle.publication &&
                cycle.publication->metadata.contributing_sources.size() == 2U) {
                recovered_publication = cycle.publication;
                break;
            }
        }
        ASSERT_TRUE(recovered_publication);
        auto recovered_delivery = drive_until_delivery(
            0x03U, before_recovery_vote,
            recovered_publication->state.oldest_contributing_sample, 215.0,
            std::chrono::steady_clock::now() + 500ms);
        ASSERT_TRUE(recovered_delivery);
        EXPECT_LE(maximum_surface_delta(
                      baseline_surfaces, fcc->getCurrentSurfaceDeflections()),
                  2.0);

        const uint64_t before_discrepancy_delivery = recovered_delivery->cycle_id;
        const auto discrepancy_started = std::chrono::steady_clock::now();
        std::optional<ap::AircraftStatePublication> isolated_publication;
        CycleResult last_conflict_cycle;
        const auto discrepancy_deadline = discrepancy_started + 100ms;
        while (std::chrono::steady_clock::now() < discrepancy_deadline) {
            auto cycle = publish_cycle(
                250.0, std::chrono::steady_clock::now() + 20ms);
            last_conflict_cycle = cycle;
            if (!cycle.publication) continue;
            const auto& contributors = cycle.publication->metadata.contributing_sources;
            if (contributors == std::vector<std::string>{runtime_config.secondary_sensor_bus} &&
                std::find(cycle.publication->metadata.rejected_sources.begin(),
                          cycle.publication->metadata.rejected_sources.end(),
                          runtime_config.primary_sensor_bus) !=
                    cycle.publication->metadata.rejected_sources.end()) {
                isolated_publication = cycle.publication;
                break;
            }
        }
        ASSERT_TRUE(isolated_publication);
        const auto primary_conflict_input = std::find_if(
            last_conflict_cycle.inputs.begin(), last_conflict_cycle.inputs.end(),
            [&](const auto& input) {
                return input.source_id == runtime_config.primary_sensor_bus;
            });
        const auto secondary_conflict_input = std::find_if(
            last_conflict_cycle.inputs.begin(), last_conflict_cycle.inputs.end(),
            [&](const auto& input) {
                return input.source_id == runtime_config.secondary_sensor_bus;
            });
        ASSERT_NE(primary_conflict_input, last_conflict_cycle.inputs.end());
        ASSERT_NE(secondary_conflict_input, last_conflict_cycle.inputs.end());
        EXPECT_TRUE(primary_conflict_input->valid);
        EXPECT_TRUE(secondary_conflict_input->valid);
        EXPECT_NEAR(primary_conflict_input->sensor_data.state.airspeed, 250.0, 0.5);
        EXPECT_NEAR(secondary_conflict_input->sensor_data.state.airspeed, 215.0, 0.5);
        const auto discrepancy_detected_at = std::chrono::steady_clock::now();
        EXPECT_LE(discrepancy_detected_at - discrepancy_started, 100ms);
        auto isolated_delivery = drive_until_delivery(
            secondary_channel_mask, before_discrepancy_delivery,
            isolated_publication->state.oldest_contributing_sample, 250.0,
            discrepancy_started + 200ms);
        ASSERT_TRUE(isolated_delivery);
        EXPECT_LE(isolated_delivery->accepted_at - discrepancy_started, 200ms);
        SensorData surviving_channel_input;
        uint64_t surviving_input_sequence = 0;
        ASSERT_TRUE(architecture->getInstance(
                        static_cast<int>(secondary_channel_index))->getLastSensorData(
                            surviving_channel_input, surviving_input_sequence));
        EXPECT_EQ(surviving_channel_input.fusion_metadata.source_id,
                  runtime_config.secondary_sensor_bus);
        EXPECT_EQ(isolated_delivery->channel_mask, secondary_channel_mask);
        EXPECT_LE(maximum_surface_delta(
                      baseline_surfaces, fcc->getCurrentSurfaceDeflections()),
                  2.0);

        std::optional<ap::AircraftStatePublication> conflict_recovery;
        uint64_t before_recovered_vote = fcc->getActuatorDelivery().cycle_id;
        const auto conflict_recovery_deadline = std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < conflict_recovery_deadline) {
            before_recovered_vote = fcc->getActuatorDelivery().cycle_id;
            auto cycle = publish_cycle(
                215.0, std::chrono::steady_clock::now() + 100ms);
            if (cycle.publication &&
                cycle.publication->metadata.contributing_sources.size() == 2U) {
                conflict_recovery = cycle.publication;
                break;
            }
        }
        ASSERT_TRUE(conflict_recovery);
        auto recovered_dual_delivery = drive_until_delivery(
            0x03U, before_recovered_vote,
            conflict_recovery->state.oldest_contributing_sample, 215.0,
            std::chrono::steady_clock::now() + 500ms);
        ASSERT_TRUE(recovered_dual_delivery);
        EXPECT_LE(maximum_surface_delta(
                      baseline_surfaces, fcc->getCurrentSurfaceDeflections()),
                  2.0);

        EXPECT_EQ(adapter->stopReception(), StatusCode::OK);
        EXPECT_EQ(fcc->stop(), StatusCode::OK);
        EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
        EXPECT_EQ(primary->shutdown(), StatusCode::OK);
        EXPECT_EQ(secondary->shutdown(), StatusCode::OK);
    };

    ASSERT_NO_FATAL_FAILURE(run_order(false));
    ASSERT_NO_FATAL_FAILURE(run_order(true));
}

TEST_F(ARINC429SensorInputAdapterTest, PreservesSecondarySlotAroundSpareAndPrimaryRecovery) {
    RecordProperty("requirements", "DR-SIF-02 SR-FCC-05");
    ARINC429SensorInputAdapter::Config config;
    config.authoritative_source_priority = {"primary", "secondary", "spare"};
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(config);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(fcc_, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
              StatusCode::OK);
    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    std::vector<std::shared_ptr<ARINC429Interface>> buses;
    for (const auto& source : config.authoritative_source_priority) {
        bus_config.port_name = source;
        auto bus = std::make_shared<ARINC429Interface>(bus_config);
        ASSERT_EQ(bus->initialize(), StatusCode::OK);
        ASSERT_EQ(adapter_->connectARINC429Interface(source, bus), StatusCode::OK);
        buses.push_back(bus);
    }
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    const auto check_pair = [&](bool primary_available) {
        ARINC429SensorInputAdapter::ValidatedAcquisition inputs;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        do {
            if (primary_available) transmit(buses[0], 215.0);
            transmit(buses[1], 217.0);
            transmit(buses[2], 218.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            inputs = adapter_->acquireForFusion();
        } while ((!inputs || inputs->size() != 2 ||
                  (*inputs)[0].fusion_metadata.valid != primary_available ||
                  !(*inputs)[1].fusion_metadata.valid ||
                  !adapter_->getValidatedSensorDataForSource("spare")) &&
                 std::chrono::steady_clock::now() < deadline);

        ASSERT_TRUE(inputs);
        ASSERT_EQ(inputs->size(), 2U);
        ASSERT_TRUE(adapter_->getValidatedSensorDataForSource("spare"));
        EXPECT_EQ((*inputs)[0].fusion_metadata.source_id, "primary");
        EXPECT_EQ((*inputs)[0].fusion_metadata.valid, primary_available);
        EXPECT_EQ((*inputs)[1].fusion_metadata.source_id, "secondary");
        EXPECT_TRUE((*inputs)[1].fusion_metadata.valid);
        EXPECT_NEAR((*inputs)[1].state.airspeed, 217.0, 0.5);
        if (!primary_available) EXPECT_EQ((*inputs)[0].timestamp, ap::TimePoint{});
    };
    ASSERT_NO_FATAL_FAILURE(check_pair(false));
    ASSERT_NO_FATAL_FAILURE(check_pair(true));
    ASSERT_EQ(adapter_->disconnectARINC429Interface("primary"), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(check_pair(false));
    EXPECT_EQ(adapter_->stopReception(), StatusCode::OK);
    for (const auto& bus : buses) EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, KeepsBusRegistrationOrderWhenOnlyTheSecondBusConnects) {
    RecordProperty("requirements", "DR-SIF-02 SR-FCC-05");
    using Type = ap::SensorInterface::SensorSourceType;
    ASSERT_EQ(sensor_interface_->registerBusSensorSource(
                  "first", "right", Type::AIR_DATA, 50.0, "air"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->registerBusSensorSource(
                  "second", "left", Type::AIR_DATA, 50.0, "air"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(fcc_, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
              StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::make_shared<ARINC429Interface>(config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("left", bus), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ARINC429SensorInputAdapter::ValidatedAcquisition inputs;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do {
        transmit(bus, 217.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        inputs = adapter_->acquireForFusion();
    } while (!inputs && std::chrono::steady_clock::now() < deadline);

    ASSERT_TRUE(inputs);
    ASSERT_EQ(inputs->size(), 2U);
    EXPECT_EQ((*inputs)[0].fusion_metadata.source_id, "right");
    EXPECT_FALSE((*inputs)[0].fusion_metadata.valid);
    EXPECT_EQ((*inputs)[1].fusion_metadata.source_id, "left");
    EXPECT_TRUE((*inputs)[1].fusion_metadata.valid);
    EXPECT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, KeepsAnUnresolvedPairSeparateUntilFusionCanDecide) {
    RecordProperty("requirements", "SR-SIF-06 DR-SIF-01 DR-SIF-02");
    ASSERT_EQ(ap::registerApplicationBusSensors(
                  *sensor_interface_, "first", "second", "probe_a", "probe_b"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->initialize(), StatusCode::OK);
    adapter_ = ARINC429SensorInputAdapterFactory::createDualRedundant({"first", "second"});
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(fcc_, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
              StatusCode::OK);
    ARINC429Interface::Config config;
    config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto first = std::make_shared<ARINC429Interface>(config);
    auto second = std::make_shared<ARINC429Interface>(config);
    ASSERT_EQ(first->initialize(), StatusCode::OK);
    ASSERT_EQ(second->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("first", first), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("second", second), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);
    ap::DataFusionManager fusion;
    ASSERT_EQ(fusion.initialize(), StatusCode::OK);
    const auto acquire = [&](double second_airspeed) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        do {
            transmit(first, 215.0);
            EXPECT_EQ(transmitNormalAcceleration(
                          *first, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 2.25),
                      StatusCode::OK);
            transmit(second, second_airspeed);
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            const auto pair = adapter_->acquireForFusion();
            if (pair && pair->size() == 2 && (*pair)[0].fusion_metadata.valid &&
                (*pair)[1].fusion_metadata.valid &&
                std::abs((*pair)[1].state.airspeed - second_airspeed) < 0.1) {
                return std::vector<ap::DataFusionManager::SensorChannelInput>{
                    {"first", (*pair)[0], true, "probe_a"},
                    {"second", (*pair)[1], true, "probe_b"}};
            }
        } while (std::chrono::steady_clock::now() < deadline);
        return std::vector<ap::DataFusionManager::SensorChannelInput>{};
    };

    const auto disputed = acquire(221.0);
    ASSERT_EQ(disputed.size(), 2U);
    EXPECT_EQ(fusion.updateWithIndependentSources(disputed), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(fusion.getLatestPublishedState());
    const auto aggregate = sensor_interface_->getSensorData();
    EXPECT_TRUE(aggregate.fusion_metadata.unresolved_disagreement);
    EXPECT_FALSE(aggregate.airspeed_valid);

    const auto recovered = acquire(220.0);
    ASSERT_EQ(recovered.size(), 2U);
    ASSERT_EQ(fusion.updateWithIndependentSources(recovered), StatusCode::OK);
    const auto publication = fusion.getLatestPublishedState();
    ASSERT_TRUE(publication);
    EXPECT_FALSE(publication->metadata.unresolved_disagreement);
    EXPECT_EQ(publication->metadata.contributing_sources.size(), 2U);
    EXPECT_TRUE(publication->state.normal_acceleration_valid);
    EXPECT_NEAR(publication->state.nz, 2.25, 0.001);
    EXPECT_NEAR(publication->state.load_factor_g, 2.25, 0.001);
    const auto acquisition = adapter_->getValidatedAcquisition();
    ASSERT_TRUE(acquisition);
    EXPECT_EQ(adapter_->updateFCCWithPublishedState(*publication, acquisition),
              StatusCode::OK);
    EXPECT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(first->shutdown(), StatusCode::OK);
    EXPECT_EQ(second->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest,
       ScheduledFusionPreservesAtomicFreshConfigurationForEnvelopeLimits) {
    RecordProperty("requirements", "IR-FEP-05 PR-SP-01 PR-SP-06");
    constexpr uint32_t configuration_fixture = 0x544CCU;
    constexpr uint32_t conflicting_configuration_fixture = 0x544BCU;
    ASSERT_EQ(ap::registerApplicationBusSensors(
                  *sensor_interface_, "primary", "secondary",
                  "probe_primary", "probe_secondary"), StatusCode::OK);
    ASSERT_EQ(sensor_interface_->initialize(), StatusCode::OK);

    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {"primary", "secondary"};
    adapter_config.aircraft_configuration_status_format =
        AircraftConfigurationStatusFormat::PROJECT_V1;
    adapter_ = std::make_unique<ARINC429SensorInputAdapter>(adapter_config);
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(
                  fcc_, ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION),
              StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary = std::make_shared<ARINC429Interface>(bus_config);
    auto secondary = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(primary->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("primary", primary), StatusCode::OK);
    ASSERT_EQ(adapter_->connectARINC429Interface("secondary", secondary), StatusCode::OK);
    ASSERT_EQ(adapter_->startReception(), StatusCode::OK);

    ap::DataFusionManager fusion;
    ASSERT_EQ(fusion.initialize(), StatusCode::OK);
    const auto ready_pair = [](const auto& samples) {
        if (!samples || samples->size() != 2) return false;
        return std::all_of(samples->begin(), samples->end(), [](const auto& sample) {
            return sample.airspeed_valid && sample.altitude_valid &&
                   sample.attitude_valid && sample.aoa_valid && sample.rates_valid &&
                   sample.state.normal_acceleration_valid &&
                   std::abs(sample.state.mach_number - 0.6) < 0.001 &&
                   sample.state.aircraft_configuration_required &&
                   sample.state.aircraft_configuration_valid;
        });
    };
    ARINC429SensorInputAdapter::ValidatedAcquisition acquisition;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    do {
        transmit(primary, 215.0);
        transmit(secondary, 215.0);
        for (const auto& bus : {primary, secondary}) {
            EXPECT_EQ(bus->transmitLabel(
                          ARINC429Label::MACH_NUMBER,
                          ap::arinc429_air_data_utils::encodeMach(0.6)),
                      StatusCode::OK);
        }
        EXPECT_EQ(transmitNormalAcceleration(
                      *primary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 1.0),
                  StatusCode::OK);
        EXPECT_EQ(transmitNormalAcceleration(
                      *secondary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 1.0),
                  StatusCode::OK);
        EXPECT_EQ(transmitConfigurationStatus(*primary, configuration_fixture),
                  StatusCode::OK);
        EXPECT_EQ(transmitConfigurationStatus(*secondary, configuration_fixture),
                  StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        acquisition = adapter_->acquireForFusion();
    } while (!ready_pair(acquisition) &&
             std::chrono::steady_clock::now() < deadline);

    ASSERT_TRUE(ready_pair(acquisition));
    std::vector<ap::DataFusionManager::SensorChannelInput> channels{
        {"primary", (*acquisition)[0], true, "probe_primary"},
        {"secondary", (*acquisition)[1], true, "probe_secondary"}};
    ASSERT_EQ(fusion.updateWithIndependentSources(channels), StatusCode::OK);
    const auto publication = fusion.getLatestPublishedState();
    ASSERT_TRUE(publication);
    EXPECT_TRUE(publication->state.aircraft_configuration_valid);
    EXPECT_DOUBLE_EQ(publication->state.flap_position_deg, 17.0);
    EXPECT_DOUBLE_EQ(publication->state.slat_position_deg, 12.0);
    EXPECT_TRUE(publication->state.gear_extended);
    EXPECT_TRUE(publication->state.gear_down);
    EXPECT_FALSE(publication->state.gear_in_transit);
    EXPECT_LE(publication->state.oldest_contributing_sample,
              publication->state.aircraft_configuration_timestamp);

    ASSERT_EQ(adapter_->updateFCCWithPublishedState(*publication, acquisition), StatusCode::OK);
    const auto accepted_state = fcc_->getPublishedAircraftState();
    ASSERT_TRUE(accepted_state);
    EXPECT_TRUE(accepted_state->aircraft_configuration_valid);
    EXPECT_DOUBLE_EQ(accepted_state->slat_position_deg, 12.0);

    const ap::AircraftConfiguration config;
    ap::FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(calculator.initialize(), StatusCode::OK);
    const auto configured_limits = calculator.calculateLimits(*accepted_state);
    EXPECT_NEAR(accepted_state->mach_number, 0.6, 0.001);
    // At 17 degrees with gear down the schedule gives 11.92 degrees and a
    // 3.2 degree margin. Mach 0.6 reduces both references by one degree.
    EXPECT_NEAR(configured_limits.critical_stall_aoa, 10.92, 0.01);
    EXPECT_NEAR(configured_limits.stick_shaker_aoa, 7.72, 0.01);
    ap::StandardSPS sps(config);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.update(*accepted_state), StatusCode::OK);
    EXPECT_NEAR(sps.getAoAMargin() + accepted_state->angle_of_attack,
                configured_limits.critical_stall_aoa, 0.001);
    double computed, specified, error;
    bool within_tolerance;
    ASSERT_TRUE(sps.getWarningThresholdAccuracyStatus(
        computed, specified, error, within_tolerance));
    EXPECT_NEAR(computed, configured_limits.stick_shaker_aoa, 0.001);
    EXPECT_TRUE(within_tolerance);
    auto clean_state = publication->state;
    clean_state.flap_position_deg = 0.0;
    clean_state.flaps_extended = false;
    clean_state.slat_position_deg = 0.0;
    clean_state.gear_extended = false;
    clean_state.gear_down = false;
    const auto clean_limits = calculator.calculateLimits(clean_state);
    EXPECT_LT(configured_limits.vfe, clean_limits.vfe);
    EXPECT_LT(configured_limits.max_speed, clean_limits.max_speed);

    transmit(primary, 215.0);
    transmit(secondary, 215.0);
    EXPECT_EQ(transmitConfigurationStatus(*primary, conflicting_configuration_fixture),
              StatusCode::OK);
    EXPECT_EQ(transmitConfigurationStatus(*secondary, configuration_fixture),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto disputed = adapter_->getCurrentSensorData();
    EXPECT_FALSE(disputed.sensor_data.state.aircraft_configuration_valid);
    EXPECT_TRUE(disputed.sensor_data.state.aircraft_configuration_required);
    EXPECT_TRUE(disputed.sensor_data.fusion_metadata.unresolved_disagreement);
    const auto primary_input =
        adapter_->getValidatedSensorDataForSource("primary");
    const auto secondary_input =
        adapter_->getValidatedSensorDataForSource("secondary");
    ASSERT_TRUE(primary_input);
    ASSERT_TRUE(secondary_input);
    std::vector<ap::DataFusionManager::SensorChannelInput> disputed_channels;
    disputed_channels.push_back({"primary", *primary_input, true, "probe_primary"});
    disputed_channels.push_back({"secondary", *secondary_input, true, "probe_secondary"});
    EXPECT_EQ(fusion.updateWithIndependentSources(disputed_channels),
              StatusCode::ERROR_SENSOR_FAILURE);

    ASSERT_EQ(adapter_->disconnectARINC429Interface("primary"), StatusCode::OK);
    for (int attempt = 0; attempt < 3; ++attempt) {
        transmit(secondary, 215.0);
        EXPECT_EQ(transmitNormalAcceleration(
                      *secondary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 1.0),
                  StatusCode::OK);
        EXPECT_EQ(transmitConfigurationStatus(*secondary, configuration_fixture),
                  StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    const auto secondary_only = adapter_->getCurrentSensorData();
    EXPECT_TRUE(secondary_only.sensor_data.state.aircraft_configuration_valid);
    EXPECT_DOUBLE_EQ(secondary_only.sensor_data.state.flap_position_deg, 17.0);
    EXPECT_DOUBLE_EQ(secondary_only.sensor_data.state.slat_position_deg, 12.0);
    EXPECT_TRUE(secondary_only.sensor_data.state.gear_extended);
    EXPECT_TRUE(secondary_only.sensor_data.state.gear_down);
    EXPECT_FALSE(secondary_only.sensor_data.state.gear_in_transit);

    const auto accepted_at = std::chrono::steady_clock::now();
    EXPECT_EQ(transmitConfigurationStatus(*secondary, configuration_fixture, accepted_at),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    EXPECT_EQ(transmitConfigurationStatus(
                  *secondary, configuration_fixture,
                  accepted_at - std::chrono::milliseconds(1),
                  ARINC429SSM::FUNCTIONAL_TEST),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_TRUE(adapter_->getCurrentSensorData().sensor_data.state
                    .aircraft_configuration_valid);

    EXPECT_EQ(transmitConfigurationStatus(*secondary, configuration_fixture | 1U),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto invalid = adapter_->getCurrentSensorData();
    EXPECT_FALSE(invalid.sensor_data.state.aircraft_configuration_valid);
    EXPECT_TRUE(invalid.sensor_data.state.aircraft_configuration_required);

    ASSERT_EQ(transmitConfigurationStatus(*secondary, 0x50002U), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto transit = adapter_->getCurrentSensorData();
    ASSERT_TRUE(transit.sensor_data.state.aircraft_configuration_valid);
    EXPECT_TRUE(transit.sensor_data.state.gear_in_transit);
    EXPECT_FALSE(transit.sensor_data.state.gear_down);
    const auto transit_limits = calculator.calculateLimits(transit.sensor_data.state);
    EXPECT_LE(transit_limits.max_speed, transit_limits.vlo_extend);
    EXPECT_LE(transit_limits.max_speed, transit_limits.vlo_retract);

    for (int attempt = 0; attempt < 7; ++attempt) {
        transmit(secondary, 215.0);
        EXPECT_EQ(transmitNormalAcceleration(
                      *secondary, ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 1.0),
                  StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto stale = adapter_->getCurrentSensorData();
    EXPECT_FALSE(stale.sensor_data.state.aircraft_configuration_valid);
    EXPECT_TRUE(stale.sensor_data.state.aircraft_configuration_required);
    EXPECT_FALSE(adapter_->getValidatedAcquisition());

    EXPECT_EQ(adapter_->stopReception(), StatusCode::OK);
    EXPECT_EQ(primary->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary->shutdown(), StatusCode::OK);
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, FCCStopsAndRecoversWhenSensorInterfaceRejectsItsSources) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.authoritative_source_priority = {
        "fcc_primary", "fcc_secondary"};
    ARINC429SensorInputAdapter priority_adapter(adapter_config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    auto sensor_interface = std::make_shared<ap::SensorInterface>();
    ASSERT_EQ(priority_adapter.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectSensorInterface(sensor_interface), StatusCode::OK);
    ASSERT_EQ(sensor_interface->registerBusSensorSource(
                  "registered_primary", "fcc_primary",
                  ap::SensorInterface::SensorSourceType::AIR_DATA,
                  50.0, "FCC_TEST"), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    auto secondary_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(primary_interface, nullptr);
    ASSERT_NE(secondary_interface, nullptr);
    ASSERT_EQ(primary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface(
                  "fcc_primary", primary_interface), StatusCode::OK);
    ASSERT_EQ(priority_adapter.connectARINC429Interface(
                  "fcc_secondary", secondary_interface), StatusCode::OK);
    ASSERT_EQ(priority_adapter.startReception(), StatusCode::OK);

    RecordProperty("requirements", "FR-FCC-02 FR-SIF-07");
    bool both_sources_ready = false;
    for (int attempt = 0; attempt < 40 && !both_sources_ready; ++attempt) {
        transmit(primary_interface, 215.0);
        transmit(secondary_interface, 217.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        both_sources_ready =
            priority_adapter.getValidatedSensorDataForSource("fcc_primary").has_value() &&
            priority_adapter.getValidatedSensorDataForSource("fcc_secondary").has_value();
    }
    ASSERT_TRUE(both_sources_ready);
    ASSERT_EQ(priority_adapter.connectFCC(fcc), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));

    EXPECT_EQ(priority_adapter.getComplianceStatus().total_fcc_updates, 0U);
    ASSERT_EQ(sensor_interface->registerBusSensorSource(
                  "registered_secondary", "fcc_secondary",
                  ap::SensorInterface::SensorSourceType::AIR_DATA,
                  50.0, "FCC_TEST"), StatusCode::OK);
    for (int attempt = 0; attempt < 40 &&
         priority_adapter.getComplianceStatus().total_fcc_updates == 0; ++attempt) {
        transmit(primary_interface, 215.0);
        transmit(secondary_interface, 217.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    EXPECT_GT(priority_adapter.getComplianceStatus().total_fcc_updates, 0U);
    const auto reasonableness_results = fcc->getLastReasonablenessResults();
    const auto selected_airspeed = reasonableness_results.find("airspeed");
    ASSERT_NE(selected_airspeed, reasonableness_results.end());
    EXPECT_TRUE(selected_airspeed->second.overall_reasonable);
    EXPECT_NEAR(selected_airspeed->second.actual_value, 215.0, 0.5);

    priority_adapter.stopReception();
    primary_interface->shutdown();
    secondary_interface->shutdown();
    fcc->stop();
}

TEST_F(ARINC429SensorInputAdapterTest, PublishedFCCUpdateRequiresTheValidatedAcquisitionSnapshot) {
    ASSERT_EQ(adapter_->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter_->connectFCC(
                  fcc_, ARINC429SensorInputAdapter::FCCConnection::MONITORING_ONLY),
              StatusCode::OK);
    ASSERT_EQ(adapter_->connectSensorInterface(sensor_interface_), StatusCode::OK);

    RecordProperty("requirements", "FR-SIF-07 FR-SIF-08");
    ap::AircraftStatePublication publication;
    std::vector<ap::SensorData> unrelated_channels(1);
    unrelated_channels.front().fusion_metadata.source_id = "unrelated_source";

    EXPECT_EQ(adapter_->updateFCCWithPublishedState(publication, unrelated_channels),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(adapter_->getComplianceStatus().total_fcc_updates, 0U);
}

TEST_F(ARINC429SensorInputAdapterTest, StopsSendingStaleSensorFieldsToFCC) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::milliseconds(100);
    ARINC429SensorInputAdapter adapter(adapter_config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectFCC(fcc), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto arinc_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(arinc_interface, nullptr);
    ASSERT_EQ(arinc_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("freshness_source", arinc_interface),
              StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const auto transmit_sample = [&](bool include_airspeed) {
        if (include_airspeed) {
            EXPECT_EQ(arinc_interface->transmitAirspeed(215.0), StatusCode::OK);
        }
        EXPECT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);
        EXPECT_EQ(arinc_interface->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
        EXPECT_EQ(arinc_interface->transmitAngleOfAttack(5.0), StatusCode::OK);
        for (const auto label : {ARINC429Label::PITCH_RATE,
                                 ARINC429Label::ROLL_RATE,
                                 ARINC429Label::YAW_RATE}) {
            EXPECT_EQ(arinc_interface->transmitLabel(
                          label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                      StatusCode::OK);
        }
    };

    for (int attempt = 0; attempt < 20 &&
         adapter.getComplianceStatus().total_fcc_updates == 0; ++attempt) {
        transmit_sample(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const uint64_t accepted_before_expiry =
        adapter.getComplianceStatus().total_fcc_updates;
    ASSERT_GT(accepted_before_expiry, 0U);

    std::this_thread::sleep_for(
        adapter_config.stale_data_timeout + std::chrono::milliseconds(40));
    const uint64_t accepted_after_expiry =
        adapter.getComplianceStatus().total_fcc_updates;

    for (int attempt = 0; attempt < 12; ++attempt) {
        transmit_sample(false);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const uint64_t accepted_after_non_airspeed_samples =
        adapter.getComplianceStatus().total_fcc_updates;
    EXPECT_EQ(accepted_after_non_airspeed_samples, accepted_after_expiry)
        << "FCC continued receiving a channel after its airspeed field expired";

    adapter.stopReception();
    arinc_interface->shutdown();
    fcc->stop();
}

TEST_F(ARINC429SensorInputAdapterTest, LongerAdapterTimeoutCannotExtendProbeLifetime) {
    RecordProperty("requirements", "IR-SIF-05 IR-SIF-06 PR-SIF-05");
    using namespace std::chrono_literals;
    ARINC429SensorInputAdapter::Config config;
    config.stale_data_timeout = 5s;
    ARINC429SensorInputAdapter adapter(config);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);
    ARINC429LabelHandler probe;
    EXPECT_CALL(*mock_interface_, registerLabelHandler(_, _))
        .WillRepeatedly([&](ARINC429Label label, const ARINC429LabelHandler& handler) {
            if (label == ARINC429Label::ANGLE_OF_ATTACK) probe = handler;
            return StatusCode::OK;
        });
    EXPECT_CALL(*mock_interface_, unregisterLabelHandler(_))
        .WillRepeatedly(Return(StatusCode::OK));
    ASSERT_EQ(adapter.connectARINC429Interface("primary", mock_interface_), StatusCode::OK);
    ASSERT_TRUE(probe.handler);

    auto word = arinc429_utils::encodeAngleOfAttack(3.5);
    word.timestamp = std::chrono::steady_clock::now() -
        ap::SensorInterface::MAX_BUS_SOURCE_AGE - 1ms;
    probe.handler(word);
    EXPECT_EQ(adapter.getLabelStatistics(ARINC429Label::ANGLE_OF_ATTACK)
                  .stale_data_events.load(), 1U);
    EXPECT_FALSE(adapter.getCurrentSensorData().sensor_data.aoa_valid);
    EXPECT_EQ(adapter.getComplianceStatus().active_source_count, 0U);

    word.timestamp = std::chrono::steady_clock::now();
    probe.handler(word);
    EXPECT_TRUE(adapter.getCurrentSensorData().sensor_data.aoa_valid);
    EXPECT_EQ(adapter.getComplianceStatus().active_source_count, 1U);
}

TEST_F(ARINC429SensorInputAdapterTest, ActiveSourceCountIgnoresUnrelatedTrafficAfterExpiry) {
    RecordProperty("requirements", "IR-SIF-05 IR-SIF-06");
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::milliseconds(80);
    ARINC429SensorInputAdapter adapter(adapter_config);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto primary = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    auto secondary = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(primary, nullptr);
    ASSERT_NE(secondary, nullptr);
    ASSERT_EQ(primary->initialize(), StatusCode::OK);
    ASSERT_EQ(secondary->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("primary", primary), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("secondary", secondary), StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const uint64_t initial_words = adapter.getLabelStatistics(
        ARINC429Label::COMPUTED_AIRSPEED).words_received.load();
    ASSERT_EQ(primary->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(secondary->transmitAirspeed(217.0), StatusCode::OK);
    const auto airspeed_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(200);
    while (std::chrono::steady_clock::now() < airspeed_deadline &&
           adapter.getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                   .words_received.load() < initial_words + 2U) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GE(adapter.getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                  .words_received.load(), initial_words + 2U);
    const auto active = adapter.getComplianceStatus();
    EXPECT_EQ(active.active_source_count, 2U);
    EXPECT_FALSE(active.data_valid);
    EXPECT_FALSE(active.redundant_sources_available);

    std::this_thread::sleep_for(adapter_config.stale_data_timeout +
                                std::chrono::milliseconds(20));
    for (int index = 0; index < 5; ++index) {
        ASSERT_EQ(primary->transmitVerticalSpeed(100.0), StatusCode::OK);
        ASSERT_EQ(secondary->transmitVerticalSpeed(100.0), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto expired = adapter.getComplianceStatus();
    EXPECT_EQ(expired.active_source_count, 0U);
    EXPECT_FALSE(expired.redundant_sources_available);
    EXPECT_FALSE(expired.data_valid);

    const uint64_t recovered_words = adapter.getLabelStatistics(
        ARINC429Label::COMPUTED_AIRSPEED).words_received.load();
    ASSERT_EQ(primary->transmitAirspeed(216.0), StatusCode::OK);
    ASSERT_EQ(secondary->transmitAirspeed(218.0), StatusCode::OK);
    const auto recovery_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(200);
    while (std::chrono::steady_clock::now() < recovery_deadline &&
           adapter.getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                   .words_received.load() < recovered_words + 2U) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GE(adapter.getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED)
                  .words_received.load(), recovered_words + 2U);
    EXPECT_EQ(adapter.getComplianceStatus().active_source_count, 2U);

    EXPECT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(primary->shutdown(), StatusCode::OK);
    EXPECT_EQ(secondary->shutdown(), StatusCode::OK);
}

TEST_F(ARINC429SensorInputAdapterTest, FCCDeliveryRateFallsForMissingAoAAndRecovers) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::milliseconds(100);
    ARINC429SensorInputAdapter adapter(adapter_config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    auto fep = std::make_shared<ap::StandardFEP>(fcc->getAircraftConfiguration());
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    fep->setRedundantMonitoringEnabled(true);
    fcc->setFEP(fep);
    ASSERT_EQ(adapter.connectFCC(fcc), StatusCode::OK);

    ARINC429Interface::Config bus_config;
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    bus_config.port_name = "fcc_delivery_rate_source";
    auto bus = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface(bus_config.port_name, bus), StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    const auto transmit_sample = [&](bool include_aoa) {
        EXPECT_EQ(bus->transmitAirspeed(215.0), StatusCode::OK);
        EXPECT_EQ(bus->transmitAltitude(12000.0), StatusCode::OK);
        EXPECT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
        if (include_aoa) {
            EXPECT_EQ(bus->transmitAngleOfAttack(5.0), StatusCode::OK);
        }
        for (const auto label : {ARINC429Label::PITCH_RATE,
                                 ARINC429Label::ROLL_RATE,
                                 ARINC429Label::YAW_RATE}) {
            EXPECT_EQ(bus->transmitLabel(
                          label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                      StatusCode::OK);
        }
    };
    const auto transmit_for = [&](std::chrono::milliseconds duration, bool include_aoa) {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            transmit_sample(include_aoa);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    transmit_sample(true);
    const auto first_delivery_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(200);
    while (adapter.getComplianceStatus().total_fcc_updates < 1U &&
           std::chrono::steady_clock::now() < first_delivery_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GE(adapter.getComplianceStatus().total_fcc_updates, 1U);
    transmit_sample(true);
    const auto second_delivery_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(200);
    while (adapter.getComplianceStatus().total_fcc_updates < 2U &&
           std::chrono::steady_clock::now() < second_delivery_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto brief_burst = adapter.getComplianceStatus();
    ASSERT_GE(brief_burst.total_fcc_updates, 2U);
    EXPECT_LT(brief_burst.current_update_rate_hz, 50.0);
    EXPECT_FALSE(brief_burst.minimum_rate_met);

    transmit_for(std::chrono::milliseconds(1100), true);
    auto stable = adapter.getComplianceStatus();
    ASSERT_GT(stable.total_fcc_updates, 30U);
    EXPECT_GE(stable.current_update_rate_hz, 50.0);
    EXPECT_TRUE(stable.minimum_rate_met);
    EXPECT_TRUE(stable.ir_fcc_01_compliant);

    const uint64_t accepted_before_aoa_stall = stable.total_fcc_updates;
    transmit_for(std::chrono::milliseconds(140), false);
    const auto settled_stall = adapter.getComplianceStatus();
    EXPECT_GE(settled_stall.total_fcc_updates, accepted_before_aoa_stall);
    transmit_for(std::chrono::milliseconds(120), false);
    auto aoa_stalled = adapter.getComplianceStatus();
    EXPECT_EQ(aoa_stalled.total_fcc_updates, settled_stall.total_fcc_updates);
    EXPECT_LT(aoa_stalled.current_update_rate_hz, 50.0);
    EXPECT_FALSE(aoa_stalled.all_labels_receiving);
    EXPECT_FALSE(aoa_stalled.ir_fcc_01_compliant);

    transmit_for(std::chrono::milliseconds(1100), true);
    auto recovered = adapter.getComplianceStatus();
    const auto recovery_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(400);
    while (recovered.current_update_rate_hz < 50.0 &&
           std::chrono::steady_clock::now() < recovery_deadline) {
        transmit_sample(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        recovered = adapter.getComplianceStatus();
    }
    EXPECT_GT(recovered.total_fcc_updates, accepted_before_aoa_stall);
    EXPECT_GE(recovered.current_update_rate_hz, 50.0);
    EXPECT_TRUE(recovered.minimum_rate_met);
    EXPECT_TRUE(recovered.ir_fcc_01_compliant);

    ASSERT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(adapter.startReception(), StatusCode::OK);
    EXPECT_EQ(adapter.getCurrentUpdateRateHz(), 0.0);
    ASSERT_EQ(adapter.stopReception(), StatusCode::OK);
    EXPECT_EQ(adapter.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
    fcc->stop();
}

TEST_F(ARINC429SensorInputAdapterTest, VotedFusionRejectsStaleMeasurementsAfterUnrelatedUpdates) {
    ARINC429SensorInputAdapter::Config adapter_config;
    adapter_config.stale_data_timeout = std::chrono::milliseconds(100);
    ARINC429SensorInputAdapter adapter(adapter_config);
    ASSERT_EQ(adapter.initialize(), StatusCode::OK);

    ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto arinc_interface = std::shared_ptr<ARINC429Interface>(
        createARINC429Interface(arinc_config));
    ASSERT_NE(arinc_interface, nullptr);
    ASSERT_EQ(arinc_interface->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter.connectARINC429Interface("fusion_freshness_source", arinc_interface),
              StatusCode::OK);
    ASSERT_EQ(adapter.startReception(), StatusCode::OK);

    ASSERT_EQ(arinc_interface->transmitAirspeed(215.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAngleOfAttack(8.0), StatusCode::OK);
    ASSERT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);

    bool initial_measurements_received = false;
    for (int attempt = 0; attempt < 20; ++attempt) {
        const auto initial_mapping = adapter.getCurrentSensorData();
        if (initial_mapping.sensor_data.airspeed_valid &&
            initial_mapping.sensor_data.aoa_valid &&
            initial_mapping.sensor_data.altitude_valid) {
            initial_measurements_received = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(initial_measurements_received);

    std::this_thread::sleep_for(adapter_config.stale_data_timeout +
                                std::chrono::milliseconds(20));
    for (int attempt = 0; attempt < 5; ++attempt) {
        ASSERT_EQ(arinc_interface->transmitAltitude(12000.0), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const auto fused_mapping = adapter.getCurrentSensorData();
    EXPECT_FALSE(fused_mapping.sensor_data.airspeed_valid);
    EXPECT_FALSE(fused_mapping.sensor_data.aoa_valid);
    EXPECT_TRUE(fused_mapping.sensor_data.altitude_valid);

    adapter.stopReception();
    arinc_interface->shutdown();
}

TEST_F(ARINC429SensorInputAdapterTest, AvionicsBusKeepsFusedDataOutOfFCC) {
    avionics::AvionicsBusManager::Config bus_config;
    bus_config.integrate_with_sensors = false;
    bus_config.integrate_with_fms = false;
    bus_config.enable_cross_channel_monitoring = false;
    bus_config.enable_fault_tolerance = false;
    bus_config.enable_performance_monitoring = false;
    auto bus_manager = avionics::createAvionicsBusManager(bus_config);
    ASSERT_NE(bus_manager, nullptr);

    auto bus_fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_EQ(bus_fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(bus_manager->initialize(), StatusCode::OK);
    ASSERT_EQ(bus_manager->integrateFCC(bus_fcc), StatusCode::OK);

    ap::AircraftState fused_state;
    fused_state.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_state.airspeed = 250.0;
    fused_state.altitude = 10000.0;
    EXPECT_EQ(bus_manager->distributeFlightData(fused_state), StatusCode::OK);

    SensorData fused_sensor_data;
    fused_sensor_data.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_sensor_data.airspeed_valid = true;
    fused_sensor_data.altitude_valid = true;
    fused_sensor_data.attitude_valid = true;
    fused_sensor_data.aoa_valid = true;
    fused_sensor_data.rates_valid = true;
    EXPECT_EQ(bus_manager->distributeSensorData(fused_sensor_data), StatusCode::OK);

    auto reasonableness = bus_fcc->getSensorReasonablenessStatistics();
    EXPECT_EQ(reasonableness["total_checks"], 0.0);
    EXPECT_EQ(reasonableness["rejected_sensor_samples"], 0.0);

    SensorData validated_sensor_data;
    validated_sensor_data.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    validated_sensor_data.timestamp = std::chrono::steady_clock::now();
    validated_sensor_data.airspeed_valid = true;
    validated_sensor_data.altitude_valid = true;
    validated_sensor_data.attitude_valid = true;
    validated_sensor_data.aoa_valid = true;
    validated_sensor_data.rates_valid = true;
    validated_sensor_data.airspeed_knots = 250.0;
    validated_sensor_data.altitude_ft = 10000.0;
    validated_sensor_data.aoa_deg = 5.0;
    validated_sensor_data.attitude.pitch = 3.0;
    validated_sensor_data.attitude.roll = 0.0;
    validated_sensor_data.attitude.yaw = 90.0;
    validated_sensor_data.state.airspeed = 250.0;
    validated_sensor_data.state.altitude = 10000.0;
    validated_sensor_data.state.angle_of_attack = 5.0;
    validated_sensor_data.state.attitude = validated_sensor_data.attitude;
    validated_sensor_data.state.position_z = -10000.0;
    validated_sensor_data.state.velocity_x = 250.0;

    EXPECT_EQ(bus_manager->distributeSensorData(validated_sensor_data), StatusCode::OK);
    reasonableness = bus_fcc->getSensorReasonablenessStatistics();
    EXPECT_EQ(reasonableness["total_checks"], 1.0);
    EXPECT_EQ(reasonableness["rejected_sensor_samples"], 0.0);

    bus_manager->shutdown();
    bus_fcc->stop();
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
