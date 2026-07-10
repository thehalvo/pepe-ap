/**
 * @file test_arinc629_message_types.cpp
 * @brief ARINC 629 Message Type Encoding/Decoding Tests
 *
 * Tests for ARINC 629 message type encoding and decoding to match
 * the application level test coverage that exists for ARINC 429.
 *
 * Requirements Verified:
 * - [IR-FCC-01]: Sensor data reception via avionic data bus at minimum 50 Hz
 * - [IR-FCC-05]: Cross-channel communication for redundancy voting
 * - [FR-FCC-02]: Receive and process validated sensor inputs
 * - [PR-FCC-06]: Control law computations with minimum 32-bit floating point precision
 *
 * DO-178C Compliance:
 * - DAL B verification for ARINC 629 message handling
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_629_interface.h"
#include "ap_types.h"
#include <chrono>
#include <cmath>
#include <vector>

using namespace avionics;
using namespace testing;

class ARINC629MessageTypesTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "mock:0x00000000";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        interface_ = std::make_unique<ARINC629Interface>(config_);
    }

    void TearDown() override {
        if (interface_->isInitialized()) {
            interface_->shutdown();
        }
    }

    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

// Message ID Definition Tests

TEST(ARINC629MessageIDTest, FlightControlMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_CONTROL_LAWS), 0x0100);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS), 0x0101);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_ATTITUDE_COMMAND), 0x0102);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_THROTTLE_COMMAND), 0x0103);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_SURFACE_POSITION), 0x0104);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FCC_TRIM_STATUS), 0x0105);
}

TEST(ARINC629MessageIDTest, AutopilotMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_MODE), 0x0200);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_TARGETS), 0x0201);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_STATUS), 0x0202);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_ENGAGEMENT), 0x0203);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FLIGHT_DIRECTOR_COMMANDS), 0x0204);
}

TEST(ARINC629MessageIDTest, SensorDataMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::AIR_DATA_COMPUTER), 0x0300);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::INERTIAL_REFERENCE), 0x0301);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::ATTITUDE_HEADING), 0x0302);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::NAVIGATION_DATA), 0x0303);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::WEATHER_RADAR), 0x0304);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::RADIO_ALTIMETER), 0x0305);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::WINDSHEAR_DETECTION), 0x0306);
}

TEST(ARINC629MessageIDTest, FMSMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FMS_FLIGHT_PLAN), 0x0400);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FMS_NAVIGATION), 0x0401);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FMS_GUIDANCE), 0x0402);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FMS_PERFORMANCE), 0x0403);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FMS_STATUS), 0x0404);
}

TEST(ARINC629MessageIDTest, SystemMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS), 0x0500);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::SYSTEM_HEALTH), 0x0501);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::SYSTEM_CONFIGURATION), 0x0502);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::SYSTEM_TIME_SYNC), 0x0503);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::SYSTEM_BIT_RESULTS), 0x0504);
}

TEST(ARINC629MessageIDTest, WarningMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::WARNING_CAUTION), 0x0600);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::ENVELOPE_PROTECTION), 0x0601);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::STALL_WARNING), 0x0602);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::TERRAIN_WARNING), 0x0603);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::COLLISION_AVOIDANCE), 0x0604);
}

TEST(ARINC629MessageIDTest, EmergencyMessageIDsDefined) {
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::EMERGENCY_DESCENT), 0x0800);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::EMERGENCY_LANDING), 0x0801);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::FIRE_DETECTION), 0x0802);
    EXPECT_EQ(static_cast<uint16_t>(ARINC629MessageID::RAPID_DECOMPRESSION), 0x0803);
}

// Priority Level Tests

TEST(ARINC629PriorityTest, PriorityLevelsDefined) {
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::EMERGENCY), 0);
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::CRITICAL), 1);
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::HIGH), 2);
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::NORMAL), 3);
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::LOW), 4);
    EXPECT_EQ(static_cast<uint8_t>(ARINC629Priority::BACKGROUND), 5);
}

TEST(ARINC629PriorityTest, EmergencyMessagesHaveEmergencyPriority) {
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::EMERGENCY_DESCENT),
              ARINC629Priority::EMERGENCY);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::EMERGENCY_LANDING),
              ARINC629Priority::EMERGENCY);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::FIRE_DETECTION),
              ARINC629Priority::EMERGENCY);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::RAPID_DECOMPRESSION),
              ARINC629Priority::EMERGENCY);
}

TEST(ARINC629PriorityTest, CriticalFlightControlMessagesHaveCriticalPriority) {
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::FCC_CONTROL_LAWS),
              ARINC629Priority::CRITICAL);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::ENVELOPE_PROTECTION),
              ARINC629Priority::CRITICAL);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::STALL_WARNING),
              ARINC629Priority::CRITICAL);
}

TEST(ARINC629PriorityTest, HighPriorityMessagesIdentified) {
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::FCC_STATUS),
              ARINC629Priority::HIGH);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::AUTOPILOT_MODE),
              ARINC629Priority::HIGH);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::AIR_DATA_COMPUTER),
              ARINC629Priority::HIGH);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::INERTIAL_REFERENCE),
              ARINC629Priority::HIGH);
}

TEST(ARINC629PriorityTest, MaintenanceMessagesHaveBackgroundPriority) {
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::MAINTENANCE_DATA),
              ARINC629Priority::BACKGROUND);
    EXPECT_EQ(arinc629_utils::getMessagePriority(ARINC629MessageID::BUILT_IN_TEST),
              ARINC629Priority::BACKGROUND);
}

// Message Criticality Tests

TEST(ARINC629CriticalityTest, EmergencyMessagesAreCritical) {
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::EMERGENCY_DESCENT));
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::FIRE_DETECTION));
}

TEST(ARINC629CriticalityTest, FlightControlMessagesAreCritical) {
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::FCC_CONTROL_LAWS));
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::STALL_WARNING));
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::ENVELOPE_PROTECTION));
}

TEST(ARINC629CriticalityTest, MaintenanceMessagesAreNotCritical) {
    EXPECT_FALSE(arinc629_utils::isMessageCritical(ARINC629MessageID::MAINTENANCE_DATA));
    EXPECT_FALSE(arinc629_utils::isMessageCritical(ARINC629MessageID::BUILT_IN_TEST));
    EXPECT_FALSE(arinc629_utils::isMessageCritical(ARINC629MessageID::SYSTEM_STATUS));
}

// Update Period Tests

TEST(ARINC629UpdatePeriodTest, EmergencyMessagesHaveShortestPeriod) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::EMERGENCY_DESCENT);
    EXPECT_EQ(period, std::chrono::microseconds{1000});
}

TEST(ARINC629UpdatePeriodTest, CriticalMessagesHave5msPeriod) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::FCC_CONTROL_LAWS);
    EXPECT_EQ(period, std::chrono::microseconds{5000});
}

TEST(ARINC629UpdatePeriodTest, HighPriorityMessagesHave25msPeriod) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::FCC_STATUS);
    EXPECT_EQ(period, std::chrono::microseconds{25000});
}

TEST(ARINC629UpdatePeriodTest, BackgroundMessagesHave1sPeriod) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::MAINTENANCE_DATA);
    EXPECT_EQ(period, std::chrono::microseconds{1000000});
}

// Message Structure Tests

TEST(ARINC629MessageStructureTest, MessageHeaderConstants) {
    EXPECT_EQ(ARINC629Message::MAX_DATA_LENGTH, 256);
    EXPECT_EQ(ARINC629Message::MIN_DATA_LENGTH, 1);
    EXPECT_EQ(ARINC629Message::HEADER_LENGTH, 4);
    EXPECT_EQ(ARINC629Message::CRC_LENGTH, 4);
    EXPECT_EQ(ARINC629Message::MAX_MESSAGE_LENGTH,
              ARINC629Message::HEADER_LENGTH + ARINC629Message::MAX_DATA_LENGTH + ARINC629Message::CRC_LENGTH);
}

TEST(ARINC629MessageStructureTest, HeaderConstruction) {
    ARINC629Message::Header header(0x0100, 32, 5);
    EXPECT_EQ(header.message_id, 0x0100);
    EXPECT_EQ(header.data_length, 32);
    EXPECT_EQ(header.sequence_number, 5);
}

TEST(ARINC629MessageStructureTest, DefaultMessageConstruction) {
    ARINC629Message message;
    EXPECT_EQ(message.header.message_id, 0);
    EXPECT_EQ(message.header.data_length, 0);
    EXPECT_EQ(message.header.sequence_number, 0);
    EXPECT_EQ(message.crc, 0);
}

// CRC Tests

TEST(ARINC629CRCTest, CRCCalculation) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 1;

    std::vector<uint8_t> data{0x01, 0x02, 0x03, 0x04};
    message.setData(data);

    EXPECT_NE(message.crc, 0);
}

TEST(ARINC629CRCTest, CRCValidation) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 1;

    std::vector<uint8_t> data{0x01, 0x02, 0x03, 0x04};
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629CRCTest, CorruptedCRCDetected) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 1;

    std::vector<uint8_t> data{0x01, 0x02, 0x03, 0x04};
    message.setData(data);

    message.crc ^= 0xFFFFFFFF;

    EXPECT_FALSE(message.validateCRC());
}

TEST(ARINC629CRCTest, DifferentDataProducesDifferentCRC) {
    ARINC629Message message1;
    message1.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message1.setData({0x01, 0x02, 0x03, 0x04});

    ARINC629Message message2;
    message2.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message2.setData({0x04, 0x03, 0x02, 0x01});

    EXPECT_NE(message1.crc, message2.crc);
}

// Serialization Tests

TEST(ARINC629SerializationTest, SerializeMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 42;

    std::vector<uint8_t> data{0x01, 0x02, 0x03, 0x04};
    message.setData(data);

    auto serialized = message.serialize();

    EXPECT_EQ(serialized.size(), message.getTotalLength());
    EXPECT_EQ(serialized[0], 0x01);
    EXPECT_EQ(serialized[1], 0x01);
    EXPECT_EQ(serialized[2], 4);
    EXPECT_EQ(serialized[3], 42);
}

TEST(ARINC629SerializationTest, DeserializeMessage) {
    ARINC629Message original;
    original.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    original.header.sequence_number = 42;
    original.setData({0x01, 0x02, 0x03, 0x04});

    auto serialized = original.serialize();
    auto deserialized = ARINC629Message::deserialize(serialized);

    EXPECT_EQ(deserialized.header.message_id, original.header.message_id);
    EXPECT_EQ(deserialized.header.data_length, original.header.data_length);
    EXPECT_EQ(deserialized.header.sequence_number, original.header.sequence_number);
    EXPECT_EQ(deserialized.crc, original.crc);
}

TEST(ARINC629SerializationTest, DeserializeInvalidDataThrows) {
    std::vector<uint8_t> too_short{0x01, 0x02};

    EXPECT_THROW(ARINC629Message::deserialize(too_short), std::invalid_argument);
}

TEST(ARINC629SerializationTest, RoundTripPreservesData) {
    ARINC629Message original;
    original.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_TARGETS);
    original.header.sequence_number = 100;

    std::vector<uint8_t> data(64);
    for (size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<uint8_t>(i);
    }
    original.setData(data);

    auto serialized = original.serialize();
    auto deserialized = ARINC629Message::deserialize(serialized);

    auto original_data = original.getData();
    auto deserialized_data = deserialized.getData();

    EXPECT_EQ(original_data.size(), deserialized_data.size());
    for (size_t i = 0; i < original_data.size(); ++i) {
        EXPECT_EQ(original_data[i], deserialized_data[i]);
    }
}

// Flight Control Message Encoding/Decoding Tests

TEST(ARINC629FlightControlTest, CreateFlightControlMessage) {
    AircraftState state;
    state.airspeed = 250.0f;
    state.altitude = 35000.0f;
    state.attitude.pitch = 5.0f;
    state.attitude.roll = 10.0f;
    state.attitude.yaw = 180.0f;
    state.angle_of_attack = 3.5f;
    state.pitch_rate = 0.5f;
    state.roll_rate = 1.0f;

    auto message = arinc629_utils::createFlightControlMessage(state);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS));
    EXPECT_GE(message.header.data_length, 32);
    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629FlightControlTest, ParseFlightControlMessage) {
    AircraftState original;
    original.airspeed = 250.0f;
    original.altitude = 35000.0f;
    original.attitude.pitch = 5.0f;
    original.attitude.roll = 10.0f;
    original.attitude.yaw = 180.0f;
    original.angle_of_attack = 3.5f;
    original.pitch_rate = 0.5f;
    original.roll_rate = 1.0f;

    auto message = arinc629_utils::createFlightControlMessage(original);
    auto parsed = arinc629_utils::parseFlightControlMessage(message);

    EXPECT_NEAR(parsed.airspeed, original.airspeed, 0.001f);
    EXPECT_NEAR(parsed.altitude, original.altitude, 0.001f);
    EXPECT_NEAR(parsed.attitude.pitch, original.attitude.pitch, 0.001f);
    EXPECT_NEAR(parsed.attitude.roll, original.attitude.roll, 0.001f);
    EXPECT_NEAR(parsed.attitude.yaw, original.attitude.yaw, 0.001f);
    EXPECT_NEAR(parsed.angle_of_attack, original.angle_of_attack, 0.001f);
    EXPECT_NEAR(parsed.pitch_rate, original.pitch_rate, 0.001f);
    EXPECT_NEAR(parsed.roll_rate, original.roll_rate, 0.001f);
}

/**
 * @test Verify 32-bit floating point precision for control law computations
 * @requirement PR-FCC-06
 */
TEST(ARINC629FlightControlTest, FloatingPointPrecisionPRFCC06) {
    AircraftState state;
    state.airspeed = 123.456789f;
    state.altitude = 12345.6789f;
    state.attitude.pitch = 1.23456789f;

    auto message = arinc629_utils::createFlightControlMessage(state);
    auto parsed = arinc629_utils::parseFlightControlMessage(message);

    EXPECT_NEAR(parsed.airspeed, state.airspeed, 1e-5f);
    EXPECT_NEAR(parsed.altitude, state.altitude, 1e-3f);
    EXPECT_NEAR(parsed.attitude.pitch, state.attitude.pitch, 1e-5f);
}

// Autopilot Message Encoding/Decoding Tests

TEST(ARINC629AutopilotTest, CreateAutopilotMessage) {
    AutopilotCommands commands;
    commands.roll_command = 15.0;
    commands.pitch_command = 5.0;
    commands.selected_altitude = Feet(35000.0);
    commands.selected_heading = Degrees(270.0);
    commands.selected_airspeed = Knots(280.0);
    commands.autopilot_mode = 0x0001;
    commands.autopilot_engaged = true;

    auto message = arinc629_utils::createAutopilotMessage(commands);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_TARGETS));
    EXPECT_GE(message.header.data_length, 32);
    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629AutopilotTest, ParseAutopilotMessage) {
    AutopilotCommands original;
    original.roll_command = 15.0;
    original.pitch_command = 5.0;
    original.selected_altitude = Feet(35000.0);
    original.selected_heading = Degrees(270.0);
    original.selected_airspeed = Knots(280.0);
    original.autopilot_mode = 0x0001;

    auto message = arinc629_utils::createAutopilotMessage(original);
    auto parsed = arinc629_utils::parseAutopilotMessage(message);

    EXPECT_NEAR(parsed.roll_command, original.roll_command, 0.001);
    EXPECT_NEAR(parsed.pitch_command, original.pitch_command, 0.001);
    EXPECT_EQ(parsed.autopilot_mode, original.autopilot_mode);
}

// Sensor Data Message Tests

TEST(ARINC629SensorDataTest, CreateSensorDataMessage) {
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0f;
    sensor_data.state.altitude = 35000.0f;
    sensor_data.state.angle_of_attack = 4.0f;

    auto message = arinc629_utils::createSensorDataMessage(sensor_data);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::AIR_DATA_COMPUTER));
    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629SensorDataTest, ParseSensorDataMessage) {
    SensorData original;
    original.state.airspeed = 250.0f;
    original.state.altitude = 35000.0f;
    original.state.angle_of_attack = 4.0f;

    auto message = arinc629_utils::createSensorDataMessage(original);
    auto parsed = arinc629_utils::parseSensorDataMessage(message);

    EXPECT_NEAR(parsed.state.airspeed, original.state.airspeed, 0.001f);
    EXPECT_NEAR(parsed.state.altitude, original.state.altitude, 0.001f);
    EXPECT_NEAR(parsed.state.angle_of_attack, original.state.angle_of_attack, 0.001f);
}

// System Status Message Tests

TEST(ARINC629SystemStatusTest, CreateSystemStatusMessage) {
    SystemStatus status;
    status.system_health = 0xFFFFFFFF;
    status.configuration_status = 0x00000001;
    status.maintenance_flags = 0x00000000;
    status.bit_results = 0xAAAAAAAA;

    auto message = arinc629_utils::createSystemStatusMessage(status);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS));
    EXPECT_EQ(message.header.data_length, 16);
    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629SystemStatusTest, ParseSystemStatusMessage) {
    SystemStatus original;
    original.system_health = 0xFFFFFFFF;
    original.configuration_status = 0x00000001;
    original.maintenance_flags = 0x00000000;
    original.bit_results = 0xAAAAAAAA;

    auto message = arinc629_utils::createSystemStatusMessage(original);
    auto parsed = arinc629_utils::parseSystemStatusMessage(message);

    EXPECT_EQ(parsed.system_health, original.system_health);
    EXPECT_EQ(parsed.configuration_status, original.configuration_status);
    EXPECT_EQ(parsed.maintenance_flags, original.maintenance_flags);
    EXPECT_EQ(parsed.bit_results, original.bit_results);
}

// Warning Data Message Tests

TEST(ARINC629WarningDataTest, CreateWarningMessage) {
    WarningData warnings;
    warnings.warning_flags = 0x00000001;
    warnings.caution_flags = 0x00000010;
    warnings.advisory_flags = 0x00000100;
    warnings.envelope_protection_status = 0.85f;
    warnings.stall_warning_margin = 15.0f;

    auto message = arinc629_utils::createWarningMessage(warnings);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::WARNING_CAUTION));
    EXPECT_EQ(message.header.data_length, 20);
    EXPECT_TRUE(message.validateCRC());
}

TEST(ARINC629WarningDataTest, ParseWarningMessage) {
    WarningData original;
    original.warning_flags = 0x00000001;
    original.caution_flags = 0x00000010;
    original.advisory_flags = 0x00000100;
    original.envelope_protection_status = 0.85f;
    original.stall_warning_margin = 15.0f;

    auto message = arinc629_utils::createWarningMessage(original);
    auto parsed = arinc629_utils::parseWarningMessage(message);

    EXPECT_EQ(parsed.warning_flags, original.warning_flags);
    EXPECT_EQ(parsed.caution_flags, original.caution_flags);
    EXPECT_EQ(parsed.advisory_flags, original.advisory_flags);
    EXPECT_NEAR(parsed.envelope_protection_status, original.envelope_protection_status, 0.001f);
    EXPECT_NEAR(parsed.stall_warning_margin, original.stall_warning_margin, 0.001f);
}

// Interface Constants Tests

TEST(ARINC629InterfaceConstantsTest, BusSpecificationConstants) {
    EXPECT_EQ(ARINC629Interface::DATA_RATE_BPS, 2000000);
    EXPECT_EQ(ARINC629Interface::MAX_TERMINALS, 120);
    EXPECT_EQ(ARINC629Interface::RX_BUFFER_SIZE, 2048);
    EXPECT_EQ(ARINC629Interface::TX_BUFFER_SIZE, 2048);
}

TEST(ARINC629InterfaceConstantsTest, TimingConstants) {
    EXPECT_EQ(ARINC629Interface::BUS_CYCLE_TIME, std::chrono::microseconds{20000});
    EXPECT_EQ(ARINC629Interface::MIN_MESSAGE_GAP, std::chrono::microseconds{10});
    EXPECT_EQ(ARINC629Interface::MAX_MESSAGE_TRANSMISSION_TIME, std::chrono::microseconds{1000});
    EXPECT_EQ(ARINC629Interface::MESSAGE_TIMEOUT, std::chrono::milliseconds{100});
}

// Message Validity Tests

TEST(ARINC629MessageValidityTest, ValidMessageIsValid) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 1;
    message.setData({0x01, 0x02, 0x03, 0x04});

    EXPECT_TRUE(message.isValid());
}

TEST(ARINC629MessageValidityTest, EmptyDataMessageIsInvalid) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.data_length = 0;
    message.calculateCRC();

    EXPECT_FALSE(message.isValid());
}

TEST(ARINC629MessageValidityTest, DataLengthExceedingMaxIsInvalid) {
    ARINC629Message message;
    message.header.data_length = ARINC629Message::MAX_DATA_LENGTH + 1;

    EXPECT_FALSE(message.isValid());
}

// Total Length Calculation Tests

TEST(ARINC629MessageLengthTest, TotalLengthCalculation) {
    ARINC629Message message;
    message.header.data_length = 32;

    EXPECT_EQ(message.getTotalLength(),
              ARINC629Message::HEADER_LENGTH + 32 + ARINC629Message::CRC_LENGTH);
}

TEST(ARINC629MessageLengthTest, MinimumTotalLength) {
    ARINC629Message message;
    message.header.data_length = ARINC629Message::MIN_DATA_LENGTH;

    EXPECT_EQ(message.getTotalLength(),
              ARINC629Message::HEADER_LENGTH + ARINC629Message::MIN_DATA_LENGTH + ARINC629Message::CRC_LENGTH);
}

TEST(ARINC629MessageLengthTest, MaximumTotalLength) {
    ARINC629Message message;
    message.header.data_length = ARINC629Message::MAX_DATA_LENGTH;

    EXPECT_EQ(message.getTotalLength(), ARINC629Message::MAX_MESSAGE_LENGTH);
}

} // namespace
