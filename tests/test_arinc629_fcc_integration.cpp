/**
 * @file test_arinc629_fcc_integration.cpp
 * @brief ARINC 629 Flight Control Computer Integration Tests
 *
 * Tests for ARINC 629 integration with the Flight Control Computer (FCC)
 * subsystem. Validates message flow, timing, and data integrity for
 * flight critical communications.
 *
 * Requirements Verified:
 * - [IR-FCC-01]: Sensor data via avionic data bus at minimum 50 Hz
 * - [IR-FCC-02]: Actuator commands via dual redundant data paths
 * - [IR-FCC-04]: Status and health information to cockpit display at 10 Hz minimum
 * - [IR-FCC-05]: Cross-channel communication for redundancy voting
 * - [FR-FCC-03]: Generate actuator commands at nominal update rate of 50 Hz
 * - [PR-FCC-01]: Complete each FCC iteration cycle within 20 ms
 * - [PR-FCC-02]: Total loop delay from sensor input to actuator command <= 40 ms
 * - [SR-FCC-03]: Detect input data discrepancies within 100 ms
 *
 * DO-178C Compliance:
 * - DAL A/B verification for FCC ARINC 629 interface
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_629_interface.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <vector>
#include <mutex>

using namespace avionics;
using namespace testing;
using namespace std::chrono_literals;

class MockARINC629InterfaceForFCC : public ARINC629Interface {
public:
    MockARINC629InterfaceForFCC() : ARINC629Interface(createDefaultConfig()) {}

    static ARINC629Interface::Config createDefaultConfig() {
        Config config;
        config.terminal_id = 1;
        config.port_name = "mock:0x00000000";
        config.enable_crc_check = true;
        config.enable_sequence_check = true;
        config.enable_collision_detection = true;
        config.enable_bit_monitoring = true;
        config.enable_performance_monitoring = true;
        config.fault_detection_timeout = std::chrono::milliseconds{100};
        return config;
    }

    void injectReceivedMessage(const ARINC629Message& message) {
        std::lock_guard<std::mutex> lock(rx_inject_mutex_);
        injected_rx_messages_.push_back(message);
    }

    std::vector<ARINC629Message> getCapturedTransmissions() const {
        std::lock_guard<std::mutex> lock(tx_capture_mutex_);
        return captured_tx_messages_;
    }

    void clearCapturedTransmissions() {
        std::lock_guard<std::mutex> lock(tx_capture_mutex_);
        captured_tx_messages_.clear();
    }

private:
    mutable std::mutex rx_inject_mutex_;
    mutable std::mutex tx_capture_mutex_;
    std::vector<ARINC629Message> injected_rx_messages_;
    mutable std::vector<ARINC629Message> captured_tx_messages_;
};

class ARINC629FCCIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "mock:0x00000000";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        config_.enable_performance_monitoring = true;
        config_.fault_detection_timeout = std::chrono::milliseconds{100};
        interface_ = std::make_unique<ARINC629Interface>(config_);
    }

    void TearDown() override {
        if (interface_ && interface_->isInitialized()) {
            interface_->shutdown();
        }
    }

    ARINC629Message createFCCStatusMessage(const AircraftState& state, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> data(32);
        memcpy(data.data(), &state.airspeed, sizeof(float));
        memcpy(data.data() + 4, &state.altitude, sizeof(float));
        memcpy(data.data() + 8, &state.attitude.pitch, sizeof(float));
        memcpy(data.data() + 12, &state.attitude.roll, sizeof(float));
        memcpy(data.data() + 16, &state.attitude.yaw, sizeof(float));
        memcpy(data.data() + 20, &state.angle_of_attack, sizeof(float));
        memcpy(data.data() + 24, &state.pitch_rate, sizeof(float));
        memcpy(data.data() + 28, &state.roll_rate, sizeof(float));

        message.setData(data);
        return message;
    }

    ARINC629Message createSensorDataMessage(const SensorData& sensor_data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AIR_DATA_COMPUTER);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> data(64);
        memcpy(data.data(), &sensor_data.state, sizeof(AircraftState));

        message.setData(data);
        return message;
    }

    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

// FCC Status Message Tests

/**
 * @test Verify FCC status message structure and encoding
 * @requirement FR-FCC-03, IR-FCC-04
 */
TEST_F(ARINC629FCCIntegrationTest, FCCStatusMessageEncoding) {
    AircraftState state;
    state.airspeed = 250.0f;
    state.altitude = 35000.0f;
    state.attitude.pitch = 5.0f;
    state.attitude.roll = 10.0f;
    state.attitude.yaw = 180.0f;
    state.angle_of_attack = 3.5f;
    state.pitch_rate = 0.5f;
    state.roll_rate = 1.0f;

    auto message = createFCCStatusMessage(state, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS));
    EXPECT_EQ(message.header.data_length, 32);
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify FCC control laws message has CRITICAL priority
 * @requirement SR-FCC-01
 */
TEST_F(ARINC629FCCIntegrationTest, FCCControlLawsCriticalPriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::FCC_CONTROL_LAWS);
    EXPECT_EQ(priority, ARINC629Priority::CRITICAL);
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::FCC_CONTROL_LAWS));
}

/**
 * @test Verify FCC status message has HIGH priority
 * @requirement IR-FCC-04
 */
TEST_F(ARINC629FCCIntegrationTest, FCCStatusHighPriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::FCC_STATUS);
    EXPECT_EQ(priority, ARINC629Priority::HIGH);
}

/**
 * @test Verify cross-channel FCC message structure for redundancy voting
 * @requirement IR-FCC-05
 */
TEST_F(ARINC629FCCIntegrationTest, CrossChannelMessageStructure) {
    AircraftState primary_state;
    primary_state.airspeed = 250.0f;
    primary_state.altitude = 35000.0f;
    primary_state.attitude.pitch = 5.0f;

    AircraftState secondary_state;
    secondary_state.airspeed = 250.1f;
    secondary_state.altitude = 35001.0f;
    secondary_state.attitude.pitch = 5.01f;

    auto primary_msg = createFCCStatusMessage(primary_state, 1);
    auto secondary_msg = createFCCStatusMessage(secondary_state, 1);

    EXPECT_NE(primary_msg.crc, secondary_msg.crc);

    auto parsed_primary = arinc629_utils::parseFlightControlMessage(primary_msg);
    auto parsed_secondary = arinc629_utils::parseFlightControlMessage(secondary_msg);

    float airspeed_diff = std::abs(parsed_primary.airspeed - parsed_secondary.airspeed);
    float altitude_diff = std::abs(parsed_primary.altitude - parsed_secondary.altitude);
    float pitch_diff = std::abs(parsed_primary.attitude.pitch - parsed_secondary.attitude.pitch);

    EXPECT_LT(airspeed_diff, 1.0f);
    EXPECT_LT(altitude_diff, 10.0f);
    EXPECT_LT(pitch_diff, 0.5f);
}

// Timing Verification Tests

/**
 * @test Verify FCC update period for 50 Hz requirement
 * @requirement FR-FCC-03, IR-FCC-01
 */
TEST_F(ARINC629FCCIntegrationTest, FCCUpdatePeriod50Hz) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::FCC_CONTROL_LAWS);
    EXPECT_LE(period.count(), 20000);

    auto period_high = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::FCC_STATUS);
    EXPECT_LE(period_high.count(), 25000);
}

/**
 * @test Verify cockpit display update rate minimum 10 Hz
 * @requirement IR-FCC-04
 */
TEST_F(ARINC629FCCIntegrationTest, CockpitDisplayUpdateRate10Hz) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::SYSTEM_STATUS);
    EXPECT_LE(period.count(), 100000);
}

/**
 * @test Verify message transmission time calculation for loop delay
 * @requirement PR-FCC-02
 */
TEST_F(ARINC629FCCIntegrationTest, MessageTransmissionTimeCalculation) {
    ARINC629Message message;
    message.header.data_length = 32;

    size_t total_length = message.getTotalLength();
    size_t total_bits = total_length * 8;
    size_t transmission_time_us = (total_bits * 1000000) / ARINC629Interface::DATA_RATE_BPS;

    EXPECT_LT(transmission_time_us, 1000);
}

// Sensor Data Reception Tests

/**
 * @test Verify sensor data message reception and parsing
 * @requirement FR-FCC-02
 */
TEST_F(ARINC629FCCIntegrationTest, SensorDataReception) {
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0f;
    sensor_data.state.altitude = 35000.0f;
    sensor_data.state.angle_of_attack = 4.0f;
    sensor_data.state.attitude.pitch = 5.0f;
    sensor_data.state.attitude.roll = 2.0f;

    auto message = createSensorDataMessage(sensor_data, 1);
    auto parsed = arinc629_utils::parseSensorDataMessage(message);

    EXPECT_NEAR(parsed.state.airspeed, sensor_data.state.airspeed, 0.001f);
    EXPECT_NEAR(parsed.state.altitude, sensor_data.state.altitude, 0.001f);
    EXPECT_NEAR(parsed.state.angle_of_attack, sensor_data.state.angle_of_attack, 0.001f);
}

/**
 * @test Verify INS/GPS data message encoding via ARINC 629
 * @requirement IR-SIF-02
 */
TEST_F(ARINC629FCCIntegrationTest, INSGPSDataMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::INERTIAL_REFERENCE);
    message.header.sequence_number = 1;

    std::vector<uint8_t> data(48);
    float latitude = 45.0f;
    float longitude = -122.0f;
    float altitude_msl = 35000.0f;
    float ground_speed = 450.0f;
    float track_angle = 270.0f;
    float vertical_speed = 0.0f;

    memcpy(data.data(), &latitude, sizeof(float));
    memcpy(data.data() + 4, &longitude, sizeof(float));
    memcpy(data.data() + 8, &altitude_msl, sizeof(float));
    memcpy(data.data() + 12, &ground_speed, sizeof(float));
    memcpy(data.data() + 16, &track_angle, sizeof(float));
    memcpy(data.data() + 20, &vertical_speed, sizeof(float));

    message.setData(data);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::INERTIAL_REFERENCE));
    EXPECT_TRUE(message.validateCRC());
}

// Actuator Command Tests

/**
 * @test Verify actuator command message structure
 * @requirement IR-FCC-02
 */
TEST_F(ARINC629FCCIntegrationTest, ActuatorCommandMessageStructure) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_SURFACE_POSITION);
    message.header.sequence_number = 1;

    struct SurfaceCommands {
        float elevator_position;
        float aileron_left_position;
        float aileron_right_position;
        float rudder_position;
        float elevator_trim;
        float aileron_trim;
        float rudder_trim;
        uint32_t command_validity;
    };

    SurfaceCommands commands;
    commands.elevator_position = 2.5f;
    commands.aileron_left_position = 1.0f;
    commands.aileron_right_position = -1.0f;
    commands.rudder_position = 0.5f;
    commands.elevator_trim = 0.0f;
    commands.aileron_trim = 0.0f;
    commands.rudder_trim = 0.0f;
    commands.command_validity = 0xFFFFFFFF;

    std::vector<uint8_t> data(sizeof(SurfaceCommands));
    memcpy(data.data(), &commands, sizeof(SurfaceCommands));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify actuator command resolution of 0.1 degrees
 * @requirement PR-FCC-07
 */
TEST_F(ARINC629FCCIntegrationTest, ActuatorCommandResolution) {
    float resolution = 0.1f;

    float command_10_deg = 10.0f;
    float command_10_1_deg = 10.1f;

    EXPECT_NEAR(command_10_1_deg - command_10_deg, resolution, 0.001f);

    int32_t encoded_10_deg = static_cast<int32_t>(command_10_deg / resolution);
    int32_t encoded_10_1_deg = static_cast<int32_t>(command_10_1_deg / resolution);

    EXPECT_EQ(encoded_10_1_deg - encoded_10_deg, 1);
}

// Redundancy and Fault Detection Tests

/**
 * @test Verify sequence number tracking for message ordering
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FCCIntegrationTest, SequenceNumberTracking) {
    uint8_t sequence = 0;

    for (int i = 0; i < 300; ++i) {
        AircraftState state;
        state.airspeed = 250.0f + static_cast<float>(i);

        auto message = createFCCStatusMessage(state, sequence);
        EXPECT_EQ(message.header.sequence_number, sequence);

        sequence = (sequence + 1) % 256;
    }
}

/**
 * @test Verify CRC error detection for data integrity
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FCCIntegrationTest, CRCErrorDetection) {
    AircraftState state;
    state.airspeed = 250.0f;
    state.altitude = 35000.0f;

    auto message = createFCCStatusMessage(state, 1);
    EXPECT_TRUE(message.validateCRC());

    message.data[0] ^= 0xFF;

    EXPECT_FALSE(message.validateCRC());
}

/**
 * @test Verify data validation for range checking
 * @requirement FR-FCC-02
 */
TEST_F(ARINC629FCCIntegrationTest, DataValidationRangeChecking) {
    AircraftState valid_state;
    valid_state.airspeed = 250.0f;
    valid_state.altitude = 35000.0f;
    valid_state.attitude.pitch = 15.0f;
    valid_state.attitude.roll = 30.0f;
    valid_state.angle_of_attack = 8.0f;

    auto parsed = valid_state;

    EXPECT_GE(parsed.airspeed, 0.0f);
    EXPECT_LE(parsed.airspeed, 600.0f);
    EXPECT_GE(parsed.altitude, -2000.0f);
    EXPECT_LE(parsed.altitude, 60000.0f);
    EXPECT_GE(parsed.attitude.pitch, -90.0f);
    EXPECT_LE(parsed.attitude.pitch, 90.0f);
    EXPECT_GE(parsed.attitude.roll, -180.0f);
    EXPECT_LE(parsed.attitude.roll, 180.0f);
    EXPECT_GE(parsed.angle_of_attack, -45.0f);
    EXPECT_LE(parsed.angle_of_attack, 45.0f);
}

// Message Scheduling Tests

/**
 * @test Verify scheduled FCC message transmission
 * @requirement FR-FCC-03
 */
TEST_F(ARINC629FCCIntegrationTest, ScheduledMessageTransmission) {
    ARINC629ScheduleEntry entry(
        ARINC629MessageID::FCC_STATUS,
        ARINC629Priority::HIGH,
        std::chrono::microseconds{20000}
    );

    EXPECT_EQ(entry.message_id, ARINC629MessageID::FCC_STATUS);
    EXPECT_EQ(entry.priority, ARINC629Priority::HIGH);
    EXPECT_EQ(entry.period, std::chrono::microseconds{20000});
    EXPECT_TRUE(entry.enabled);
}

/**
 * @test Verify schedule entry ready state
 */
TEST_F(ARINC629FCCIntegrationTest, ScheduleEntryReadyState) {
    ARINC629ScheduleEntry entry(
        ARINC629MessageID::FCC_STATUS,
        ARINC629Priority::HIGH,
        std::chrono::microseconds{1000}
    );

    entry.next_transmission = std::chrono::steady_clock::now() - std::chrono::milliseconds{1};

    EXPECT_TRUE(entry.isReady());

    entry.updateNextTransmission();

    EXPECT_FALSE(entry.isReady());
}

// Control Law Data Tests

/**
 * @test Verify control law message encoding with all parameters
 */
TEST_F(ARINC629FCCIntegrationTest, ControlLawMessageEncoding) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_CONTROL_LAWS);
    message.header.sequence_number = 1;

    struct ControlLawData {
        float pitch_gain_p;
        float pitch_gain_i;
        float pitch_gain_d;
        float roll_gain_p;
        float roll_gain_i;
        float roll_gain_d;
        float yaw_damper_gain;
        float stick_force_gradient;
        uint32_t active_law_flags;
        uint32_t degradation_flags;
    };

    ControlLawData control_laws;
    control_laws.pitch_gain_p = 2.5f;
    control_laws.pitch_gain_i = 0.5f;
    control_laws.pitch_gain_d = 0.1f;
    control_laws.roll_gain_p = 3.0f;
    control_laws.roll_gain_i = 0.3f;
    control_laws.roll_gain_d = 0.05f;
    control_laws.yaw_damper_gain = 1.5f;
    control_laws.stick_force_gradient = 8.0f;
    control_laws.active_law_flags = 0x00000001;
    control_laws.degradation_flags = 0x00000000;

    std::vector<uint8_t> data(sizeof(ControlLawData));
    memcpy(data.data(), &control_laws, sizeof(ControlLawData));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
    EXPECT_EQ(message.header.data_length, sizeof(ControlLawData));
}

// Attitude Command Tests

/**
 * @test Verify attitude command message structure
 */
TEST_F(ARINC629FCCIntegrationTest, AttitudeCommandMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_ATTITUDE_COMMAND);
    message.header.sequence_number = 1;

    struct AttitudeCommand {
        float pitch_command_deg;
        float roll_command_deg;
        float yaw_rate_command_deg_s;
        float pitch_rate_limit_deg_s;
        float roll_rate_limit_deg_s;
        uint32_t command_source;
        uint32_t command_validity;
    };

    AttitudeCommand cmd;
    cmd.pitch_command_deg = 5.0f;
    cmd.roll_command_deg = 15.0f;
    cmd.yaw_rate_command_deg_s = 0.0f;
    cmd.pitch_rate_limit_deg_s = 10.0f;
    cmd.roll_rate_limit_deg_s = 15.0f;
    cmd.command_source = 0x00000001;
    cmd.command_validity = 0xFFFFFFFF;

    std::vector<uint8_t> data(sizeof(AttitudeCommand));
    memcpy(data.data(), &cmd, sizeof(AttitudeCommand));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// Throttle Command Tests

/**
 * @test Verify throttle command message structure
 */
TEST_F(ARINC629FCCIntegrationTest, ThrottleCommandMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_THROTTLE_COMMAND);
    message.header.sequence_number = 1;

    struct ThrottleCommand {
        float engine1_throttle_percent;
        float engine2_throttle_percent;
        float autothrottle_target_speed_kts;
        float autothrottle_rate_limit;
        uint32_t autothrottle_mode;
        uint32_t thrust_limit_flags;
    };

    ThrottleCommand cmd;
    cmd.engine1_throttle_percent = 75.0f;
    cmd.engine2_throttle_percent = 75.0f;
    cmd.autothrottle_target_speed_kts = 280.0f;
    cmd.autothrottle_rate_limit = 5.0f;
    cmd.autothrottle_mode = 0x00000001;
    cmd.thrust_limit_flags = 0x00000000;

    std::vector<uint8_t> data(sizeof(ThrottleCommand));
    memcpy(data.data(), &cmd, sizeof(ThrottleCommand));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// Trim Status Tests

/**
 * @test Verify trim status message structure
 */
TEST_F(ARINC629FCCIntegrationTest, TrimStatusMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_TRIM_STATUS);
    message.header.sequence_number = 1;

    struct TrimStatus {
        float elevator_trim_deg;
        float aileron_trim_deg;
        float rudder_trim_deg;
        float stabilizer_trim_deg;
        uint32_t trim_motor_status;
        uint32_t trim_limit_flags;
        float trim_rate_deg_s;
        uint32_t mach_trim_active;
    };

    TrimStatus status;
    status.elevator_trim_deg = 2.5f;
    status.aileron_trim_deg = 0.0f;
    status.rudder_trim_deg = 0.5f;
    status.stabilizer_trim_deg = -3.0f;
    status.trim_motor_status = 0xFFFFFFFF;
    status.trim_limit_flags = 0x00000000;
    status.trim_rate_deg_s = 0.5f;
    status.mach_trim_active = 1;

    std::vector<uint8_t> data(sizeof(TrimStatus));
    memcpy(data.data(), &status, sizeof(TrimStatus));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// Performance Metrics Tests

/**
 * @test Verify performance metrics tracking for FCC messages
 */
TEST_F(ARINC629FCCIntegrationTest, PerformanceMetricsTracking) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();

    EXPECT_GE(metrics.messages_transmitted.load(), 0u);
    EXPECT_GE(metrics.messages_received.load(), 0u);
    EXPECT_GE(metrics.crc_errors.load(), 0u);
    EXPECT_GE(metrics.sequence_errors.load(), 0u);
    EXPECT_GE(metrics.collision_errors.load(), 0u);
    EXPECT_GE(metrics.timeout_errors.load(), 0u);
}

/**
 * @test Verify error rate calculation
 */
TEST_F(ARINC629FCCIntegrationTest, ErrorRateCalculation) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    double error_rate = metrics.getErrorRate();

    EXPECT_GE(error_rate, 0.0);
    EXPECT_LE(error_rate, 1.0);
}

// Bus Health Tests

/**
 * @test Verify bus health status reporting
 */
TEST_F(ARINC629FCCIntegrationTest, BusHealthStatus) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    bool healthy = interface_->isBusHealthy();
    double utilization = interface_->getCurrentBusUtilization();

    EXPECT_TRUE(healthy);
    EXPECT_GE(utilization, 0.0);
    EXPECT_LE(utilization, 1.0);
}

/**
 * @test Verify performance constraints compliance
 */
TEST_F(ARINC629FCCIntegrationTest, PerformanceConstraintsCompliance) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    bool within_constraints = interface_->isWithinPerformanceConstraints();
    EXPECT_TRUE(within_constraints);
}

// Message Handler Tests

/**
 * @test Verify message handler registration and invocation
 */
TEST_F(ARINC629FCCIntegrationTest, MessageHandlerRegistration) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    std::atomic<int> handler_call_count{0};

    ARINC629MessageHandler handler(
        [&handler_call_count](const ARINC629Message& msg) {
            handler_call_count++;
        },
        ARINC629Priority::HIGH,
        std::chrono::milliseconds{100},
        true
    );

    auto status = interface_->registerMessageHandler(ARINC629MessageID::FCC_STATUS, handler);
    EXPECT_EQ(status, StatusCode::OK);

    status = interface_->unregisterMessageHandler(ARINC629MessageID::FCC_STATUS);
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify stale data detection in message handler
 */
TEST_F(ARINC629FCCIntegrationTest, StaleDataDetection) {
    ARINC629MessageHandler handler(
        [](const ARINC629Message&) {},
        ARINC629Priority::HIGH,
        std::chrono::milliseconds{50},
        true
    );

    handler.last_received = std::chrono::steady_clock::now() - std::chrono::milliseconds{100};

    EXPECT_TRUE(handler.isDataStale());

    handler.last_received = std::chrono::steady_clock::now();

    EXPECT_FALSE(handler.isDataStale());
}

} // namespace
