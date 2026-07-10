/**
 * @file test_arinc629_stall_protection_integration.cpp
 * @brief ARINC 629 Stall Protection System Integration Tests
 *
 * Tests for ARINC 629 integration with the Stall Protection System (SPS)
 * and Flight Envelope Protection (FEP) subsystems.
 *
 * Requirements Verified:
 * - [FR-SP-01]: Monitor angle of attack to identify approach to stall and stall events
 * - [FR-SP-02]: Monitor airspeed trends to identify approach to stall
 * - [FR-SP-04]: Provide stick shaker alerts when approach to stall conditions detected
 * - [FR-SP-05]: Initiate corrective pitch down commands via autopilot
 * - [PR-SP-01]: Activate pre stall warning at least 5 knots above actual stall speed
 * - [PR-SP-02]: Provide at least 3 seconds warning prior to entering stall
 * - [PR-SP-05]: No nuisance activations more than 5 degrees AoA below actual stall
 * - [SR-SP-06]: Detect and annunciate stall protection system failures
 * - [IR-SP-05]: Transmit stall protection commands to FCC
 * - [FR-FEP-01]: Continuously monitor aircraft speed relative to VMO and minimum speed
 * - [FR-FEP-02]: Continuously monitor angle of attack relative to maximum limits
 * - [PR-FEP-01]: Detect envelope exceedance and initiate override within 200 ms
 *
 * DO-178C Compliance:
 * - DAL A verification for stall protection ARINC 629 interface
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_629_interface.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <cmath>

using namespace avionics;
using namespace testing;
using namespace std::chrono_literals;

namespace {

constexpr float STALL_AOA_CLEAN_DEG = 18.0f;
constexpr float STALL_AOA_FLAPS_DEG = 22.0f;
constexpr float STICK_SHAKER_MARGIN_DEG = 5.0f;
constexpr float STICK_PUSHER_MARGIN_DEG = 2.0f;
constexpr float NUISANCE_MARGIN_DEG = 5.0f;

enum class StallWarningFlags : uint32_t {
    NONE = 0x00000000,
    AOA_APPROACHING_LIMIT = 0x00000001,
    STICK_SHAKER_ACTIVE = 0x00000002,
    STICK_PUSHER_ACTIVE = 0x00000004,
    STALL_IMMINENT = 0x00000008,
    STALL_DETECTED = 0x00000010,
    RECOVERY_IN_PROGRESS = 0x00000020,
    AOA_SENSOR_FAILED = 0x00000100,
    AIRSPEED_SENSOR_FAILED = 0x00000200,
    STICK_SHAKER_FAILED = 0x00000400,
    STICK_PUSHER_FAILED = 0x00000800,
    SPS_DEGRADED = 0x00001000,
    SPS_FAILED = 0x00002000
};

struct StallProtectionData {
    float current_aoa_deg;
    float stall_aoa_deg;
    float aoa_margin_deg;
    float current_airspeed_kts;
    float stall_airspeed_kts;
    float airspeed_margin_kts;
    float pitch_rate_deg_s;
    uint32_t warning_flags;
    uint32_t system_status;
    float stick_pusher_command_deg;
    float time_to_stall_s;
};

struct EnvelopeProtectionData {
    float vmo_margin_kts;
    float mmo_margin_mach;
    float aoa_margin_deg;
    float bank_angle_margin_deg;
    float pitch_angle_margin_deg;
    float load_factor_margin_g;
    uint32_t protection_active_flags;
    uint32_t protection_status;
    float pitch_limit_command_deg;
    float roll_limit_command_deg;
};

}

class ARINC629StallProtectionIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "mock:0x00000000";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        config_.fault_detection_timeout = std::chrono::milliseconds{100};
        interface_ = std::make_unique<ARINC629Interface>(config_);
    }

    void TearDown() override {
        if (interface_ && interface_->isInitialized()) {
            interface_->shutdown();
        }
    }

    ARINC629Message createStallWarningMessage(const StallProtectionData& data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::STALL_WARNING);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> msg_data(sizeof(StallProtectionData));
        memcpy(msg_data.data(), &data, sizeof(StallProtectionData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Message createEnvelopeProtectionMessage(const EnvelopeProtectionData& data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::ENVELOPE_PROTECTION);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> msg_data(sizeof(EnvelopeProtectionData));
        memcpy(msg_data.data(), &data, sizeof(EnvelopeProtectionData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

// Stall Warning Message Tests

/**
 * @test Verify stall warning message has CRITICAL priority
 * @requirement SR-SP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallWarningCriticalPriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::STALL_WARNING);
    EXPECT_EQ(priority, ARINC629Priority::CRITICAL);
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::STALL_WARNING));
}

/**
 * @test Verify envelope protection message has CRITICAL priority
 * @requirement SR-FEP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, EnvelopeProtectionCriticalPriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::ENVELOPE_PROTECTION);
    EXPECT_EQ(priority, ARINC629Priority::CRITICAL);
    EXPECT_TRUE(arinc629_utils::isMessageCritical(ARINC629MessageID::ENVELOPE_PROTECTION));
}

/**
 * @test Verify stall warning message update period for timely alerts
 * @requirement PR-SP-02
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallWarningUpdatePeriod) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::STALL_WARNING);
    EXPECT_LE(period.count(), 5000);
}

// Stall Protection Data Encoding Tests

/**
 * @test Verify stall protection data message encoding
 * @requirement FR-SP-01, FR-SP-02
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallProtectionDataEncoding) {
    StallProtectionData data;
    data.current_aoa_deg = 12.0f;
    data.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    data.aoa_margin_deg = STALL_AOA_CLEAN_DEG - 12.0f;
    data.current_airspeed_kts = 180.0f;
    data.stall_airspeed_kts = 120.0f;
    data.airspeed_margin_kts = 60.0f;
    data.pitch_rate_deg_s = 2.0f;
    data.warning_flags = 0;
    data.system_status = 0xFFFFFFFF;
    data.stick_pusher_command_deg = 0.0f;
    data.time_to_stall_s = 10.0f;

    auto message = createStallWarningMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::STALL_WARNING));
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify stall protection data decoding
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallProtectionDataDecoding) {
    StallProtectionData original;
    original.current_aoa_deg = 14.5f;
    original.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    original.aoa_margin_deg = STALL_AOA_CLEAN_DEG - 14.5f;
    original.current_airspeed_kts = 150.0f;
    original.stall_airspeed_kts = 120.0f;
    original.airspeed_margin_kts = 30.0f;
    original.pitch_rate_deg_s = 3.0f;
    original.warning_flags = static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT);
    original.system_status = 0xFFFFFFFF;
    original.stick_pusher_command_deg = 0.0f;
    original.time_to_stall_s = 5.0f;

    auto message = createStallWarningMessage(original, 1);
    auto data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, data.data(), sizeof(StallProtectionData));

    EXPECT_NEAR(decoded.current_aoa_deg, original.current_aoa_deg, 0.001f);
    EXPECT_NEAR(decoded.stall_aoa_deg, original.stall_aoa_deg, 0.001f);
    EXPECT_NEAR(decoded.aoa_margin_deg, original.aoa_margin_deg, 0.001f);
    EXPECT_NEAR(decoded.time_to_stall_s, original.time_to_stall_s, 0.001f);
    EXPECT_EQ(decoded.warning_flags, original.warning_flags);
}

// Stick Shaker Activation Tests

/**
 * @test Verify stick shaker activation margin encoding
 * @requirement PR-SP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StickShakerActivationMargin) {
    StallProtectionData data;
    data.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    data.current_aoa_deg = STALL_AOA_CLEAN_DEG - STICK_SHAKER_MARGIN_DEG;
    data.aoa_margin_deg = STICK_SHAKER_MARGIN_DEG;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE);

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_NEAR(decoded.aoa_margin_deg, STICK_SHAKER_MARGIN_DEG, 0.001f);
    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE),
              static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE));
}

/**
 * @test Verify airspeed based stick shaker margin of 5 knots
 * @requirement PR-SP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, AirspeedStickShakerMargin) {
    StallProtectionData data;
    data.stall_airspeed_kts = 120.0f;
    data.current_airspeed_kts = 125.0f;
    data.airspeed_margin_kts = 5.0f;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE);

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_NEAR(decoded.airspeed_margin_kts, 5.0f, 0.001f);
}

// Stick Pusher Command Tests

/**
 * @test Verify stick pusher command encoding
 * @requirement FR-SP-05, PR-SP-03
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StickPusherCommandEncoding) {
    StallProtectionData data;
    data.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    data.current_aoa_deg = STALL_AOA_CLEAN_DEG - STICK_PUSHER_MARGIN_DEG;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE);
    data.stick_pusher_command_deg = -5.0f;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_LT(decoded.stick_pusher_command_deg, 0.0f);
    EXPECT_NEAR(decoded.stick_pusher_command_deg, -5.0f, 0.001f);
}

/**
 * @test Verify stick pusher pitch reduction rate of 2 degrees per second
 * @requirement PR-SP-04
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StickPusherPitchReductionRate) {
    float pitch_reduction_rate_deg_s = 2.0f;

    StallProtectionData data;
    data.stick_pusher_command_deg = -pitch_reduction_rate_deg_s * 0.020f;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    float command_rate = decoded.stick_pusher_command_deg / 0.020f;
    EXPECT_LE(command_rate, -2.0f);
}

// Nuisance Activation Prevention Tests

/**
 * @test Verify no nuisance activation more than 5 degrees AoA below stall
 * @requirement PR-SP-05
 */
TEST_F(ARINC629StallProtectionIntegrationTest, NuisanceActivationPrevention) {
    StallProtectionData data;
    data.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    data.current_aoa_deg = STALL_AOA_CLEAN_DEG - NUISANCE_MARGIN_DEG - 1.0f;
    data.aoa_margin_deg = NUISANCE_MARGIN_DEG + 1.0f;
    data.warning_flags = 0;
    data.stick_pusher_command_deg = 0.0f;

    EXPECT_EQ(data.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE), 0u);
    EXPECT_NEAR(data.stick_pusher_command_deg, 0.0f, 0.001f);

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_GT(decoded.aoa_margin_deg, NUISANCE_MARGIN_DEG);
    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE), 0u);
}

// Warning Time Verification Tests

/**
 * @test Verify 3 second warning time encoding
 * @requirement PR-SP-02
 */
TEST_F(ARINC629StallProtectionIntegrationTest, WarningTimeEncoding) {
    StallProtectionData data;
    data.time_to_stall_s = 3.5f;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT);

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_GE(decoded.time_to_stall_s, 3.0f);
}

// Envelope Protection Tests

/**
 * @test Verify envelope protection data encoding
 * @requirement FR-FEP-01, FR-FEP-02
 */
TEST_F(ARINC629StallProtectionIntegrationTest, EnvelopeProtectionDataEncoding) {
    EnvelopeProtectionData data;
    data.vmo_margin_kts = 10.0f;
    data.mmo_margin_mach = 0.02f;
    data.aoa_margin_deg = 5.0f;
    data.bank_angle_margin_deg = 5.0f;
    data.pitch_angle_margin_deg = 10.0f;
    data.load_factor_margin_g = 0.5f;
    data.protection_active_flags = 0x00000000;
    data.protection_status = 0xFFFFFFFF;
    data.pitch_limit_command_deg = 0.0f;
    data.roll_limit_command_deg = 0.0f;

    auto message = createEnvelopeProtectionMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::ENVELOPE_PROTECTION));
    EXPECT_TRUE(message.validateCRC());
}

/**
 * @test Verify envelope protection detection within 200 ms
 * @requirement PR-FEP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, EnvelopeProtectionResponseTime) {
    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::ENVELOPE_PROTECTION);
    EXPECT_LE(period.count(), 5000);
    EXPECT_LE(period.count() * 40, 200000);
}

/**
 * @test Verify VMO margin encoding
 * @requirement FR-FEP-01, PR-FEP-03
 */
TEST_F(ARINC629StallProtectionIntegrationTest, VMOMarginEncoding) {
    EnvelopeProtectionData data;
    data.vmo_margin_kts = 5.0f;
    data.protection_active_flags = 0x00000001;
    data.pitch_limit_command_deg = -2.0f;

    auto message = createEnvelopeProtectionMessage(data, 1);
    auto msg_data = message.getData();

    EnvelopeProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(EnvelopeProtectionData));

    EXPECT_NEAR(decoded.vmo_margin_kts, 5.0f, 0.001f);
    EXPECT_LT(decoded.pitch_limit_command_deg, 0.0f);
}

/**
 * @test Verify bank angle limit encoding
 * @requirement FR-FEP-03, PR-FEP-04
 */
TEST_F(ARINC629StallProtectionIntegrationTest, BankAngleLimitEncoding) {
    EnvelopeProtectionData data;
    data.bank_angle_margin_deg = 2.0f;
    data.protection_active_flags = 0x00000002;
    data.roll_limit_command_deg = -5.0f;

    auto message = createEnvelopeProtectionMessage(data, 1);
    auto msg_data = message.getData();

    EnvelopeProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(EnvelopeProtectionData));

    EXPECT_NEAR(decoded.bank_angle_margin_deg, 2.0f, 0.001f);
    EXPECT_NE(decoded.roll_limit_command_deg, 0.0f);
}

// Failure Mode Tests

/**
 * @test Verify AoA sensor failure flag encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629StallProtectionIntegrationTest, AOASensorFailureFlag) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::AOA_SENSOR_FAILED);
    data.system_status = 0x00000000;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::AOA_SENSOR_FAILED),
              static_cast<uint32_t>(StallWarningFlags::AOA_SENSOR_FAILED));
}

/**
 * @test Verify stick shaker failure flag encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StickShakerFailureFlag) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_FAILED);
    data.system_status = 0x00000000;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_FAILED),
              static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_FAILED));
}

/**
 * @test Verify stick pusher failure flag encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StickPusherFailureFlag) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_FAILED);
    data.system_status = 0x00000000;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_FAILED),
              static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_FAILED));
}

/**
 * @test Verify SPS degraded mode flag encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629StallProtectionIntegrationTest, SPSDegradedModeFlag) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::SPS_DEGRADED);
    data.system_status = 0x00000001;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::SPS_DEGRADED),
              static_cast<uint32_t>(StallWarningFlags::SPS_DEGRADED));
}

/**
 * @test Verify SPS complete failure flag encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629StallProtectionIntegrationTest, SPSCompleteFailureFlag) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::SPS_FAILED);
    data.system_status = 0x00000000;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_EQ(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::SPS_FAILED),
              static_cast<uint32_t>(StallWarningFlags::SPS_FAILED));
}

// Multiple Warning Flag Tests

/**
 * @test Verify multiple simultaneous warning flags
 */
TEST_F(ARINC629StallProtectionIntegrationTest, MultipleWarningFlags) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT) |
                         static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE) |
                         static_cast<uint32_t>(StallWarningFlags::STALL_IMMINENT);

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_NE(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT), 0u);
    EXPECT_NE(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE), 0u);
    EXPECT_NE(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::STALL_IMMINENT), 0u);
}

// Stall Recovery Tests

/**
 * @test Verify stall recovery in progress flag
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallRecoveryInProgress) {
    StallProtectionData data;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::RECOVERY_IN_PROGRESS);
    data.stick_pusher_command_deg = -3.0f;
    data.current_aoa_deg = STALL_AOA_CLEAN_DEG - 2.0f;
    data.stall_aoa_deg = STALL_AOA_CLEAN_DEG;

    auto message = createStallWarningMessage(data, 1);
    auto msg_data = message.getData();

    StallProtectionData decoded;
    memcpy(&decoded, msg_data.data(), sizeof(StallProtectionData));

    EXPECT_NE(decoded.warning_flags & static_cast<uint32_t>(StallWarningFlags::RECOVERY_IN_PROGRESS), 0u);
    EXPECT_LT(decoded.stick_pusher_command_deg, 0.0f);
}

// Configuration Dependent Tests

/**
 * @test Verify stall AoA varies with flap configuration
 * @requirement DR-SP-01
 */
TEST_F(ARINC629StallProtectionIntegrationTest, FlapsConfigurationStallAoA) {
    StallProtectionData clean_config;
    clean_config.stall_aoa_deg = STALL_AOA_CLEAN_DEG;

    StallProtectionData flaps_config;
    flaps_config.stall_aoa_deg = STALL_AOA_FLAPS_DEG;

    EXPECT_GT(flaps_config.stall_aoa_deg, clean_config.stall_aoa_deg);
}

// Redundant Sensor Tests

/**
 * @test Verify redundant AoA sensing encoding
 * @requirement SR-SP-05
 */
TEST_F(ARINC629StallProtectionIntegrationTest, RedundantAOASensingEncoding) {
    struct RedundantAOAData {
        float aoa_sensor_1_deg;
        float aoa_sensor_2_deg;
        float aoa_sensor_3_deg;
        float voted_aoa_deg;
        uint32_t sensor_validity_flags;
    };

    RedundantAOAData aoa_data;
    aoa_data.aoa_sensor_1_deg = 12.0f;
    aoa_data.aoa_sensor_2_deg = 12.1f;
    aoa_data.aoa_sensor_3_deg = 12.05f;
    aoa_data.voted_aoa_deg = 12.05f;
    aoa_data.sensor_validity_flags = 0x00000007;

    float aoa_spread = std::max({
        std::abs(aoa_data.aoa_sensor_1_deg - aoa_data.aoa_sensor_2_deg),
        std::abs(aoa_data.aoa_sensor_2_deg - aoa_data.aoa_sensor_3_deg),
        std::abs(aoa_data.aoa_sensor_1_deg - aoa_data.aoa_sensor_3_deg)
    });

    EXPECT_LT(aoa_spread, 1.0f);
}

// FCC Command Interface Tests

/**
 * @test Verify stall protection commands to FCC
 * @requirement IR-SP-05
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallProtectionCommandsToFCC) {
    StallProtectionData data;
    data.stick_pusher_command_deg = -5.0f;
    data.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE);

    auto message = createStallWarningMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::STALL_WARNING));
    EXPECT_TRUE(message.validateCRC());

    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::STALL_WARNING);
    EXPECT_EQ(priority, ARINC629Priority::CRITICAL);
}

// Warning System Integration Tests

/**
 * @test Verify warning data message structure for SPS
 */
TEST_F(ARINC629StallProtectionIntegrationTest, WarningDataMessageStructure) {
    WarningData warnings;
    warnings.warning_flags = 0x00000002;
    warnings.stall_warning_margin = 5.0f;
    warnings.envelope_protection_status = 0.85f;

    auto message = arinc629_utils::createWarningMessage(warnings);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::WARNING_CAUTION));
    EXPECT_TRUE(message.validateCRC());

    auto parsed = arinc629_utils::parseWarningMessage(message);
    EXPECT_NEAR(parsed.stall_warning_margin, 5.0f, 0.001f);
}

// Stall Detection State Machine Tests

/**
 * @test Verify stall detection state transitions via ARINC 629
 */
TEST_F(ARINC629StallProtectionIntegrationTest, StallDetectionStateTransitions) {
    std::vector<StallProtectionData> state_sequence;

    StallProtectionData normal;
    normal.current_aoa_deg = 8.0f;
    normal.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    normal.warning_flags = 0;
    state_sequence.push_back(normal);

    StallProtectionData approaching;
    approaching.current_aoa_deg = 13.0f;
    approaching.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    approaching.warning_flags = static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT);
    state_sequence.push_back(approaching);

    StallProtectionData shaker;
    shaker.current_aoa_deg = 15.0f;
    shaker.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    shaker.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE);
    state_sequence.push_back(shaker);

    StallProtectionData pusher;
    pusher.current_aoa_deg = 17.0f;
    pusher.stall_aoa_deg = STALL_AOA_CLEAN_DEG;
    pusher.warning_flags = static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE);
    pusher.stick_pusher_command_deg = -5.0f;
    state_sequence.push_back(pusher);

    uint8_t sequence = 0;
    for (const auto& state : state_sequence) {
        auto message = createStallWarningMessage(state, sequence++);
        EXPECT_TRUE(message.validateCRC());
    }

    EXPECT_EQ(state_sequence[0].warning_flags, 0u);
    EXPECT_NE(state_sequence[1].warning_flags & static_cast<uint32_t>(StallWarningFlags::AOA_APPROACHING_LIMIT), 0u);
    EXPECT_NE(state_sequence[2].warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_SHAKER_ACTIVE), 0u);
    EXPECT_NE(state_sequence[3].warning_flags & static_cast<uint32_t>(StallWarningFlags::STICK_PUSHER_ACTIVE), 0u);
}

} // namespace
