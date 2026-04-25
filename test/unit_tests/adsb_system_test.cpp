/*
 * ADS-B System Unit Tests
 *
 * DO-178C DAL B compliant unit tests for ADS-B surveillance system
 * covering transmission, reception, and integration functionality.
 *
 * @file adsb_system_test.cpp
 * @version 1.0
 *
 * Requirements Traceability:
 *   [VR-FCC-01] Lab and HIL tests for functional modes
 *   [VR-FCC-02] Structural coverage analysis
 *   [CR-SW-08] Test cases traceable to requirements
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <memory>
#include <vector>
#include <chrono>
#include <thread>
#include <cmath>

#include "adsb_interface.h"

using namespace autopilot::surveillance;
using namespace testing;

namespace {

constexpr double EPSILON = 1e-6;
constexpr double POSITION_TOLERANCE = 0.001;  // 0.001 degree position tolerance
constexpr double SPEED_TOLERANCE = 1.0;       // 1 knot speed tolerance
constexpr double ALTITUDE_TOLERANCE = 25.0;   // 25 feet altitude tolerance

// Test fixture for ADS-B system tests
class ADSBSystemTest : public Test {
protected:
    void SetUp() override {
        interface_ = ADSBFactory::createInterface("DO260B");
        ASSERT_NE(interface_, nullptr);

        config_.icao_address = 0xABCDEF;
        config_.default_callsign = "TEST1234";
        config_.emitter_category = ADSBEmitterCategory::LARGE_AIRCRAFT;
        config_.adsb_version = ADSBVersion::VERSION_2;
        config_.enable_tcas_integration = true;
        config_.enable_cdti_output = true;
        config_.dual_antenna = true;
    }

    void TearDown() override {
        if (interface_) {
            interface_->shutdown();
        }
    }

    ADSBOwnAircraftState createTestState() {
        ADSBOwnAircraftState state;
        state.icao_address = 0xABCDEF;
        state.callsign = "TEST1234";
        state.emitter_category = ADSBEmitterCategory::LARGE_AIRCRAFT;
        state.squawk_code = 1234;
        state.latitude_deg = 47.6062;
        state.longitude_deg = -122.3321;
        state.barometric_altitude_ft = 35000;
        state.gnss_altitude_ft = 35050;
        state.gnss_altitude_valid = true;
        state.ground_speed = 450;
        state.ground_track = 270;
        state.vertical_rate_fpm = 0;
        state.true_heading = 270;
        state.indicated_airspeed = 280;
        state.true_airspeed = 450;
        state.mach_number = 0.78;
        state.selected_altitude = 35000;
        state.selected_heading = 270;
        state.autopilot_engaged = true;
        state.nic = NavigationIntegrityCategory::NIC_8;
        state.nacp = NavigationAccuracyCategoryPosition::NACP_8;
        state.nacv = NavigationAccuracyCategoryVelocity::NACV_2;
        state.sil = SourceIntegrityLevel::SIL_3;
        state.on_ground = false;
        state.gps_primary = true;
        state.iru_valid = true;
        state.num_gps_satellites = 12;
        state.timestamp = std::chrono::steady_clock::now();
        return state;
    }

    std::unique_ptr<ADSBInterface> interface_;
    ADSBConfiguration config_;
};

// Initialization Tests

TEST_F(ADSBSystemTest, InitializationSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, InitializationInvalidICAOAddress) {
    config_.icao_address = 0;
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::INVALID_PARAMETER);
}

TEST_F(ADSBSystemTest, InitializationAlreadyInitialized) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::ALREADY_INITIALIZED);
}

TEST_F(ADSBSystemTest, ShutdownSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->shutdown();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, ShutdownNotInitialized) {
    ap::StatusCode status = interface_->shutdown();
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

// ADS-B Out Tests

TEST_F(ADSBSystemTest, StartTransmissionSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    // Update state first
    ADSBOwnAircraftState state = createTestState();
    status = interface_->updateOwnAircraftState(state);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->startTransmission();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, StartTransmissionNotInitialized) {
    ap::StatusCode status = interface_->startTransmission();
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

TEST_F(ADSBSystemTest, StopTransmissionSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    ADSBOwnAircraftState state = createTestState();
    interface_->updateOwnAircraftState(state);
    interface_->startTransmission();

    status = interface_->stopTransmission();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, UpdateOwnAircraftStateSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    ADSBOwnAircraftState state = createTestState();
    status = interface_->updateOwnAircraftState(state);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, UpdateOwnAircraftStateNotInitialized) {
    ADSBOwnAircraftState state = createTestState();
    ap::StatusCode status = interface_->updateOwnAircraftState(state);
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

// ADS-B In Tests

TEST_F(ADSBSystemTest, StartReceptionSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->startReception();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, GetTrackedTargetsEmpty) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    std::vector<ADSBTarget> targets;
    status = interface_->getTrackedTargets(targets);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(targets.empty());
}

TEST_F(ADSBSystemTest, GetTargetByICAONotFound) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    ADSBTarget target;
    status = interface_->getTargetByICAO(0x123456, target);
    EXPECT_EQ(status, ap::StatusCode::NOT_FOUND);
}

TEST_F(ADSBSystemTest, GetTargetsWithinRangeEmpty) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    std::vector<ADSBTarget> targets;
    status = interface_->getTargetsWithinRange(10.0, targets);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(targets.empty());
}

// Status Tests

TEST_F(ADSBSystemTest, GetStatusSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    ADSBStatus adsb_status;
    status = interface_->getStatus(adsb_status);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(adsb_status.system_status, ADSBSystemStatus::OPERATIONAL);
}

TEST_F(ADSBSystemTest, GetStatusNotInitialized) {
    ADSBStatus adsb_status;
    ap::StatusCode status = interface_->getStatus(adsb_status);
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

TEST_F(ADSBSystemTest, GetHealthStatusSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    ADSBHealthStatus health;
    status = interface_->getHealthStatus(health);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(health.is_healthy);
}

// Configuration Tests

TEST_F(ADSBSystemTest, SetEmergencyStatusSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->setEmergencyStatus(ADSBEmergencyStatus::GENERAL_EMERGENCY);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, SetSquawkCodeSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->setSquawkCode(07700);  // Emergency code
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, SetSquawkCodeInvalid) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->setSquawkCode(0xFFFF);  // Invalid code
    EXPECT_EQ(status, ap::StatusCode::INVALID_PARAMETER);
}

TEST_F(ADSBSystemTest, SetCallsignSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->setCallsign("UAL1234");
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, SetCallsignTooLong) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->setCallsign("TOOLONGCALLSIGN");
    EXPECT_EQ(status, ap::StatusCode::INVALID_PARAMETER);
}

TEST_F(ADSBSystemTest, NotifyTCASRASuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->notifyTCASResolutionAdvisory(true);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->notifyTCASResolutionAdvisory(false);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

// Self Test

TEST_F(ADSBSystemTest, SelfTestSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = interface_->performSelfTest();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, SelfTestNotInitialized) {
    ap::StatusCode status = interface_->performSelfTest();
    EXPECT_EQ(status, ap::StatusCode::NOT_INITIALIZED);
}

// Callback Tests

TEST_F(ADSBSystemTest, SetTargetCallbackSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    bool callback_invoked = false;
    status = interface_->setTargetCallback([&callback_invoked](const ADSBTarget& target) {
        callback_invoked = true;
    });
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBSystemTest, SetTargetLostCallbackSuccess) {
    ap::StatusCode status = interface_->initialize(config_);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    bool callback_invoked = false;
    status = interface_->setTargetLostCallback([&callback_invoked](uint32_t icao) {
        callback_invoked = true;
    });
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

// Message Codec Tests

class ADSBMessageCodecTest : public Test {
protected:
    ADSBOwnAircraftState createTestState() {
        ADSBOwnAircraftState state;
        state.icao_address = 0xABCDEF;
        state.callsign = "TEST1234";
        state.emitter_category = ADSBEmitterCategory::LARGE_AIRCRAFT;
        state.latitude_deg = 47.6062;
        state.longitude_deg = -122.3321;
        state.barometric_altitude_ft = 35000;
        state.ground_speed = 450;
        state.ground_track = 270;
        state.vertical_rate_fpm = 500;
        state.on_ground = false;
        state.nic = NavigationIntegrityCategory::NIC_8;
        state.nacp = NavigationAccuracyCategoryPosition::NACP_8;
        state.nacv = NavigationAccuracyCategoryVelocity::NACV_2;
        state.sil = SourceIntegrityLevel::SIL_3;
        return state;
    }
};

TEST_F(ADSBMessageCodecTest, EncodePositionMessageSuccess) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage message;

    ap::StatusCode status = ADSBMessageCodec::encodePositionMessage(
        state, false, message
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(message.downlink_format, 17);
    EXPECT_EQ(message.capability, 5);
    EXPECT_EQ(message.icao_address, 0xABCDEF);
    EXPECT_EQ(message.message_data.size(), 7);
}

TEST_F(ADSBMessageCodecTest, EncodePositionMessageOddFrame) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage even_message, odd_message;

    ap::StatusCode status = ADSBMessageCodec::encodePositionMessage(
        state, false, even_message
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = ADSBMessageCodec::encodePositionMessage(
        state, true, odd_message
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    // Messages should differ due to CPR encoding
    EXPECT_NE(even_message.message_data, odd_message.message_data);
}

TEST_F(ADSBMessageCodecTest, EncodeVelocityMessageSuccess) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage message;

    ap::StatusCode status = ADSBMessageCodec::encodeVelocityMessage(
        state, message
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(message.downlink_format, 17);
    EXPECT_EQ(message.icao_address, 0xABCDEF);
    EXPECT_EQ(message.type_code, 19);  // Velocity type code
}

TEST_F(ADSBMessageCodecTest, EncodeIdentificationMessageSuccess) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage message;

    ap::StatusCode status = ADSBMessageCodec::encodeIdentificationMessage(
        state, message
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(message.downlink_format, 17);
    EXPECT_EQ(message.icao_address, 0xABCDEF);
    EXPECT_GE(message.type_code, 1);
    EXPECT_LE(message.type_code, 4);
}

TEST_F(ADSBMessageCodecTest, EncodeOperationalStatusMessageSuccess) {
    ADSBOwnAircraftState state = createTestState();
    ADSBConfiguration config;
    config.adsb_version = ADSBVersion::VERSION_2;
    config.enable_tcas_integration = true;

    ExtendedSquitterMessage message;

    ap::StatusCode status = ADSBMessageCodec::encodeOperationalStatusMessage(
        state, config, message
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(message.type_code, 31);  // Operational status type code
}

TEST_F(ADSBMessageCodecTest, EncodeTargetStateMessageSuccess) {
    ADSBOwnAircraftState state = createTestState();
    state.autopilot_engaged = true;
    state.selected_altitude = 37000;
    state.selected_heading = 180;

    ExtendedSquitterMessage message;

    ap::StatusCode status = ADSBMessageCodec::encodeTargetStateMessage(
        state, message
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(message.type_code, 29);  // Target state type code
}

TEST_F(ADSBMessageCodecTest, CRC24Calculation) {
    // Test vector for CRC-24
    std::vector<uint8_t> test_data = {0x8D, 0xAB, 0xCD, 0xEF, 0x58, 0x00, 0x00};
    uint32_t crc = ADSBMessageCodec::calculateCRC24(test_data);

    // CRC should be non-zero and 24 bits
    EXPECT_GT(crc, 0u);
    EXPECT_LE(crc, 0xFFFFFFu);
}

TEST_F(ADSBMessageCodecTest, CPREncodeDecode) {
    // Test position
    double original_lat = 47.6062;
    double original_lon = -122.3321;

    uint32_t lat_cpr_even, lon_cpr_even;
    uint32_t lat_cpr_odd, lon_cpr_odd;

    // Encode even and odd frames
    ap::StatusCode status = ADSBMessageCodec::encodeCPRPosition(
        original_lat, original_lon, false, lat_cpr_even, lon_cpr_even
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    status = ADSBMessageCodec::encodeCPRPosition(
        original_lat, original_lon, true, lat_cpr_odd, lon_cpr_odd
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    // Decode position
    double decoded_lat, decoded_lon;
    status = ADSBMessageCodec::decodeCPRPosition(
        lat_cpr_even, lon_cpr_even,
        lat_cpr_odd, lon_cpr_odd,
        false,
        decoded_lat, decoded_lon
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);

    // Verify position within tolerance
    EXPECT_NEAR(decoded_lat, original_lat, POSITION_TOLERANCE);
    EXPECT_NEAR(decoded_lon, original_lon, POSITION_TOLERANCE);
}

TEST_F(ADSBMessageCodecTest, DecodePositionMessage) {
    // Create a test position message
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage even_message, odd_message;

    ADSBMessageCodec::encodePositionMessage(state, false, even_message);
    ADSBMessageCodec::encodePositionMessage(state, true, odd_message);

    // Decode with both frames
    ADSBTarget target;
    ap::StatusCode status = ADSBMessageCodec::decodePositionMessage(
        odd_message, &even_message, target
    );
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(target.icao_address, 0xABCDEF);
    EXPECT_TRUE(target.airborne);

    // Position should be close to original
    if (target.position_valid) {
        EXPECT_NEAR(target.latitude_deg, state.latitude_deg, POSITION_TOLERANCE);
        EXPECT_NEAR(target.longitude_deg, state.longitude_deg, POSITION_TOLERANCE);
    }
}

TEST_F(ADSBMessageCodecTest, DecodeVelocityMessage) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage message;

    ADSBMessageCodec::encodeVelocityMessage(state, message);

    ADSBTarget target;
    ap::StatusCode status = ADSBMessageCodec::decodeVelocityMessage(message, target);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(target.velocity_valid);
    EXPECT_NEAR(target.ground_speed, state.ground_speed, SPEED_TOLERANCE * 10);  // Velocity encoding has lower resolution
}

TEST_F(ADSBMessageCodecTest, DecodeIdentificationMessage) {
    ADSBOwnAircraftState state = createTestState();
    ExtendedSquitterMessage message;

    ADSBMessageCodec::encodeIdentificationMessage(state, message);

    ADSBTarget target;
    ap::StatusCode status = ADSBMessageCodec::decodeIdentificationMessage(message, target);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(target.identification_valid);
    EXPECT_EQ(target.callsign, "TEST1234");
}

// Target Tracker Tests

class ADSBTargetTrackerTest : public Test {
protected:
    void SetUp() override {
        config_.icao_address = 0xABCDEF;
        config_.target_timeout = std::chrono::milliseconds(60000);
        config_.stale_position_threshold = std::chrono::milliseconds(10000);
        config_.max_tracked_targets = 100;
        config_.max_reception_range_nm = 150.0;

        tracker_ = std::make_unique<ADSBTargetTracker>(config_);
    }

    ADSBConfiguration config_;
    std::unique_ptr<ADSBTargetTracker> tracker_;
};

TEST_F(ADSBTargetTrackerTest, EmptyTrackerCount) {
    EXPECT_EQ(tracker_->getTargetCount(), 0);
}

TEST_F(ADSBTargetTrackerTest, GetTrackedTargetsEmpty) {
    auto targets = tracker_->getTrackedTargets();
    EXPECT_TRUE(targets.empty());
}

TEST_F(ADSBTargetTrackerTest, GetTargetNotFound) {
    auto target = tracker_->getTarget(0x123456);
    EXPECT_FALSE(target.has_value());
}

TEST_F(ADSBTargetTrackerTest, TrackMaintenance) {
    // Track maintenance should succeed even with no targets
    ap::StatusCode status = tracker_->performTrackMaintenance();
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBTargetTrackerTest, UpdateRelativePositions) {
    ADSBOwnAircraftState own_state;
    own_state.latitude_deg = 47.0;
    own_state.longitude_deg = -122.0;
    own_state.barometric_altitude_ft = 35000;

    ap::StatusCode status = tracker_->updateRelativePositions(own_state);
    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
}

TEST_F(ADSBTargetTrackerTest, TargetCallback) {
    bool callback_invoked = false;
    tracker_->setTargetCallback([&callback_invoked](const ADSBTarget& target) {
        callback_invoked = true;
    });

    // Callback registration should succeed
    // Would need to inject a message to test actual invocation
}

TEST_F(ADSBTargetTrackerTest, TargetLostCallback) {
    bool callback_invoked = false;
    uint32_t lost_icao = 0;

    tracker_->setTargetLostCallback([&callback_invoked, &lost_icao](uint32_t icao) {
        callback_invoked = true;
        lost_icao = icao;
    });

    // Callback registration should succeed
}

// TCAS Integration Tests

class ADSBTCASIntegrationTest : public Test {
protected:
    ADSBTarget createTestTarget() {
        ADSBTarget target;
        target.icao_address = 0x123456;
        target.latitude_deg = 47.5;
        target.longitude_deg = -122.5;
        target.altitude_ft = 36000;
        target.ground_speed = 450;
        target.ground_track = 90;
        target.relative_bearing_deg = 45;
        target.range_nm = 5.0;
        target.relative_altitude_ft = 1000;
        target.position_valid = true;
        target.velocity_valid = true;
        return target;
    }
};

TEST_F(ADSBTCASIntegrationTest, CorrelateWithTCASGoodMatch) {
    ADSBTarget target = createTestTarget();
    double correlation_confidence;

    // TCAS data matches ADS-B well
    ap::StatusCode status = ADSBTCASIntegration::correlateWithTCAS(
        target,
        46.0,  // Similar bearing
        5.1,   // Similar range
        correlation_confidence
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_GT(correlation_confidence, 0.8);  // Good correlation
}

TEST_F(ADSBTCASIntegrationTest, CorrelateWithTCASPoorMatch) {
    ADSBTarget target = createTestTarget();
    double correlation_confidence;

    // TCAS data very different from ADS-B
    ap::StatusCode status = ADSBTCASIntegration::correlateWithTCAS(
        target,
        180.0,  // Opposite bearing
        20.0,   // Very different range
        correlation_confidence
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_LT(correlation_confidence, 0.2);  // Poor correlation
}

TEST_F(ADSBTCASIntegrationTest, GetFusedPosition) {
    ADSBTarget target = createTestTarget();
    ADSBTarget fused;

    ap::StatusCode status = ADSBTCASIntegration::getFusedPosition(
        target,
        46.0,   // TCAS bearing
        5.1,    // TCAS range
        1050.0, // TCAS altitude
        fused
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    // Fused position should be between ADS-B and TCAS
    EXPECT_GE(fused.relative_bearing_deg, 45.0);
    EXPECT_LE(fused.relative_bearing_deg, 46.0);
}

// CDTI Interface Tests

class ADSBCDTIInterfaceTest : public Test {
protected:
    ADSBTarget createTestTarget(double bearing, double range, double rel_alt) {
        ADSBTarget target;
        target.icao_address = 0x123456;
        target.relative_bearing_deg = bearing;
        target.range_nm = range;
        target.relative_altitude_ft = rel_alt;
        target.altitude_ft = 35000 + rel_alt;
        target.ground_speed = 450;
        target.ground_track = 90;
        target.vertical_rate = 0;
        target.position_valid = true;
        return target;
    }

    ADSBOwnAircraftState createOwnState() {
        ADSBOwnAircraftState state;
        state.latitude_deg = 47.0;
        state.longitude_deg = -122.0;
        state.barometric_altitude_ft = 35000;
        state.ground_speed = 450;
        state.ground_track = 270;
        return state;
    }
};

TEST_F(ADSBCDTIInterfaceTest, FormatForDisplaySuccess) {
    std::vector<ADSBTarget> targets;
    targets.push_back(createTestTarget(45.0, 5.0, 1000));
    targets.push_back(createTestTarget(90.0, 10.0, -500));

    std::vector<std::map<std::string, double>> display_data;
    ap::StatusCode status = ADSBCDTIInterface::formatForDisplay(
        targets, 20.0, display_data
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_EQ(display_data.size(), 2);

    // Check first target data
    EXPECT_GT(display_data[0].count("x"), 0);
    EXPECT_GT(display_data[0].count("y"), 0);
    EXPECT_GT(display_data[0].count("range_nm"), 0);
    EXPECT_GT(display_data[0].count("bearing_deg"), 0);
}

TEST_F(ADSBCDTIInterfaceTest, FormatForDisplayOutOfRange) {
    std::vector<ADSBTarget> targets;
    targets.push_back(createTestTarget(45.0, 25.0, 1000));  // Beyond 20 NM range

    std::vector<std::map<std::string, double>> display_data;
    ap::StatusCode status = ADSBCDTIInterface::formatForDisplay(
        targets, 20.0, display_data
    );

    EXPECT_EQ(status, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(display_data.empty());  // Target not in display range
}

TEST_F(ADSBCDTIInterfaceTest, CalculateThreatLevelNone) {
    ADSBTarget target = createTestTarget(45.0, 15.0, 5000);  // Far away
    ADSBOwnAircraftState own_state = createOwnState();

    uint8_t threat_level = ADSBCDTIInterface::calculateThreatLevel(target, own_state);
    EXPECT_EQ(threat_level, 0);  // Other traffic
}

TEST_F(ADSBCDTIInterfaceTest, CalculateThreatLevelProximate) {
    ADSBTarget target = createTestTarget(45.0, 5.0, 2000);  // Within 6 NM
    ADSBOwnAircraftState own_state = createOwnState();

    uint8_t threat_level = ADSBCDTIInterface::calculateThreatLevel(target, own_state);
    EXPECT_EQ(threat_level, 1);  // Proximate traffic
}

TEST_F(ADSBCDTIInterfaceTest, CalculateThreatLevelTA) {
    ADSBTarget target = createTestTarget(45.0, 5.0, 1000);  // Within 6 NM and 1200 ft
    ADSBOwnAircraftState own_state = createOwnState();

    uint8_t threat_level = ADSBCDTIInterface::calculateThreatLevel(target, own_state);
    EXPECT_EQ(threat_level, 2);  // Traffic advisory level
}

TEST_F(ADSBCDTIInterfaceTest, CalculateThreatLevelRA) {
    ADSBTarget target = createTestTarget(0.0, 0.5, 300);  // Very close, same altitude
    ADSBOwnAircraftState own_state = createOwnState();

    uint8_t threat_level = ADSBCDTIInterface::calculateThreatLevel(target, own_state);
    EXPECT_EQ(threat_level, 3);  // Resolution advisory level
}

// Factory Tests

TEST(ADSBFactoryTest, CreateStandardInterface) {
    auto interface = ADSBFactory::createInterface("STANDARD");
    EXPECT_NE(interface, nullptr);
}

TEST(ADSBFactoryTest, CreateDO260BInterface) {
    auto interface = ADSBFactory::createInterface("DO260B");
    EXPECT_NE(interface, nullptr);
}

TEST(ADSBFactoryTest, CreateUnknownInterface) {
    auto interface = ADSBFactory::createInterface("UNKNOWN");
    EXPECT_EQ(interface, nullptr);
}

// Data Structure Tests

TEST(ADSBTargetTest, DefaultConstruction) {
    ADSBTarget target;

    EXPECT_EQ(target.icao_address, 0);
    EXPECT_FALSE(target.position_valid);
    EXPECT_FALSE(target.velocity_valid);
    EXPECT_FALSE(target.identification_valid);
    EXPECT_FALSE(target.is_tracked);
    EXPECT_EQ(target.nic, NavigationIntegrityCategory::NIC_0);
}

TEST(ADSBOwnAircraftStateTest, DefaultConstruction) {
    ADSBOwnAircraftState state;

    EXPECT_EQ(state.icao_address, 0);
    EXPECT_EQ(state.emitter_category, ADSBEmitterCategory::LARGE_AIRCRAFT);
    EXPECT_EQ(state.nic, NavigationIntegrityCategory::NIC_8);
    EXPECT_EQ(state.sil, SourceIntegrityLevel::SIL_3);
    EXPECT_FALSE(state.on_ground);
}

TEST(ADSBConfigurationTest, DefaultConstruction) {
    ADSBConfiguration config;

    EXPECT_EQ(config.adsb_version, ADSBVersion::VERSION_2);
    EXPECT_TRUE(config.enable_tcas_integration);
    EXPECT_TRUE(config.enable_cdti_output);
    EXPECT_TRUE(config.dual_antenna);
}

TEST(ExtendedSquitterMessageTest, DefaultConstruction) {
    ExtendedSquitterMessage message;

    EXPECT_EQ(message.downlink_format, 17);
    EXPECT_EQ(message.capability, 5);
    EXPECT_EQ(message.icao_address, 0);
}

// Enumeration Tests

TEST(ADSBEnumsTest, MessageTypes) {
    EXPECT_EQ(static_cast<uint8_t>(ADSBMessageType::AIRBORNE_POSITION), 0);
    EXPECT_EQ(static_cast<uint8_t>(ADSBMessageType::AIRCRAFT_IDENTIFICATION), 2);
    EXPECT_EQ(static_cast<uint8_t>(ADSBMessageType::AIRBORNE_VELOCITY), 4);
}

TEST(ADSBEnumsTest, EmitterCategories) {
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmitterCategory::LIGHT_AIRCRAFT), 0xA1);
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmitterCategory::HEAVY_AIRCRAFT), 0xA5);
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmitterCategory::ROTORCRAFT), 0xA7);
}

TEST(ADSBEnumsTest, NICValues) {
    EXPECT_EQ(static_cast<uint8_t>(NavigationIntegrityCategory::NIC_0), 0);
    EXPECT_EQ(static_cast<uint8_t>(NavigationIntegrityCategory::NIC_11), 11);
}

TEST(ADSBEnumsTest, EmergencyStatus) {
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmergencyStatus::NO_EMERGENCY), 0);
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmergencyStatus::GENERAL_EMERGENCY), 1);
    EXPECT_EQ(static_cast<uint8_t>(ADSBEmergencyStatus::UNLAWFUL_INTERFERENCE), 5);
}

}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
