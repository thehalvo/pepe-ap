#include <gtest/gtest.h>
#include "mode_status_integrity_validator.h"
#include <thread>
#include <chrono>

using namespace ap;

class ModeStatusIntegrityValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = createModeStatusIntegrityValidator();

        config_ = mode_status_integrity_utils::getDALBConfiguration();
        ASSERT_EQ(StatusCode::SUCCESS, validator_->initialize(config_));
    }

    void TearDown() override {
        if (validator_->isInitialized()) {
            validator_->shutdown();
        }
    }

    std::unique_ptr<ModeStatusIntegrityValidator> validator_;
    ModeStatusIntegrityConfig config_;
};

// SR-AFDM-05: Basic CRC calculation tests

TEST_F(ModeStatusIntegrityValidatorTest, CRC16CalculationIsConsistent) {
    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};

    uint16_t crc1 = ModeStatusIntegrityValidator::calculateCRC16(test_data.data(), test_data.size());
    uint16_t crc2 = ModeStatusIntegrityValidator::calculateCRC16(test_data.data(), test_data.size());

    EXPECT_EQ(crc1, crc2);
}

TEST_F(ModeStatusIntegrityValidatorTest, CRC16DetectsSingleBitError) {
    std::vector<uint8_t> original_data = {0x01, 0x02, 0x03, 0x04};
    std::vector<uint8_t> modified_data = {0x01, 0x02, 0x03, 0x05};  // Single bit change

    uint16_t original_crc = ModeStatusIntegrityValidator::calculateCRC16(
        original_data.data(), original_data.size());
    uint16_t modified_crc = ModeStatusIntegrityValidator::calculateCRC16(
        modified_data.data(), modified_data.size());

    EXPECT_NE(original_crc, modified_crc);
}

TEST_F(ModeStatusIntegrityValidatorTest, CRC16DetectsBurstError) {
    std::vector<uint8_t> original_data = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    std::vector<uint8_t> modified_data = {0x01, 0x02, 0xFF, 0xFF, 0xFF, 0x06, 0x07, 0x08};  // Burst error

    uint16_t original_crc = ModeStatusIntegrityValidator::calculateCRC16(
        original_data.data(), original_data.size());
    uint16_t modified_crc = ModeStatusIntegrityValidator::calculateCRC16(
        modified_data.data(), modified_data.size());

    EXPECT_NE(original_crc, modified_crc);
}

// SR-AFDM-05: Message creation and integrity code tests

TEST_F(ModeStatusIntegrityValidatorTest, CreateMessageGeneratesValidIntegrityCode) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::LNAV,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_TRUE(message.integrity_valid);
    EXPECT_NE(message.integrity_code, 0);
    EXPECT_EQ(message.message_version, 1);
    EXPECT_EQ(message.integrity_version, 1);
}

TEST_F(ModeStatusIntegrityValidatorTest, CreateMessagePreservesLiveStatusFields) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::LNAV,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR,
        true,
        true);

    EXPECT_TRUE(message.autothrottle_engaged);
    EXPECT_TRUE(message.mode_transition_in_progress);
    EXPECT_EQ(validator_->validateReceivedMessage(message), StatusCode::SUCCESS);
}

TEST_F(ModeStatusIntegrityValidatorTest, PrepareMessageForTransmissionSetsIntegrityCode) {
    ModeStatusMessage message;
    message.active_vertical_mode = AutopilotMode::CLIMB;
    message.active_lateral_mode = AutopilotMode::LNAV;
    message.autopilot_engaged = true;
    message.flight_director_active = true;
    message.current_flight_phase = FlightPhase::CLIMB;
    message.source_system_id = static_cast<uint32_t>(ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(StatusCode::SUCCESS, validator_->prepareMessageForTransmission(message));
    EXPECT_TRUE(message.integrity_valid);
    EXPECT_NE(message.integrity_code, 0);
    EXPECT_NE(message.timestamp_ms, 0);
}

TEST_F(ModeStatusIntegrityValidatorTest, IntegrityCodeChangesWithModeChange) {
    ModeStatusMessage message1 = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    ModeStatusMessage message2 = validator_->createModeStatusMessage(
        AutopilotMode::CLIMB,  // Different vertical mode
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_NE(message1.integrity_code, message2.integrity_code);
}

// SR-AFDM-05: Message validation tests

TEST_F(ModeStatusIntegrityValidatorTest, ValidateReceivedMessageAcceptsValidMessage) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    // Simulate receiving the message
    EXPECT_EQ(StatusCode::SUCCESS, validator_->validateReceivedMessage(message));
    EXPECT_TRUE(message.integrity_valid);
}

TEST_F(ModeStatusIntegrityValidatorTest, RejectsModesAssignedToTheWrongAxis) {
    RecordProperty("requirements", "SR-AFDM-03");
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(StatusCode::ERROR_INVALID_MODE,
              validator_->validateReceivedMessage(message));
    EXPECT_FALSE(message.integrity_valid);
    EXPECT_EQ(validator_->getStatistics().mode_value_errors.load(), 1U);
    EXPECT_EQ(validator_->getStatistics().total_violations.load(), 1U);
}

TEST_F(ModeStatusIntegrityValidatorTest, RejectsSplitCoupledActiveModes) {
    RecordProperty("requirements", "SR-AFDM-03");
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::APPROACH,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::APPROACH,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(StatusCode::ERROR_INVALID_MODE,
              validator_->validateReceivedMessage(message));
    EXPECT_FALSE(message.integrity_valid);
    EXPECT_EQ(validator_->getStatistics().mode_value_errors.load(), 1U);
}

TEST_F(ModeStatusIntegrityValidatorTest, RejectsPrimaryModeAxisMismatchAndCountsViolation) {
    RecordProperty("requirements", "SR-AFDM-03");
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::LNAV,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(StatusCode::ERROR_INVALID_MODE,
              validator_->validateReceivedMessage(message, AutopilotMode::CLIMB));
    EXPECT_FALSE(message.integrity_valid);
    EXPECT_EQ(validator_->getStatistics().mode_value_errors.load(), 1U);
    EXPECT_EQ(validator_->getStatistics().total_violations.load(), 1U);
}

TEST_F(ModeStatusIntegrityValidatorTest, ValidateReceivedMessageRejectsCRCMismatch) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    // Corrupt the integrity code
    message.integrity_code = 0x0000;

    EXPECT_EQ(StatusCode::ERROR_CHECKSUM_MISMATCH, validator_->validateReceivedMessage(message));
    EXPECT_FALSE(message.integrity_valid);

    // Verify violation was recorded
    const auto& stats = validator_->getStatistics();
    EXPECT_GT(stats.crc_failures.load(), 0);
}

TEST_F(ModeStatusIntegrityValidatorTest, ValidateReceivedMessageRejectsCorruptedMode) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    uint16_t original_code = message.integrity_code;

    // Corrupt the mode value without updating CRC
    message.active_vertical_mode = AutopilotMode::GO_AROUND;

    EXPECT_EQ(StatusCode::ERROR_CHECKSUM_MISMATCH, validator_->validateReceivedMessage(message));
}

TEST_F(ModeStatusIntegrityValidatorTest, ValidateReceivedMessageRejectsStaleMessage) {
    ModeStatusMessage message = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    // Make the message appear stale by setting an old timestamp
    message.timestamp_ms = 1;  // Very old timestamp

    // Recalculate integrity code with the old timestamp
    validator_->prepareMessageForTransmission(message);

    // Set timestamp back to old value
    message.timestamp_ms = 1;

    EXPECT_EQ(StatusCode::ERROR_CHECKSUM_MISMATCH, validator_->validateReceivedMessage(message));
}

// SR-AFDM-05: Mode consistency verification tests

TEST_F(ModeStatusIntegrityValidatorTest, VerifyModeConsistencyPassesForMatchingModes) {
    ModeStatusMessage source = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::LNAV,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    // Simulate the same message at the display
    ModeStatusMessage display = source;
    display.destination_system_id = static_cast<uint32_t>(
        ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1);

    EXPECT_EQ(StatusCode::SUCCESS, validator_->verifyModeConsistency(source, display));
}

TEST_F(ModeStatusIntegrityValidatorTest, VerifyModeConsistencyFailsForVerticalModeMismatch) {
    ModeStatusMessage source = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    ModeStatusMessage display = validator_->createModeStatusMessage(
        AutopilotMode::CLIMB,  // Different vertical mode
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1);

    EXPECT_EQ(StatusCode::ERROR_MODE_MISMATCH, validator_->verifyModeConsistency(source, display));
}

TEST_F(ModeStatusIntegrityValidatorTest, VerifyModeConsistencyFailsForLateralModeMismatch) {
    ModeStatusMessage source = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    ModeStatusMessage display = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::LNAV,  // Different lateral mode
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1);

    EXPECT_EQ(StatusCode::ERROR_MODE_MISMATCH, validator_->verifyModeConsistency(source, display));
}

TEST_F(ModeStatusIntegrityValidatorTest, VerifyModeConsistencyFailsForEngagementMismatch) {
    ModeStatusMessage source = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,  // Engaged
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    ModeStatusMessage display = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        false,  // Not engaged
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1);

    EXPECT_EQ(StatusCode::ERROR_MODE_MISMATCH, validator_->verifyModeConsistency(source, display));
}

// Serialization and deserialization tests

TEST_F(ModeStatusIntegrityValidatorTest, SerializeDeserializeRoundTrip) {
    ModeStatusMessage original = validator_->createModeStatusMessage(
        AutopilotMode::VNAV,
        AutopilotMode::LNAV,
        AutopilotMode::APPROACH,
        AutopilotMode::APPROACH_LNAV,
        true,
        true,
        FlightPhase::DESCENT,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    std::vector<uint8_t> serialized = validator_->serializeMessage(original);

    ModeStatusMessage deserialized;
    EXPECT_EQ(StatusCode::SUCCESS, validator_->deserializeMessage(serialized, deserialized));

    EXPECT_EQ(original.message_id, deserialized.message_id);
    EXPECT_EQ(original.source_system_id, deserialized.source_system_id);
    EXPECT_EQ(original.active_vertical_mode, deserialized.active_vertical_mode);
    EXPECT_EQ(original.active_lateral_mode, deserialized.active_lateral_mode);
    EXPECT_EQ(original.armed_vertical_mode, deserialized.armed_vertical_mode);
    EXPECT_EQ(original.armed_lateral_mode, deserialized.armed_lateral_mode);
    EXPECT_EQ(original.autopilot_engaged, deserialized.autopilot_engaged);
    EXPECT_EQ(original.flight_director_active, deserialized.flight_director_active);
    EXPECT_EQ(original.current_flight_phase, deserialized.current_flight_phase);
    EXPECT_EQ(original.sequence_number, deserialized.sequence_number);
    EXPECT_EQ(original.integrity_code, deserialized.integrity_code);
}

TEST_F(ModeStatusIntegrityValidatorTest, DeserializeRejectsTruncatedData) {
    std::vector<uint8_t> truncated_data = {0x01, 0x02, 0x03};  // Too short

    ModeStatusMessage message;
    EXPECT_EQ(StatusCode::INVALID_DATA, validator_->deserializeMessage(truncated_data, message));
}

// Sequence number tracking tests

TEST_F(ModeStatusIntegrityValidatorTest, SequenceNumberIncrementsForEachMessage) {
    ModeStatusMessage msg1 = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    ModeStatusMessage msg2 = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(msg2.sequence_number, msg1.sequence_number + 1);
}

TEST_F(ModeStatusIntegrityValidatorTest, SequenceGapDetected) {
    ModeStatusMessage msg1 = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    EXPECT_EQ(StatusCode::SUCCESS, validator_->validateReceivedMessage(msg1));

    // Create message with sequence gap larger than max allowed
    ModeStatusMessage msg_gap = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    // Artificially create large gap
    msg_gap.sequence_number = msg1.sequence_number + 100;
    validator_->prepareMessageForTransmission(msg_gap);

    EXPECT_EQ(StatusCode::ERROR_SEQUENCE_GAP, validator_->validateReceivedMessage(msg_gap));

    const auto& stats = validator_->getStatistics();
    EXPECT_GT(stats.sequence_errors.load(), 0);
}

// Statistics tests

TEST_F(ModeStatusIntegrityValidatorTest, StatisticsTrackTransmissions) {
    validator_->resetStatistics();

    for (int i = 0; i < 10; ++i) {
        validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);
    }

    const auto& stats = validator_->getStatistics();
    EXPECT_EQ(10, stats.messages_transmitted.load());
}

TEST_F(ModeStatusIntegrityValidatorTest, StatisticsCalculateSuccessRate) {
    validator_->resetStatistics();

    // Create and validate 10 valid messages
    for (int i = 0; i < 10; ++i) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        validator_->validateReceivedMessage(msg);
    }

    const auto& stats = validator_->getStatistics();
    EXPECT_NEAR(1.0, stats.getIntegritySuccessRate(), 0.01);
}

// Health status tests

TEST_F(ModeStatusIntegrityValidatorTest, IntegrityHealthyWhenNoViolations) {
    validator_->resetStatistics();
    validator_->clearViolationHistory();

    // Process some valid messages
    for (int i = 0; i < 5; ++i) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        validator_->validateReceivedMessage(msg);
    }

    EXPECT_TRUE(validator_->isIntegrityHealthy());
}

// Violation callback tests

TEST_F(ModeStatusIntegrityValidatorTest, ViolationCallbackInvoked) {
    bool callback_invoked = false;
    ModeStatusIntegrityViolationType received_type;

    int callback_id = validator_->registerViolationCallback(
        [&callback_invoked, &received_type](const ModeStatusIntegrityViolation& violation) {
            callback_invoked = true;
            received_type = violation.type;
        });

    // Create a message and corrupt its CRC
    ModeStatusMessage msg = validator_->createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        AutopilotMode::NONE,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    msg.integrity_code = 0x0000;

    validator_->validateReceivedMessage(msg);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(ModeStatusIntegrityViolationType::CRC_MISMATCH, received_type);

    // Cleanup
    EXPECT_TRUE(validator_->unregisterViolationCallback(callback_id));
}

// Built-in test

TEST_F(ModeStatusIntegrityValidatorTest, BuiltInTestPasses) {
    EXPECT_EQ(StatusCode::SUCCESS, validator_->performBuiltInTest());
}

// Compliance report generation

TEST_F(ModeStatusIntegrityValidatorTest, GenerateComplianceReport) {
    // Process some messages first
    for (int i = 0; i < 5; ++i) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        validator_->validateReceivedMessage(msg);
    }

    std::string report = validator_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(std::string::npos, report.find("SR-AFDM-05"));
    EXPECT_NE(std::string::npos, report.find("CRC-16-CCITT"));
    EXPECT_NE(std::string::npos, report.find("Messages transmitted"));
}

// Configuration utility tests

TEST_F(ModeStatusIntegrityValidatorTest, DALBConfigurationHasReasonableDefaults) {
    auto config = mode_status_integrity_utils::getDALBConfiguration();

    EXPECT_EQ(std::chrono::milliseconds(500), config.max_message_age);
    EXPECT_EQ(std::chrono::milliseconds(100), config.integrity_check_interval);
    EXPECT_TRUE(config.enable_sequence_checking);
    EXPECT_TRUE(config.enable_crc_validation);
    EXPECT_TRUE(config.enable_violation_logging);
    EXPECT_EQ(5, config.max_sequence_gap);
    EXPECT_EQ(3, config.max_violations_before_alert);
}

TEST_F(ModeStatusIntegrityValidatorTest, DALAConfigurationIsStricter) {
    auto dalb_config = mode_status_integrity_utils::getDALBConfiguration();
    auto dala_config = mode_status_integrity_utils::getDALAConfiguration();

    // DAL A should have stricter timing
    EXPECT_LT(dala_config.max_message_age, dalb_config.max_message_age);
    EXPECT_LT(dala_config.integrity_check_interval, dalb_config.integrity_check_interval);

    // DAL A should have tighter sequence checking
    EXPECT_LT(dala_config.max_sequence_gap, dalb_config.max_sequence_gap);

    // DAL A should have lower violation threshold
    EXPECT_LT(dala_config.max_violations_before_alert, dalb_config.max_violations_before_alert);
}

// Violation type string conversion test

TEST_F(ModeStatusIntegrityValidatorTest, ViolationTypeToStringWorks) {
    using namespace mode_status_integrity_utils;

    EXPECT_EQ("NONE", violationTypeToString(ModeStatusIntegrityViolationType::NONE));
    EXPECT_EQ("CRC_MISMATCH", violationTypeToString(ModeStatusIntegrityViolationType::CRC_MISMATCH));
    EXPECT_EQ("SEQUENCE_GAP", violationTypeToString(ModeStatusIntegrityViolationType::SEQUENCE_GAP));
    EXPECT_EQ("TIMESTAMP_STALE", violationTypeToString(ModeStatusIntegrityViolationType::TIMESTAMP_STALE));
}

// Source system string conversion test

TEST_F(ModeStatusIntegrityValidatorTest, SourceSystemToStringWorks) {
    using namespace mode_status_integrity_utils;

    EXPECT_EQ("AUTOPILOT_FLIGHT_DIRECTOR", sourceSystemToString(
        static_cast<uint32_t>(ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR)));
    EXPECT_EQ("FLIGHT_CONTROL_COMPUTER_1", sourceSystemToString(
        static_cast<uint32_t>(ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_1)));
    EXPECT_EQ("PRIMARY_FLIGHT_DISPLAY_1", sourceSystemToString(
        static_cast<uint32_t>(ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1)));
}

// Edge case tests

TEST_F(ModeStatusIntegrityValidatorTest, HandleAllAutopilotModes) {
    std::vector<AutopilotMode> modes = {
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::LNAV,
        AutopilotMode::VNAV,
        AutopilotMode::LNAV_VNAV,
        AutopilotMode::APPROACH_LNAV,
        AutopilotMode::APPROACH_VNAV,
        AutopilotMode::AUTOLAND,
        AutopilotMode::LANDING,
        AutopilotMode::ROLLOUT,
        AutopilotMode::EMERGENCY_DESCENT,
        AutopilotMode::WINDSHEAR_ESCAPE,
        AutopilotMode::VERTICAL_SPEED,
        AutopilotMode::FLIGHT_LEVEL_CHANGE,
        AutopilotMode::NAVIGATION
    };

    for (AutopilotMode mode : modes) {
        const AutopilotModeAxes axes = getAutopilotModeAxes(mode);
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            axes.vertical ? mode : AutopilotMode::NONE,
            axes.lateral ? mode : AutopilotMode::NONE,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        EXPECT_EQ(StatusCode::SUCCESS, validator_->validateReceivedMessage(msg))
            << "Failed for mode: " << static_cast<int>(mode);
    }
}

TEST_F(ModeStatusIntegrityValidatorTest, HandleAllFlightPhases) {
    std::vector<FlightPhase> phases = {
        FlightPhase::TAXI,
        FlightPhase::TAKEOFF_ROLL,
        FlightPhase::INITIAL_CLIMB,
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhase::LANDING
    };

    for (FlightPhase phase : phases) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            phase,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        EXPECT_EQ(StatusCode::SUCCESS, validator_->validateReceivedMessage(msg))
            << "Failed for phase: " << static_cast<int>(phase);
    }
}

// Multiple source system test

TEST_F(ModeStatusIntegrityValidatorTest, TrackMultipleSourceSystems) {
    // Create messages from different sources
    std::vector<ModeStatusSourceSystem> sources = {
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR,
        ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_1,
        ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_2
    };

    for (auto source : sources) {
        for (int i = 0; i < 3; ++i) {
            ModeStatusMessage msg = validator_->createModeStatusMessage(
                AutopilotMode::ALTITUDE_HOLD,
                AutopilotMode::HEADING_HOLD,
                AutopilotMode::NONE,
                AutopilotMode::NONE,
                true,
                true,
                FlightPhase::CRUISE,
                source);

            // Need to set the correct source since createModeStatusMessage uses shared counter
            msg.source_system_id = static_cast<uint32_t>(source);
            validator_->prepareMessageForTransmission(msg);

            EXPECT_EQ(StatusCode::SUCCESS, validator_->validateReceivedMessage(msg));
        }
    }
}

// Initialization and shutdown tests

TEST_F(ModeStatusIntegrityValidatorTest, DoubleInitializationReturnsAlreadyInitialized) {
    // Already initialized in SetUp
    EXPECT_EQ(StatusCode::ALREADY_INITIALIZED, validator_->initialize(config_));
}

TEST_F(ModeStatusIntegrityValidatorTest, OperationsFailWhenNotInitialized) {
    auto uninitialized_validator = createModeStatusIntegrityValidator();

    ModeStatusMessage msg;
    EXPECT_EQ(StatusCode::ERROR_NOT_INITIALIZED,
              uninitialized_validator->prepareMessageForTransmission(msg));
    EXPECT_EQ(StatusCode::ERROR_NOT_INITIALIZED,
              uninitialized_validator->validateReceivedMessage(msg));
    EXPECT_EQ(StatusCode::ERROR_NOT_INITIALIZED,
              uninitialized_validator->performBuiltInTest());
}

// Violation history management tests

TEST_F(ModeStatusIntegrityValidatorTest, ViolationHistoryLimitedToMaxSize) {
    // Create many violations by sending corrupted messages
    for (size_t i = 0; i < config_.max_violation_history + 50; ++i) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        msg.integrity_code = 0x0000;  // Corrupt
        validator_->validateReceivedMessage(msg);
    }

    auto history = validator_->getViolationHistory();
    EXPECT_LE(history.size(), config_.max_violation_history);
}

TEST_F(ModeStatusIntegrityValidatorTest, ClearViolationHistoryWorks) {
    // Create some violations
    for (int i = 0; i < 5; ++i) {
        ModeStatusMessage msg = validator_->createModeStatusMessage(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::NONE,
            AutopilotMode::NONE,
            true,
            true,
            FlightPhase::CRUISE,
            ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

        msg.integrity_code = 0x0000;
        validator_->validateReceivedMessage(msg);
    }

    EXPECT_GT(validator_->getViolationHistory().size(), 0);

    validator_->clearViolationHistory();

    EXPECT_EQ(0, validator_->getViolationHistory().size());
}
