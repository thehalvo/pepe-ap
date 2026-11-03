#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fep_flight_data_logger.h"
#include "flight_data_recorder_interface.h"
#include "fep_performance_metrics.h"
#include <memory>
#include <map>
#include <string>

namespace ap {
namespace test {

using ParameterValueMap = std::map<uint16_t, double>;
using MetadataMap = std::map<std::string, std::string>;

/**
 * @brief Mock Flight Data Recorder interface for testing
 */
class MockFlightDataRecorderInterface : public FlightDataRecorderInterface {
public:
    MOCK_METHOD(StatusCode, initialize, (const FDRInterfaceConfig& config), (override));
    MOCK_METHOD(StatusCode, shutdown, (), (override));
    MOCK_METHOD(StatusCode, registerParameter, (const FDRParameter& parameter), (override));
    MOCK_METHOD(StatusCode, recordParameter, (uint16_t parameter_id, double value, const TimePoint& timestamp), (override));
    MOCK_METHOD(StatusCode, recordParameters, (const ParameterValueMap& values, const TimePoint& timestamp), (override));
    MOCK_METHOD(StatusCode, recordCertificationData, (const FDRCertificationData& cert_data), (override));
    MOCK_METHOD(StatusCode, recordEvent, (const std::string& event_type, const std::string& description, uint8_t severity, const MetadataMap& metadata), (override));
    MOCK_METHOD(StatusCode, transmitFrame, (), (override));
    MOCK_METHOD(double, getFrameFillStatus, (), (const, override));
    MOCK_METHOD(StatusCode, performBuiltInTest, (), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(PerformanceMetrics, getPerformanceMetrics, (), (const, override));
    MOCK_METHOD(StatusCode, generateComplianceReport, (const std::string& filepath), (const, override));
};

class FEPFlightDataLoggerTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_fdr_ = std::make_shared<MockFlightDataRecorderInterface>();

        // Set up default mock behavior
        ON_CALL(*mock_fdr_, isHealthy())
            .WillByDefault(::testing::Return(true));
        ON_CALL(*mock_fdr_, registerParameter(::testing::_))
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_fdr_, recordParameter(::testing::_, ::testing::_, ::testing::_))
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_fdr_, recordParameters(::testing::_, ::testing::_))
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));
        ON_CALL(*mock_fdr_, recordCertificationData(::testing::_))
            .WillByDefault(::testing::Return(StatusCode::SUCCESS));

        logger_ = createFEPFlightDataLogger(mock_fdr_);
    }

    void TearDown() override {
        logger_.reset();
    }

    AircraftState createTestAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = 5.0;
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 180.0;
        state.vertical_speed = 500.0;
        state.load_factor_g = 1.0;
        state.mach_number = 0.45;
        state.flight_phase = FlightPhase::CRUISE;
        state.flaps_extended = false;
        state.gear_extended = false;
        return state;
    }

    ControlCommands createTestControlCommands() {
        ControlCommands commands;
        commands.elevator = 0.0;
        commands.aileron = 0.0;
        commands.rudder = 0.0;
        commands.throttle = 0.5;
        return commands;
    }

    std::shared_ptr<MockFlightDataRecorderInterface> mock_fdr_;
    std::unique_ptr<FEPFlightDataLogger> logger_;
};

/**
 * @test Verify logger initialization
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, InitializationSucceeds) {
    FEPFlightDataLoggerConfig config;
    StatusCode status = logger_->initialize(config);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(logger_->isHealthy());
    EXPECT_EQ(logger_->getRecordedEventCount(), 0);
    EXPECT_EQ(logger_->getRecordingErrorCount(), 0);
}

/**
 * @test Verify initialization fails with null FDR interface
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, InitializationFailsWithNullFDR) {
    auto null_logger = createFEPFlightDataLogger(nullptr);

    FEPFlightDataLoggerConfig config;
    StatusCode status = null_logger->initialize(config);

    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
    EXPECT_FALSE(null_logger->isHealthy());
}

/**
 * @test Verify FEP parameters are registered with FDR
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, ParametersRegisteredWithFDR) {
    // Expect multiple parameter registrations
    EXPECT_CALL(*mock_fdr_, registerParameter(::testing::_))
        .Times(::testing::AtLeast(10));

    FEPFlightDataLoggerConfig config;
    StatusCode status = logger_->initialize(config);

    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify protection activation is recorded to FDR
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsProtectionActivation) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    // Expect recordEvent to be called for activation
    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state,
        commands,
        LimitType::MAX_AOA,
        15.0,
        16.0);

    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_EQ(logger_->getRecordedEventCount(), 1);
}

TEST_F(FEPFlightDataLoggerTest, StandardFEPRecordsEachAppliedActivationOnce) {
    AircraftConfiguration aircraft_config;
    StandardFEP fep(aircraft_config);
    fep.setLimit(LimitType::MAX_LOAD_FACTOR, 2.5, 3.0);
    fep.setLimit(LimitType::MIN_LOAD_FACTOR, -0.5, -1.0);

    EXPECT_CALL(*mock_fdr_, registerParameter(::testing::_))
        .Times(::testing::AtLeast(10));
    ASSERT_EQ(fep.setFlightDataRecorder(mock_fdr_), StatusCode::SUCCESS);
    ASSERT_EQ(fep.initialize(), StatusCode::SUCCESS);

    MetadataMap activation_metadata;
    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(2)
        .WillRepeatedly([&activation_metadata](
            const std::string&,
            const std::string&,
            uint8_t,
            const MetadataMap& metadata) {
            activation_metadata = metadata;
            return StatusCode::SUCCESS;
        });
    EXPECT_CALL(*mock_fdr_, recordEvent(
        "FEP_LOGGER_SHUTDOWN",
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    AircraftState state = createTestAircraftState();
    state.airspeed = 75.0;
    ASSERT_EQ(fep.update(state), StatusCode::SUCCESS);

    ControlCommands commands = createTestControlCommands();
    commands.elevator = -0.3;
    const ControlCommands protected_commands = fep.protectCommands(commands);
    EXPECT_GT(protected_commands.elevator, commands.elevator);

    fep.protectCommands(commands);

    const auto timestamp_it = activation_metadata.find("event_timestamp_unix_ms");
    EXPECT_NE(timestamp_it, activation_metadata.end());
    EXPECT_NE(activation_metadata.find("airspeed_kts"), activation_metadata.end());
    EXPECT_NE(activation_metadata.find("limit_type"), activation_metadata.end());
    EXPECT_EQ(activation_metadata.at("limit_type"), "MIN_SPEED");

    state.airspeed = 250.0;
    ASSERT_EQ(fep.update(state), StatusCode::SUCCESS);
    fep.protectCommands(commands);

    state.airspeed = 75.0;
    ASSERT_EQ(fep.update(state), StatusCode::SUCCESS);
    fep.protectCommands(commands);
}

/**
 * @test Verify aircraft state is included in activation record
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, IncludesAircraftStateInActivation) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    state.airspeed = 275.5;
    state.altitude = 15000.0;

    ControlCommands commands = createTestControlCommands();

    // Capture the metadata to verify aircraft state inclusion
    std::map<std::string, std::string> captured_metadata;
    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .WillOnce([&captured_metadata](const std::string&, const std::string&,
                                       uint8_t, const std::map<std::string, std::string>& metadata) {
            captured_metadata = metadata;
            return StatusCode::SUCCESS;
        });

    logger_->recordProtectionActivation(
        FEPEngagementType::AIRSPEED_PROTECTION,
        state,
        commands,
        LimitType::MAX_SPEED,
        280.0,
        275.5);

    // Verify aircraft state parameters are in metadata
    EXPECT_NE(captured_metadata.find("airspeed_kts"), captured_metadata.end());
    EXPECT_NE(captured_metadata.find("altitude_ft"), captured_metadata.end());
    EXPECT_NE(captured_metadata.find("angle_of_attack_deg"), captured_metadata.end());
}

/**
 * @test Verify control override is recorded
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsControlOverride) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands original = createTestControlCommands();
    ControlCommands protected_cmd = original;
    protected_cmd.elevator = -5.0;  // Override applied

    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::OVERRIDE_APPLIED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordControlOverride(original, protected_cmd, state);

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify override is not recorded if no change
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, DoesNotRecordZeroOverride) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    // Same commands means no override
    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::OVERRIDE_APPLIED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(0);

    StatusCode status = logger_->recordControlOverride(commands, commands, state);

    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify protection deactivation is recorded
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsProtectionDeactivation) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();

    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_DEACTIVATED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordProtectionDeactivation(
        FEPEngagementType::AOA_PROTECTION,
        state,
        true,
        150);  // 150ms recovery time

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify limit violation is recorded
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsLimitViolation) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();

    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::LIMIT_VIOLATION_DETECTED,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordLimitViolation(
        LimitType::MAX_BANK_ANGLE,
        35.0,  // Limit
        38.0,  // Violation value
        state);

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify timing compliance is recorded
 * @requirement PR-FEP-01
 */
TEST_F(FEPFlightDataLoggerTest, RecordsTimingCompliance) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Expect timing event to be recorded
    EXPECT_CALL(*mock_fdr_, recordEvent(
        ::testing::_,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordTimingCompliance(
        15.0,   // Detection time ms
        30.0,   // Intervention time ms
        45.0,   // Total response time ms
        true);  // Meets 200ms requirement

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify timing violation is flagged
 * @requirement PR-FEP-01
 */
TEST_F(FEPFlightDataLoggerTest, FlagsTimingViolation) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Expect timing violation event
    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::TIMING_VIOLATION,
        ::testing::_,
        ::testing::Ge(5),  // High severity for violation
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordTimingCompliance(
        50.0,    // Detection time ms
        180.0,   // Intervention time ms
        230.0,   // Total response time ms exceeds 200ms
        false);  // Does not meet requirement

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify complete engagement event is recorded
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsCompleteEngagementEvent) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    FEPEngagementEvent event;
    event.event_id = 1;
    event.engagement_type = FEPEngagementType::PITCH_ANGLE_PROTECTION;
    event.phase = EngagementPhase::RECOVERY;
    event.timestamp = std::chrono::steady_clock::now();
    event.aircraft_state_at_engagement = createTestAircraftState();
    event.original_commands = createTestControlCommands();
    event.protected_commands = event.original_commands;
    event.protected_commands.elevator = -3.0;
    event.engagement_successful = true;
    event.engagement_description = "Test engagement";
    event.timing_metrics.meets_200ms_requirement = true;
    event.timing_metrics.total_engagement_time_ms = 150;
    event.accuracy_metrics.meets_accuracy_requirements = true;
    event.violation_metrics.limit_type = LimitType::MAX_PITCH_UP;

    EXPECT_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    EXPECT_CALL(*mock_fdr_, recordCertificationData(::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordEngagementEvent(event);

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify certification test data is recorded
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RecordsCertificationTest) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    std::map<std::string, double> results;
    results["response_time_ms"] = 45.0;
    results["accuracy_error"] = 0.3;

    EXPECT_CALL(*mock_fdr_, recordCertificationData(::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordCertificationTest(
        "FEP_TEST_001",
        "HIL",
        true,
        results);

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify degraded mode entry is recorded
 * @requirement SR-FEP-06
 */
TEST_F(FEPFlightDataLoggerTest, RecordsDegradedModeEntry) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    std::vector<std::string> failed_sensors = {"AOA_SENSOR_1", "AIRSPEED_SENSOR_2"};

    EXPECT_CALL(*mock_fdr_, recordEvent(
        FEPEventTypes::DEGRADED_MODE_ENTRY,
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->recordDegradedModeEntry(
        "Multiple sensor failures detected",
        failed_sensors);

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify event rate limiting works
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RateLimitsEvents) {
    FEPFlightDataLoggerConfig config;
    config.min_event_interval_ms = 100;  // 100ms minimum between same events
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    // First call should record
    EXPECT_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.0);

    // Immediate second call with same type should be rate limited
    // (no additional recordEvent call expected)
    logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.5);

    EXPECT_EQ(logger_->getRecordedEventCount(), 1);
}

/**
 * @test Verify error handling when FDR is unhealthy
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, HandlesUnhealthyFDR) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Make FDR unhealthy
    ON_CALL(*mock_fdr_, isHealthy())
        .WillByDefault(::testing::Return(false));

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    // Should not attempt to record when FDR is unhealthy
    EXPECT_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
        .Times(0);

    // isHealthy check returns false, so no recording
    EXPECT_FALSE(logger_->isHealthy());
}

/**
 * @test Verify compliance report generation
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, GeneratesComplianceReport) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Record some events
    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.0);

    std::string report = logger_->generateComplianceReport();

    // Verify report contains key information
    EXPECT_NE(report.find("DR-FEP-03"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE"), std::string::npos);
    EXPECT_NE(report.find("Activation"), std::string::npos);
}

/**
 * @test Verify logger tracks error count
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, TracksRecordingErrors) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Make recordEvent fail
    ON_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
        .WillByDefault(::testing::Return(StatusCode::ERROR_GENERAL));

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.0);

    EXPECT_GT(logger_->getRecordingErrorCount(), 0);
}

/**
 * @test Verify shutdown records session summary
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, ShutdownRecordsSessionSummary) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    // Record some events first
    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();
    logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.0);

    // Expect shutdown event with session summary
    EXPECT_CALL(*mock_fdr_, recordEvent(
        "FEP_LOGGER_SHUTDOWN",
        ::testing::_,
        ::testing::_,
        ::testing::_))
        .Times(1)
        .WillOnce(::testing::Return(StatusCode::SUCCESS));

    StatusCode status = logger_->shutdown();

    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify all protection types can be logged
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, LogsAllProtectionTypes) {
    FEPFlightDataLoggerConfig config;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    std::vector<FEPEngagementType> types = {
        FEPEngagementType::AIRSPEED_PROTECTION,
        FEPEngagementType::AOA_PROTECTION,
        FEPEngagementType::BANK_ANGLE_PROTECTION,
        FEPEngagementType::PITCH_ANGLE_PROTECTION,
        FEPEngagementType::LOAD_FACTOR_PROTECTION,
        FEPEngagementType::OVERSPEED_PREVENTION,
        FEPEngagementType::STALL_PREVENTION
    };

    for (const auto& type : types) {
        EXPECT_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
            .WillOnce(::testing::Return(StatusCode::SUCCESS));

        StatusCode status = logger_->recordProtectionActivation(
            type, state, commands, LimitType::MAX_AOA, 15.0, 16.0);

        EXPECT_EQ(status, StatusCode::SUCCESS);

        // Wait to avoid rate limiting
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
}

/**
 * @test Verify disabled logging is respected
 * @requirement DR-FEP-03
 */
TEST_F(FEPFlightDataLoggerTest, RespectsDisabledLogging) {
    FEPFlightDataLoggerConfig config;
    config.enable_activation_logging = false;
    config.enable_parameter_logging = false;
    config.enable_aircraft_state_logging = false;
    config.enable_timing_logging = false;
    logger_->initialize(config);

    AircraftState state = createTestAircraftState();
    ControlCommands commands = createTestControlCommands();

    // Should not record when logging is disabled
    EXPECT_CALL(*mock_fdr_, recordEvent(::testing::_, ::testing::_, ::testing::_, ::testing::_))
        .Times(0);

    StatusCode status = logger_->recordProtectionActivation(
        FEPEngagementType::AOA_PROTECTION,
        state, commands, LimitType::MAX_AOA, 15.0, 16.0);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(logger_->getRecordedEventCount(), 0);
}

} // namespace test
} // namespace ap
