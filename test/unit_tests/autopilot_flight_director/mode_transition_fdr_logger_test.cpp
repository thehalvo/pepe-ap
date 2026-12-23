/**
 * @file mode_transition_fdr_logger_test.cpp
 * @brief Unit tests for Mode Transition FDR Logger
 *
 * Tests DR-AFDM-02 compliance: Mode transitions logged with timestamps
 * for post flight analysis
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "mode_transition_fdr_logger.h"
#include "flight_data_recorder_interface.h"
#include <memory>
#include <string>
#include <map>

namespace ap {
namespace test {

/**
 * @brief Mock FDR interface for testing
 */
class MockFlightDataRecorderInterface : public FlightDataRecorderInterface {
public:
    struct EventRecord {
        std::string event_type;
        std::string description;
        uint8_t severity;
        std::map<std::string, std::string> metadata;
    };

    MockFlightDataRecorderInterface() : healthy_(true), initialized_(true) {}

    StatusCode initialize(const FDRInterfaceConfig& config) override {
        config_ = config;
        initialized_ = true;
        return StatusCode::SUCCESS;
    }

    StatusCode shutdown() override {
        initialized_ = false;
        return StatusCode::OK;
    }

    StatusCode registerParameter(const FDRParameter& parameter) override {
        registered_parameters_[parameter.parameter_id] = parameter;
        return StatusCode::SUCCESS;
    }

    StatusCode recordParameter(uint16_t parameter_id,
                              double value,
                              const TimePoint& timestamp = TimePoint()) override {
        recorded_parameter_values_[parameter_id] = value;
        parameter_record_count_++;
        return StatusCode::SUCCESS;
    }

    StatusCode recordParameters(const std::map<uint16_t, double>& values,
                               const TimePoint& timestamp = TimePoint()) override {
        for (const auto& kv : values) {
            recorded_parameter_values_[kv.first] = kv.second;
        }
        parameter_record_count_ += values.size();
        return StatusCode::SUCCESS;
    }

    StatusCode recordCertificationData(const FDRCertificationData& cert_data) override {
        certification_records_.push_back(cert_data);
        return StatusCode::SUCCESS;
    }

    StatusCode recordEvent(const std::string& event_type,
                          const std::string& description,
                          uint8_t severity,
                          const std::map<std::string, std::string>& metadata = {}) override {
        EventRecord record;
        record.event_type = event_type;
        record.description = description;
        record.severity = severity;
        record.metadata = metadata;
        event_records_.push_back(record);
        return StatusCode::SUCCESS;
    }

    StatusCode transmitFrame() override {
        frames_transmitted_++;
        return StatusCode::SUCCESS;
    }

    double getFrameFillStatus() const override {
        return 0.5;
    }

    StatusCode performBuiltInTest() override {
        return StatusCode::SUCCESS;
    }

    bool isHealthy() const override {
        return healthy_ && initialized_;
    }

    PerformanceMetrics getPerformanceMetrics() const override {
        return metrics_;
    }

    StatusCode generateComplianceReport(const std::string& filepath) const override {
        return StatusCode::SUCCESS;
    }

    // Test helpers
    void setHealthy(bool healthy) { healthy_ = healthy; }

    size_t getEventCount() const { return event_records_.size(); }

    size_t getEventCountByType(const std::string& event_type) const {
        size_t count = 0;
        for (const auto& record : event_records_) {
            if (record.event_type == event_type) {
                count++;
            }
        }
        return count;
    }

    const std::vector<EventRecord>& getEventRecords() const { return event_records_; }

    bool hasParameter(uint16_t param_id) const {
        return registered_parameters_.find(param_id) != registered_parameters_.end();
    }

    double getParameterValue(uint16_t param_id) const {
        auto it = recorded_parameter_values_.find(param_id);
        return it != recorded_parameter_values_.end() ? it->second : 0.0;
    }

    size_t getParameterRecordCount() const { return parameter_record_count_; }

    size_t getCertificationRecordCount() const { return certification_records_.size(); }

    void clearRecords() {
        event_records_.clear();
        recorded_parameter_values_.clear();
        certification_records_.clear();
        parameter_record_count_ = 0;
    }

private:
    bool healthy_;
    bool initialized_;
    FDRInterfaceConfig config_;
    PerformanceMetrics metrics_;
    std::map<uint16_t, FDRParameter> registered_parameters_;
    std::map<uint16_t, double> recorded_parameter_values_;
    std::vector<EventRecord> event_records_;
    std::vector<FDRCertificationData> certification_records_;
    size_t parameter_record_count_ = 0;
    size_t frames_transmitted_ = 0;
};

/**
 * @brief Test fixture for Mode Transition FDR Logger tests
 */
class ModeTransitionFDRLoggerTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_fdr_ = std::make_shared<MockFlightDataRecorderInterface>();
        logger_ = std::make_unique<ModeTransitionFDRLogger>(mock_fdr_);
    }

    void TearDown() override {
        if (logger_) {
            logger_->shutdown();
        }
    }

    AircraftState createTestAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 35000.0;
        state.attitude.pitch = 2.5;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 180.0;
        state.vertical_speed = 0.0;
        return state;
    }

    TransitionValidationResult createSuccessfulHandoverResult() {
        TransitionValidationResult result;
        result.valid = true;
        result.pitch_limit_ok = true;
        result.bank_limit_ok = true;
        result.pitch_rate_ok = true;
        result.bank_rate_ok = true;
        result.smoothness_ok = true;
        result.pitch_deviation = 1.5;
        result.bank_deviation = 2.0;
        result.pitch_rate = 1.0;
        result.bank_rate = 2.0;
        result.smoothness_score = 0.95;
        return result;
    }

    std::shared_ptr<MockFlightDataRecorderInterface> mock_fdr_;
    std::unique_ptr<ModeTransitionFDRLogger> logger_;
};

/**
 * @test DR-AFDM-02: Logger initializes and registers parameters
 */
TEST_F(ModeTransitionFDRLoggerTest, InitializationRegistersParameters) {
    StatusCode status = logger_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(logger_->isHealthy());

    // Verify key parameters are registered
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::MODE_TRANSITION_EVENT));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::FROM_MODE));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::TO_MODE));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::TRANSITION_DURATION_MS));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::HANDOVER_SMOOTHNESS_SCORE));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::PITCH_DEVIATION_DEG));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::ROLL_DEVIATION_DEG));
    EXPECT_TRUE(mock_fdr_->hasParameter(ModeTransitionFDRParameters::TIMING_COMPLIANT));
}

/**
 * @test DR-AFDM-02: Cannot initialize without FDR interface
 */
TEST_F(ModeTransitionFDRLoggerTest, InitializationFailsWithoutFDR) {
    auto logger_no_fdr = std::make_unique<ModeTransitionFDRLogger>(nullptr);
    StatusCode status = logger_no_fdr->initialize();
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @test DR-AFDM-02: Double initialization returns already initialized
 */
TEST_F(ModeTransitionFDRLoggerTest, DoubleInitializationReturnsAlreadyInitialized) {
    EXPECT_EQ(logger_->initialize(), StatusCode::OK);
    EXPECT_EQ(logger_->initialize(), StatusCode::ALREADY_INITIALIZED);
}

/**
 * @test DR-AFDM-02: Records transition start to FDR
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsTransitionStartToFDR) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_GE(mock_fdr_->getEventCount(), 1u);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_TRANSITION_STARTED), 1u);

    // Verify transition count incremented
    EXPECT_EQ(logger_->getTransitionCount(), 1u);
}

/**
 * @test DR-AFDM-02: Records transition completion with timing metrics
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsTransitionCompleteWithTiming) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();
    TransitionValidationResult handover = createSuccessfulHandoverResult();

    StatusCode status = logger_->recordTransitionComplete(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        500.0,  // 500ms engagement time (compliant with 1s requirement)
        800.0,  // 800ms total duration
        handover,
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_TRANSITION_COMPLETED), 1u);

    // Verify parameters were recorded
    EXPECT_GT(mock_fdr_->getParameterRecordCount(), 0u);
}

/**
 * @test PR-AFDM-01: Timing violation detected when engagement exceeds 1 second
 */
TEST_F(ModeTransitionFDRLoggerTest, DetectsTimingViolationForSlowEngagement) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();
    TransitionValidationResult handover = createSuccessfulHandoverResult();

    // Engagement time exceeds 1 second requirement
    StatusCode status = logger_->recordTransitionComplete(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        1500.0,  // 1500ms engagement time (exceeds 1s requirement)
        2000.0,
        handover,
        state);

    EXPECT_EQ(status, StatusCode::OK);

    // Check that timing_compliant parameter is 0
    double timing_compliant = mock_fdr_->getParameterValue(ModeTransitionFDRParameters::TIMING_COMPLIANT);
    EXPECT_EQ(timing_compliant, 0.0);
}

/**
 * @test PR-AFDM-02: Records handover limit exceedance
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsHandoverLimitExceedance) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    // Pitch deviation exceeds 5 degree limit
    StatusCode status = logger_->recordHandoverLimitExceedance(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        7.5,  // 7.5 degree pitch deviation (exceeds 5 deg limit)
        3.0,  // 3.0 degree roll deviation (within limit)
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::HANDOVER_LIMIT_EXCEEDED), 1u);
}

/**
 * @test DR-AFDM-02: Records transition failure
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsTransitionFailure) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordTransitionFailure(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        "ILS not tuned and identified",
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_TRANSITION_FAILED), 1u);
}

/**
 * @test DR-AFDM-02: Records transition abort
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsTransitionAbort) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordTransitionAbort(
        AutopilotMode::CLIMB,
        AutopilotMode::ALTITUDE_HOLD,
        "Altitude capture criteria not met",
        0.75,  // 75% progress
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_TRANSITION_ABORTED), 1u);
}

/**
 * @test PR-AFDM-05: Records pilot override detection
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsPilotOverride) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordPilotOverride(
        AutopilotMode::HEADING_HOLD,
        50.0,  // 50ms detection time (compliant with 100ms requirement)
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::PILOT_OVERRIDE_DETECTED), 1u);
}

/**
 * @test FR-AFDM-08: Records mode reversion
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsModeReversion) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordModeReversion(
        AutopilotMode::APPROACH,
        AutopilotMode::HEADING_HOLD,
        "Glideslope signal lost",
        state);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_REVERSION), 1u);
}

/**
 * @test SR-AFDM-03: Records mode conflict detection
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsModeConflict) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    StatusCode status = logger_->recordModeConflict(
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        "Cannot engage CLIMB while DESCENT is active");

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_CONFLICT_DETECTED), 1u);
}

/**
 * @test DR-AFDM-02: Records timing compliance data
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsTimingCompliance) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    StatusCode status = logger_->recordTimingCompliance(
        800.0,   // 800ms engagement (compliant)
        400.0,   // 400ms annunciation (compliant)
        true,    // meets 1s requirement
        true);   // meets 500ms requirement

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_GT(mock_fdr_->getParameterRecordCount(), 0u);
}

/**
 * @test DR-AFDM-02: Records complete transition record
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsCompleteTransitionRecord) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    ModeTransitionRecord record;
    record.record_id = 1;
    record.from_mode = AutopilotMode::ALTITUDE_HOLD;
    record.to_mode = AutopilotMode::HEADING_HOLD;
    record.flight_phase = FlightPhase::CRUISE;
    record.transition_successful = true;
    record.timing_compliant = true;
    record.engagement_time_ms = 750.0;
    record.transition_duration_ms = 1500.0;
    record.annunciation_time_ms = 350.0;
    record.pitch_deviation_deg = 1.5;
    record.roll_deviation_deg = 2.0;
    record.yaw_deviation_deg = 0.5;
    record.handover_smoothness_score = 0.92;

    StatusCode status = logger_->recordTransitionRecord(record);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_GT(mock_fdr_->getParameterRecordCount(), 0u);
}

/**
 * @test DR-AFDM-02: Records certification test data
 */
TEST_F(ModeTransitionFDRLoggerTest, RecordsCertificationTest) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    std::map<std::string, double> test_results;
    test_results["engagement_time_ms"] = 750.0;
    test_results["annunciation_time_ms"] = 350.0;
    test_results["max_pitch_deviation"] = 2.5;

    StatusCode status = logger_->recordCertificationTest(
        "MODE_TRANSITION_TIMING_001",
        "HIL",
        true,
        test_results);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_EQ(mock_fdr_->getCertificationRecordCount(), 1u);
}

/**
 * @test DR-AFDM-02: Generates compliance report
 */
TEST_F(ModeTransitionFDRLoggerTest, GeneratesComplianceReport) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    // Record some events
    AircraftState state = createTestAircraftState();
    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    TransitionValidationResult handover = createSuccessfulHandoverResult();
    logger_->recordTransitionComplete(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        750.0, 1200.0, handover, state);

    std::string report = logger_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-AFDM-02"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE"), std::string::npos);
    EXPECT_NE(report.find("Total Transitions"), std::string::npos);
}

/**
 * @test DR-AFDM-02: Shutdown records summary
 */
TEST_F(ModeTransitionFDRLoggerTest, ShutdownRecordsSummary) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    // Record some events
    AircraftState state = createTestAircraftState();
    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    size_t events_before_shutdown = mock_fdr_->getEventCount();

    StatusCode status = logger_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);

    // Shutdown should record summary event
    EXPECT_GT(mock_fdr_->getEventCount(), events_before_shutdown);
}

/**
 * @test DR-AFDM-02: Event rate limiting prevents flooding
 */
TEST_F(ModeTransitionFDRLoggerTest, EventRateLimitingPreventsFlooding) {
    ModeTransitionFDRLoggerConfig config;
    config.min_event_interval_ms = 100;  // 100ms minimum between similar events

    ASSERT_EQ(logger_->initialize(config), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    // First event should be recorded
    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    // Immediate second event for same transition should be rate limited
    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    // Only one event should be recorded due to rate limiting
    EXPECT_EQ(mock_fdr_->getEventCountByType(ModeTransitionEventTypes::MODE_TRANSITION_STARTED), 1u);
}

TEST_F(ModeTransitionFDRLoggerTest, ZeroIntervalKeepsRapidRepeatedModeTransitions) {
    ModeTransitionFDRLoggerConfig config;
    config.min_event_interval_ms = 0U;
    ASSERT_EQ(logger_->initialize(config), StatusCode::OK);

    const AircraftState state = createTestAircraftState();
    const TimePoint first_timestamp = std::chrono::steady_clock::now();
    const TimePoint second_timestamp = first_timestamp + std::chrono::milliseconds(1);
    ASSERT_EQ(logger_->recordTransitionStart(
                  AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD,
                  FlightPhase::CRUISE, state, first_timestamp, 1U,
                  "Pilot mode request committed"),
              StatusCode::OK);
    ASSERT_EQ(logger_->recordTransitionStart(
                  AutopilotMode::DESCENT, AutopilotMode::HEADING_HOLD,
                  FlightPhase::CRUISE, state, second_timestamp, 2U,
                  "Mode reversion"),
              StatusCode::OK);

    const auto events = mock_fdr_->getEventRecords();
    ASSERT_EQ(events.size(), 2U);
    EXPECT_EQ(events[0].metadata.at("transition_sequence"), "1");
    EXPECT_EQ(events[0].metadata.at("transition_reason"),
              "Pilot mode request committed");
    EXPECT_EQ(std::stoll(events[0].metadata.at("timestamp_us")),
              std::chrono::duration_cast<std::chrono::microseconds>(
                  first_timestamp.time_since_epoch()).count());
    EXPECT_EQ(events[1].metadata.at("transition_sequence"), "2");
    EXPECT_EQ(events[1].metadata.at("transition_reason"), "Mode reversion");
    EXPECT_EQ(std::stoll(events[1].metadata.at("timestamp_us")),
              std::chrono::duration_cast<std::chrono::microseconds>(
                  second_timestamp.time_since_epoch()).count());
}

/**
 * @test DR-AFDM-02: Statistics tracking works correctly
 */
TEST_F(ModeTransitionFDRLoggerTest, StatisticsTrackingWorks) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();
    TransitionValidationResult handover = createSuccessfulHandoverResult();

    // Record a successful transition
    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    logger_->recordTransitionComplete(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        750.0, 1200.0, handover, state);

    // Record a failed transition
    logger_->recordTransitionFailure(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        "Test failure",
        state);

    EXPECT_EQ(logger_->getTransitionCount(), 1u);  // Only recordTransitionStart increments
    EXPECT_GT(logger_->getRecordedEventCount(), 0u);
    EXPECT_EQ(logger_->getRecordingErrorCount(), 0u);
}

/**
 * @test DR-AFDM-02: Operations fail when not initialized
 */
TEST_F(ModeTransitionFDRLoggerTest, OperationsFailWhenNotInitialized) {
    // Do not initialize

    AircraftState state = createTestAircraftState();

    StatusCode status = logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

/**
 * @test DR-AFDM-02: Health status reflects FDR health
 */
TEST_F(ModeTransitionFDRLoggerTest, HealthStatusReflectsFDRHealth) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);
    EXPECT_TRUE(logger_->isHealthy());

    mock_fdr_->setHealthy(false);
    EXPECT_FALSE(logger_->isHealthy());
}

/**
 * @test DR-AFDM-02: Metadata includes all required fields
 */
TEST_F(ModeTransitionFDRLoggerTest, MetadataIncludesRequiredFields) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    logger_->recordTransitionStart(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        FlightPhase::CRUISE,
        state);

    const auto& events = mock_fdr_->getEventRecords();
    ASSERT_GE(events.size(), 1u);

    const auto& metadata = events.back().metadata;

    // Verify required transition metadata
    EXPECT_NE(metadata.find("from_mode"), metadata.end());
    EXPECT_NE(metadata.find("to_mode"), metadata.end());
    EXPECT_NE(metadata.find("flight_phase"), metadata.end());

    // Verify aircraft state metadata
    EXPECT_NE(metadata.find("airspeed_kts"), metadata.end());
    EXPECT_NE(metadata.find("altitude_ft"), metadata.end());
    EXPECT_NE(metadata.find("pitch_deg"), metadata.end());
    EXPECT_NE(metadata.find("roll_deg"), metadata.end());
}

/**
 * @test DR-AFDM-02: All autopilot modes convert to string correctly
 */
TEST_F(ModeTransitionFDRLoggerTest, AllModesConvertToString) {
    ASSERT_EQ(logger_->initialize(), StatusCode::OK);

    AircraftState state = createTestAircraftState();

    // Test several modes
    std::vector<AutopilotMode> modes = {
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        AutopilotMode::LNAV,
        AutopilotMode::VNAV,
        AutopilotMode::AUTOLAND
    };

    for (AutopilotMode mode : modes) {
        mock_fdr_->clearRecords();

        logger_->recordTransitionStart(
            AutopilotMode::NONE,
            mode,
            FlightPhase::CRUISE,
            state);

        const auto& events = mock_fdr_->getEventRecords();
        if (!events.empty()) {
            const auto& metadata = events.back().metadata;
            auto it = metadata.find("to_mode");
            if (it != metadata.end()) {
                EXPECT_NE(it->second, "UNKNOWN") << "Mode " << static_cast<int>(mode) << " should have valid string";
            }
        }
    }
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
