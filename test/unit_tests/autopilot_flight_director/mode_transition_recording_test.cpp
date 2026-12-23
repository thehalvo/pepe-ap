#include "autopilot_flight_director.h"
#include "autopilot_flight_director_test_support.h"
#include "flight_data_recorder_interface.h"
#include "mode_transition_fdr_logger.h"

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ap {
namespace test {
namespace {

class TransitionRecordingFDR final : public FlightDataRecorderInterface {
public:
    struct Event {
        std::string type;
        std::map<std::string, std::string> metadata;
    };

    StatusCode initialize(const FDRInterfaceConfig&) override {
        return StatusCode::OK;
    }

    StatusCode shutdown() override {
        return StatusCode::OK;
    }

    StatusCode registerParameter(const FDRParameter&) override {
        return StatusCode::OK;
    }

    StatusCode recordParameter(uint16_t, double, const TimePoint&) override {
        return StatusCode::OK;
    }

    StatusCode recordParameters(const std::map<uint16_t, double>&,
                                const TimePoint&) override {
        return StatusCode::OK;
    }

    StatusCode recordCertificationData(const FDRCertificationData&) override {
        return StatusCode::OK;
    }

    StatusCode recordEvent(const std::string& event_type,
                           const std::string&,
                           uint8_t,
                           const std::map<std::string, std::string>& metadata) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (fail_events_) return StatusCode::ERROR_GENERAL;
        events_.push_back({event_type, metadata});
        condition_.notify_all();
        return StatusCode::OK;
    }

    StatusCode transmitFrame() override {
        return StatusCode::OK;
    }

    double getFrameFillStatus() const override {
        return 0.0;
    }

    StatusCode performBuiltInTest() override {
        return StatusCode::OK;
    }

    bool isHealthy() const override {
        return true;
    }

    PerformanceMetrics getPerformanceMetrics() const override {
        return {};
    }

    StatusCode generateComplianceReport(const std::string&) const override {
        return StatusCode::OK;
    }

    bool waitForEventCount(std::size_t expected) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, std::chrono::seconds(2), [this, expected] {
            return events_.size() >= expected;
        });
    }

    std::vector<Event> events() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return events_;
    }

    void failEvents(bool fail) {
        std::lock_guard<std::mutex> lock(mutex_);
        fail_events_ = fail;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::vector<Event> events_;
    bool fail_events_{false};
};

class ModeTransitionRecordingTest : public ::testing::Test {
protected:
    void SetUp() override {
        aircraft_config_.max_speed = 350.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;
        recorder_ = std::make_shared<TransitionRecordingFDR>();
        director_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(director_->setFlightDataRecorder(recorder_), StatusCode::OK);
        ASSERT_EQ(director_->initialize(), StatusCode::OK);
    }

    AircraftState climbState() const {
        AircraftState state;
        state.altitude = 10000.0;
        state.airspeed = 250.0;
        state.heading = 90.0;
        state.attitude.yaw = 90.0;
        state.vertical_speed = 200.0;
        state.temperature_c = 15.0 - state.altitude * 0.00198;
        state.flight_phase = FlightPhase::CLIMB;
        state.on_ground = false;
        return state;
    }

    AircraftConfiguration aircraft_config_;
    std::shared_ptr<TransitionRecordingFDR> recorder_;
    std::unique_ptr<AutopilotFlightDirector> director_;
};

TEST_F(ModeTransitionRecordingTest, RecordsCommittedManualAndDirectOverrideChangesOnce) {
    RecordProperty("requirements", "DR-AFDM-02");
    const auto state = climbState();
    ASSERT_EQ(submitCurrentAircraftState(*director_, state), StatusCode::OK);

    const auto transition_start = std::chrono::steady_clock::now();
    ASSERT_EQ(director_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    const auto transition_end = std::chrono::steady_clock::now();
    ASSERT_EQ(director_->processPilotOverride(true), StatusCode::OK);
    ASSERT_EQ(director_->processPilotOverride(true), StatusCode::OK);
    EXPECT_EQ(director_->engageMode(AutopilotMode::CLIMB),
              StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(director_->setFlightDataRecorder(nullptr), StatusCode::OK);

    const auto events = recorder_->events();
    ASSERT_EQ(events.size(), 3U);
    EXPECT_EQ(events[2].type, "MODE_TRANSITION_LOGGER_SHUTDOWN");
    EXPECT_EQ(events[2].metadata.at("total_transitions"), "2");
    EXPECT_EQ(events[0].type, ModeTransitionEventTypes::MODE_TRANSITION_STARTED);
    EXPECT_EQ(events[0].metadata.at("from_mode"), "NONE");
    EXPECT_EQ(events[0].metadata.at("to_mode"), "CLIMB");
    EXPECT_EQ(events[0].metadata.at("transition_status"), "committed");
    EXPECT_EQ(events[0].metadata.at("transition_reason"), "Requested mode engagement");
    EXPECT_EQ(events[0].metadata.at("transition_sequence"), "1");

    const auto timestamp_us = std::stoll(events[0].metadata.at("timestamp_us"));
    const auto start_us = std::chrono::duration_cast<std::chrono::microseconds>(
        transition_start.time_since_epoch()).count();
    const auto end_us = std::chrono::duration_cast<std::chrono::microseconds>(
        transition_end.time_since_epoch()).count();
    EXPECT_GE(timestamp_us, start_us);
    EXPECT_LE(timestamp_us, end_us);

    EXPECT_EQ(events[1].metadata.at("from_mode"), "CLIMB");
    EXPECT_EQ(events[1].metadata.at("to_mode"), "NONE");
    EXPECT_EQ(events[1].metadata.at("transition_reason"), "Direct pilot override");
    EXPECT_EQ(events[1].metadata.at("transition_sequence"), "2");
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(ModeTransitionRecordingTest, RecordsAutomaticAltitudeCapture) {
    RecordProperty("requirements", "DR-AFDM-02 FR-AFDM-04");
    ASSERT_EQ(director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 35000.0),
              StatusCode::OK);
    auto state = climbState();
    state.altitude = 35010.0;
    state.vertical_speed = 50.0;
    state.temperature_c = 15.0 - state.altitude * 0.00198;
    ASSERT_EQ(submitCurrentAircraftState(*director_, state), StatusCode::OK);
    ASSERT_EQ(director_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*director_, state), StatusCode::OK);
    ASSERT_TRUE(recorder_->waitForEventCount(2U));

    const auto events = recorder_->events();
    ASSERT_EQ(events.size(), 2U);
    EXPECT_EQ(events[0].metadata.at("to_mode"), "CLIMB");
    EXPECT_EQ(events[1].metadata.at("from_mode"), "CLIMB");
    EXPECT_EQ(events[1].metadata.at("to_mode"), "ALTITUDE_HOLD");
    EXPECT_EQ(events[1].metadata.at("transition_reason"),
              "Automatic climb altitude capture");
    EXPECT_EQ(events[1].metadata.at("transition_sequence"), "2");
}

TEST_F(ModeTransitionRecordingTest, RecordsModeReversionWithItsReason) {
    RecordProperty("requirements", "DR-AFDM-02 FR-AFDM-08");
    auto state = climbState();
    state.flight_phase = FlightPhase::CRUISE;
    state.nav_valid = true;
    ASSERT_EQ(submitCurrentAircraftState(*director_, state), StatusCode::OK);
    ASSERT_EQ(director_->engageMode(AutopilotMode::LNAV), StatusCode::OK);

    const std::map<SystemFailureType, FailureSeverity> failures{
        {SystemFailureType::FMS_FAILURE, FailureSeverity::MAJOR}
    };
    ASSERT_EQ(director_->checkModeReversion(state, failures), StatusCode::OK);
    ASSERT_EQ(director_->getActiveMode(), AutopilotMode::HEADING_HOLD);
    ASSERT_TRUE(recorder_->waitForEventCount(2U));

    const auto events = recorder_->events();
    ASSERT_EQ(events.size(), 2U);
    EXPECT_EQ(events[0].metadata.at("to_mode"), "LNAV");
    EXPECT_EQ(events[1].metadata.at("from_mode"), "LNAV");
    EXPECT_EQ(events[1].metadata.at("to_mode"), "HEADING_HOLD");
    EXPECT_EQ(events[1].metadata.at("transition_reason"), "Mode reversion");
    EXPECT_EQ(events[1].metadata.at("transition_sequence"), "2");
}

TEST_F(ModeTransitionRecordingTest, RecorderFailuresDoNotBlockDisengagement) {
    RecordProperty("requirements", "DR-AFDM-02");
    recorder_->failEvents(true);
    ASSERT_EQ(submitCurrentAircraftState(*director_, climbState()), StatusCode::OK);
    ASSERT_EQ(director_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    EXPECT_EQ(director_->disengageAll(), StatusCode::OK);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::NONE);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (director_->getModeTransitionRecordingErrorCount() < 2U &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_GE(director_->getModeTransitionRecordingErrorCount(), 2U);
}

}  // namespace
}  // namespace test
}  // namespace ap
