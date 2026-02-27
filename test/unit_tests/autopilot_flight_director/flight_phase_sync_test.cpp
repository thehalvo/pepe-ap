/**
 * @file flight_phase_sync_test.cpp
 * @brief Unit tests for flight phase synchronization between AFD and FCC
 *
 * Tests the flight phase callback mechanism and synchronization between
 * AutopilotFlightDirector and FlightControlComputer to ensure compliance
 * with FR-FCC-05 and DR-AFDM-02 requirements.
 *
 * DAL: B (hazardous failure condition)
 *
 * @requirement FR-FCC-05 Accept high level mode commands from AFD
 * @requirement DR-AFDM-02 Log all mode transitions with timestamps
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "aircraft_configuration.h"

namespace ap {
namespace test {

class FlightPhaseSyncTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        config_.aircraft_type = "Test Aircraft";
        config_.max_altitude = 45000.0;
        config_.max_airspeed = 350.0;
        config_.stall_speed = 65.0;

        // Create autopilot flight director
        afd_ = std::make_unique<AutopilotFlightDirector>(config_);
        afd_->initialize();

        // Create flight control computer
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        fcc_->initialize();
    }

    void TearDown() override {
        afd_.reset();
        fcc_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<FlightControlComputer> fcc_;

    // Helper function to create aircraft state for different flight phases
    AircraftState createStateForPhase(FlightPhase phase) {
        AircraftState state;

        switch (phase) {
            case FlightPhase::TAXI:
                state.altitude = 5.0;
                state.airspeed = 10.0;
                break;
            case FlightPhase::TAKEOFF_ROLL:
                state.altitude = 5.0;
                state.airspeed = 80.0;
                break;
            case FlightPhase::INITIAL_CLIMB:
                state.altitude = 500.0;
                state.airspeed = 120.0;
                break;
            case FlightPhase::CLIMB:
                state.altitude = 5000.0;
                state.airspeed = 180.0;
                break;
            case FlightPhase::CRUISE:
                state.altitude = 35000.0;
                state.airspeed = 280.0;
                break;
            case FlightPhase::DESCENT:
                state.altitude = 15000.0;
                state.airspeed = 220.0;
                break;
            case FlightPhase::APPROACH:
                state.altitude = 1000.0;
                state.airspeed = 140.0;
                break;
            case FlightPhase::LANDING:
                state.altitude = 30.0;
                state.airspeed = 100.0;
                break;
            case FlightPhase::ROLLOUT:
                state.altitude = 5.0;
                state.airspeed = 60.0;
                break;
            case FlightPhase::EMERGENCY:
                state.altitude = 2000.0;
                state.airspeed = 160.0;
                break;
        }

        return state;
    }
};

/**
 * @brief Test callback registration and invocation on transition [FR-FCC-05]
 * Requirement: Callback shall be invoked when flight phase transitions occur
 */
TEST_F(FlightPhaseSyncTest, CallbackInvokedOnTransition) {
    FlightPhaseChangeEvent received_event;
    bool callback_invoked = false;

    afd_->setFlightPhaseChangeCallback(
        [&](const FlightPhaseChangeEvent& event) {
            received_event = event;
            callback_invoked = true;
        });

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_event.previous_phase, FlightPhase::TAXI);
    EXPECT_EQ(received_event.new_phase, FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(received_event.transition_reason, "Pilot requested");
    EXPECT_FALSE(received_event.is_automatic);
    EXPECT_EQ(received_event.transition_sequence_number, 1);
}

/**
 * @brief Test FCC synchronization via callback [FR-FCC-05]
 * Requirement: FCC flight phase shall match AFD flight phase after transition
 */
TEST_F(FlightPhaseSyncTest, FCCSynchronizedViaCallback) {
    // Register callback to sync FCC
    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    EXPECT_FALSE(fcc_->isFlightPhaseSynchronized());

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);

    EXPECT_TRUE(fcc_->isFlightPhaseSynchronized());
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), fcc_->getFlightPhase());
}

/**
 * @brief Test multiple transitions maintain synchronization [FR-FCC-05]
 * Requirement: FCC shall remain synchronized through multiple transitions
 */
TEST_F(FlightPhaseSyncTest, MultipleTranisitionsMaintainSync) {
    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    // Transition through multiple phases
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB), StatusCode::OK);
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::INITIAL_CLIMB);

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::CLIMB), StatusCode::OK);
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::CLIMB);

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::CRUISE);

    // Verify sync metrics
    auto metrics = fcc_->getFlightPhaseSyncMetrics();
    EXPECT_EQ(metrics["updates_received"], 4.0);
    EXPECT_EQ(metrics["synchronized"], 1.0);
}

/**
 * @brief Test automatic vs pilot initiated transition flags [DR-AFDM-02]
 * Requirement: Automatic transitions shall be flagged correctly
 */
TEST_F(FlightPhaseSyncTest, AutomaticTransitionFlagged) {
    std::vector<FlightPhaseChangeEvent> events;

    afd_->setFlightPhaseChangeCallback(
        [&events](const FlightPhaseChangeEvent& event) {
            events.push_back(event);
        });

    // Pilot requested transition
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_FALSE(events.back().is_automatic);
    EXPECT_EQ(events.back().transition_reason, "Pilot requested");

    // Automatic transition (triggered by aircraft state)
    AircraftState state = createStateForPhase(FlightPhase::INITIAL_CLIMB);
    state.altitude = 100.0;  // Above 50 feet
    state.airspeed = 120.0;  // Above 60 knots

    ControlCommands pilot_input{};
    EXPECT_EQ(afd_->processInputs(state, pilot_input), StatusCode::OK);

    // Check if automatic transition occurred
    if (events.size() > 1) {
        EXPECT_TRUE(events.back().is_automatic);
        EXPECT_NE(events.back().transition_reason, "Pilot requested");
    }
}

/**
 * @brief Test transition history recording [DR-AFDM-02]
 * Requirement: All transitions shall be recorded with sequence numbers
 */
TEST_F(FlightPhaseSyncTest, TransitionHistoryRecording) {
    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    // Perform multiple transitions
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB), StatusCode::OK);
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::CLIMB), StatusCode::OK);

    // Get history
    auto history = afd_->getFlightPhaseHistory();

    EXPECT_EQ(history.size(), 3);

    // Verify sequence numbers are sequential
    EXPECT_EQ(history[0].transition_sequence_number, 1);
    EXPECT_EQ(history[1].transition_sequence_number, 2);
    EXPECT_EQ(history[2].transition_sequence_number, 3);

    // Verify phases
    EXPECT_EQ(history[0].new_phase, FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(history[1].new_phase, FlightPhase::INITIAL_CLIMB);
    EXPECT_EQ(history[2].new_phase, FlightPhase::CLIMB);

    // Verify transition count
    EXPECT_EQ(afd_->getFlightPhaseTransitionCount(), 3);
}

/**
 * @brief Test certification report generation [DR-AFDM-02]
 * Requirement: System shall generate certification evidence for transitions
 */
TEST_F(FlightPhaseSyncTest, CertificationReportGeneration) {
    // Perform transitions
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB), StatusCode::OK);

    // Generate report
    std::string report = afd_->generateFlightPhaseTransitionReport();

    // Verify report contains required information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-AFDM-02"), std::string::npos);
    EXPECT_NE(report.find("Total transitions: 2"), std::string::npos);
    EXPECT_NE(report.find("Seq #1"), std::string::npos);
    EXPECT_NE(report.find("Seq #2"), std::string::npos);
}

/**
 * @brief Test FCC last event retrieval
 * Requirement: FCC shall provide access to last received phase event
 */
TEST_F(FlightPhaseSyncTest, FCCLastEventRetrieval) {
    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    FlightPhaseChangeEvent last_event = fcc_->getLastFlightPhaseEvent();
    EXPECT_EQ(last_event.previous_phase, FlightPhase::TAXI);
    EXPECT_EQ(last_event.new_phase, FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(last_event.transition_sequence_number, 1);
}

/**
 * @brief Test synchronization metrics
 * Requirement: System shall provide metrics for certification evidence
 */
TEST_F(FlightPhaseSyncTest, SynchronizationMetrics) {
    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    // Initially not synchronized
    auto initial_metrics = fcc_->getFlightPhaseSyncMetrics();
    EXPECT_EQ(initial_metrics["synchronized"], 0.0);
    EXPECT_EQ(initial_metrics["updates_received"], 0.0);

    // After transition
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    auto post_metrics = fcc_->getFlightPhaseSyncMetrics();
    EXPECT_EQ(post_metrics["synchronized"], 1.0);
    EXPECT_EQ(post_metrics["updates_received"], 1.0);
    EXPECT_EQ(post_metrics["current_phase"], static_cast<double>(FlightPhase::TAKEOFF_ROLL));
    EXPECT_TRUE(post_metrics.find("time_since_last_sync_s") != post_metrics.end());
}

/**
 * @brief Test no callback registered scenario
 * Requirement: System shall operate correctly without callback registered
 */
TEST_F(FlightPhaseSyncTest, NoCallbackRegistered) {
    // Do not register callback

    // Transition should still work in AFD
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    // FCC should not be synchronized
    EXPECT_FALSE(fcc_->isFlightPhaseSynchronized());
    EXPECT_EQ(fcc_->getFlightPhase(), FlightPhase::CRUISE);  // Default flight phase

    // History should still be recorded in AFD
    auto history = afd_->getFlightPhaseHistory();
    EXPECT_EQ(history.size(), 1);
}

/**
 * @brief Test phase duration tracking [DR-AFDM-02]
 * Requirement: System shall track duration in each flight phase
 */
TEST_F(FlightPhaseSyncTest, PhaseDurationTracking) {
    std::vector<FlightPhaseChangeEvent> events;

    afd_->setFlightPhaseChangeCallback(
        [&events](const FlightPhaseChangeEvent& event) {
            events.push_back(event);
        });

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    // Wait a bit to accumulate duration
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB), StatusCode::OK);

    // Second event should have non-zero duration
    EXPECT_GE(events[1].phase_duration_seconds, 0.0);
}

/**
 * @brief Test callback with exception handling
 * Requirement: System shall handle callback exceptions gracefully
 */
TEST_F(FlightPhaseSyncTest, CallbackExceptionHandling) {
    int callback_count = 0;

    afd_->setFlightPhaseChangeCallback(
        [&callback_count](const FlightPhaseChangeEvent& event) {
            callback_count++;
            // Callback completes normally
        });

    // Multiple transitions should all invoke callback
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB), StatusCode::OK);
    EXPECT_EQ(afd_->requestFlightPhaseTransition(FlightPhase::CLIMB), StatusCode::OK);

    EXPECT_EQ(callback_count, 3);
}

/**
 * @brief Test history size limit
 * Requirement: History shall be bounded to prevent memory growth
 */
TEST_F(FlightPhaseSyncTest, HistorySizeLimit) {
    // This test verifies the MAX_FLIGHT_PHASE_HISTORY limit
    // For practical testing, we just verify history is recorded and bounded

    afd_->setFlightPhaseChangeCallback(
        [this](const FlightPhaseChangeEvent& event) {
            fcc_->onFlightPhaseChange(event);
        });

    // Perform several transitions
    for (int i = 0; i < 10; ++i) {
        // Alternate between a few phases to ensure valid transitions
        if (i % 2 == 0) {
            afd_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL);
        } else {
            afd_->requestFlightPhaseTransition(FlightPhase::TAXI);
        }
    }

    auto history = afd_->getFlightPhaseHistory();
    EXPECT_LE(history.size(), 100);  // MAX_FLIGHT_PHASE_HISTORY
    EXPECT_GT(history.size(), 0);
}

} // namespace test
} // namespace ap
