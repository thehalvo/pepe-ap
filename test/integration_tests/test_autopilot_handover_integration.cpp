#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "autopilot_flight_director_test_support.h"
#include "mode_transition_handler.h"
#include "smooth_control_law_handover_validator.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

using namespace ap;
using namespace std::chrono_literals;

class AutopilotHandoverIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 20.0;
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 45000.0;
        aircraft_config_.min_speed = 60.0;
        autopilot = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(autopilot->initialize(), StatusCode::OK);
        aircraft_state_ = aircraftStateForPhase(FlightPhase::CRUISE);
        pilot_input_.throttle = 0.5;
        pilot_input_.valid = true;
    }

    static AircraftState aircraftStateForPhase(FlightPhase phase) {
        AircraftState state;
        state.flight_phase = phase;
        state.sensor_validity_flags = 0xFFFFU;
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.airspeed_primary_valid = true;
        state.sensor_status.updateAggregateStatus();
        state.angle_of_attack = 2.0;
        state.heading = 90.0;
        state.track = 90.0;
        state.attitude.yaw = 90.0;
        state.nav_valid = true;
        state.engine_operating = true;
        switch (phase) {
            case FlightPhase::TAXI:
                state.altitude = 0.0;
                state.airspeed = state.ground_speed = 20.0;
                state.on_ground = true;
                state.gear_down = true;
                break;
            case FlightPhase::TAKEOFF_ROLL:
                state.altitude = 0.0;
                state.airspeed = state.ground_speed = 100.0;
                state.on_ground = true;
                state.gear_down = true;
                break;
            case FlightPhase::INITIAL_CLIMB:
                state.altitude = 1000.0;
                state.airspeed = state.ground_speed = 120.0;
                state.vertical_speed = 500.0;
                state.attitude.pitch = 3.0;
                break;
            case FlightPhase::CLIMB:
                state.altitude = 2000.0;
                state.airspeed = state.ground_speed = 140.0;
                state.vertical_speed = 1000.0;
                state.attitude.pitch = 3.0;
                break;
            case FlightPhase::CRUISE:
                state.altitude = 12000.0;
                state.airspeed = state.ground_speed = 200.0;
                break;
            case FlightPhase::DESCENT:
                state.altitude = 9000.0;
                state.airspeed = state.ground_speed = 190.0;
                state.vertical_speed = -1000.0;
                state.attitude.pitch = -2.0;
                break;
            case FlightPhase::APPROACH:
                state.altitude = 2000.0;
                state.airspeed = state.ground_speed = 140.0;
                state.vertical_speed = -500.0;
                state.attitude.pitch = -2.0;
                state.gear_down = true;
                state.flaps_configured = true;
                state.flap_position_deg = 20.0;
                state.approach_captured = true;
                state.localizer_captured = true;
                state.glideslope_captured = true;
                break;
            case FlightPhase::LANDING:
                state.altitude = 30.0;
                state.airspeed = state.ground_speed = 100.0;
                state.vertical_speed = -300.0;
                state.attitude.pitch = -2.0;
                state.gear_down = true;
                state.flaps_configured = true;
                state.flap_position_deg = 20.0;
                state.approach_captured = true;
                state.localizer_captured = true;
                state.glideslope_captured = true;
                break;
            default:
                state.altitude = 2000.0;
                state.airspeed = state.ground_speed = 140.0;
                state.vertical_speed = 1000.0;
                break;
        }
        state.temperature_c = 15.0 - state.altitude * 0.00198;
        state.radar_altitude = state.altitude;
        state.radio_altitude = state.altitude;
        state.airspeed_reference = state.airspeed;
        state.timestamp = std::chrono::steady_clock::now();
        return state;
    }

    StatusCode processCurrentState() {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed_seconds = std::max(
            0.0,
            std::chrono::duration<double>(now - aircraft_state_.timestamp).count());
        aircraft_state_.airspeed += std::max(0.02, elapsed_seconds);
        aircraft_state_.ground_speed = aircraft_state_.airspeed;
        aircraft_state_.airspeed_reference = aircraft_state_.airspeed;
        if (std::abs(aircraft_state_.vertical_speed) > 500.0) {
            aircraft_state_.altitude += aircraft_state_.vertical_speed * elapsed_seconds / 60.0;
            aircraft_state_.radar_altitude = aircraft_state_.altitude;
            aircraft_state_.radio_altitude = aircraft_state_.altitude;
            aircraft_state_.temperature_c = 15.0 - aircraft_state_.altitude * 0.00198;
        }
        aircraft_state_.timestamp = now;
        aircraft_state_.sensor_validity_flags = 0xFFFFU;
        aircraft_state_.sensor_status.updateAggregateStatus();
        return autopilot->processInputs(aircraft_state_, pilot_input_);
    }

    void waitForModeTransitionInterval() {
        std::this_thread::sleep_for(TimingConstraints::MODE_TRANSITION_DELAY + 10ms);
    }

    StatusCode advanceToPhase(FlightPhase target_phase) {
        const auto* state_machine = autopilot->getFormalStateMachine();
        if (!state_machine) return StatusCode::ERROR_NOT_INITIALIZED;

        FlightPhase current_phase = state_machine->getCurrentState();
        std::vector<FlightPhase> path;
        if (current_phase == FlightPhase::TAXI) {
            path = {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB, FlightPhase::CLIMB};
            current_phase = FlightPhase::CLIMB;
        }
        if (current_phase == FlightPhase::CLIMB && target_phase != FlightPhase::CLIMB) {
            path.push_back(FlightPhase::CRUISE);
            current_phase = FlightPhase::CRUISE;
        }
        if (current_phase == FlightPhase::CRUISE &&
            (target_phase == FlightPhase::DESCENT || target_phase == FlightPhase::APPROACH ||
             target_phase == FlightPhase::LANDING)) {
            path.push_back(FlightPhase::DESCENT);
            current_phase = FlightPhase::DESCENT;
        }
        if (current_phase == FlightPhase::DESCENT &&
            (target_phase == FlightPhase::APPROACH || target_phase == FlightPhase::LANDING)) {
            path.push_back(FlightPhase::APPROACH);
            current_phase = FlightPhase::APPROACH;
        }
        if (current_phase == FlightPhase::APPROACH && target_phase == FlightPhase::LANDING) {
            path.push_back(FlightPhase::LANDING);
            current_phase = FlightPhase::LANDING;
        }
        if (current_phase != target_phase) return StatusCode::ERROR_INVALID_PARAMETER;

        for (const FlightPhase phase : path) {
            const StatusCode result =
                test::requestPhaseTransitionWithObservedState(*autopilot, phase);
            if (result != StatusCode::OK) return result;
        }
        aircraft_state_ = aircraftStateForPhase(target_phase);
        return processCurrentState();
    }

    StatusCode simulateSmoothModeTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        std::chrono::milliseconds motion_duration = 2200ms,
        double pitch_change = 3.0,
        double roll_change = -2.0) {
        if (autopilot->getActiveMode() != from_mode) return StatusCode::ERROR_INVALID_STATE;

        waitForModeTransitionInterval();
        const auto request_time = std::chrono::steady_clock::now();
        const StatusCode request_result = autopilot->requestModeEngagement(to_mode);
        if (request_result != StatusCode::OK) return request_result;

        const Attitude baseline = aircraft_state_.attitude;
        StatusCode result = processCurrentState();
        if (result != StatusCode::OK) return result;
        const double engagement_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - request_time).count();
        EXPECT_LE(engagement_ms, 1000.0);
        EXPECT_EQ(autopilot->getActiveMode(), to_mode);
        if (!autopilot->getHandoverState().handover_in_progress) {
            return StatusCode::ERROR_INVALID_STATE;
        }

        constexpr auto sample_period = 50ms;
        const auto motion_start = std::chrono::steady_clock::now();
        const auto max_wait = motion_start + TimingConstraints::HANDOVER_TIMEOUT;
        for (std::size_t step = 1U; std::chrono::steady_clock::now() < max_wait; ++step) {
            std::this_thread::sleep_until(motion_start + sample_period * step);
            const auto now = std::chrono::steady_clock::now();
            const double elapsed = std::chrono::duration<double>(now - motion_start).count();
            const double total_motion = std::chrono::duration<double>(motion_duration).count();
            const double progress = std::clamp(elapsed / total_motion, 0.0, 1.0);
            aircraft_state_.attitude.pitch = baseline.pitch + pitch_change * progress;
            aircraft_state_.attitude.roll = baseline.roll + roll_change * progress;
            aircraft_state_.pitch_rate = progress < 1.0 ? pitch_change / total_motion : 0.0;
            aircraft_state_.roll_rate = progress < 1.0 ? roll_change / total_motion : 0.0;

            result = processCurrentState();
            if (result != StatusCode::OK) return result;
            autopilot->generateControlCommands(aircraft_state_, pilot_input_);
            const auto handover = autopilot->getHandoverState();
            if (!handover.handover_in_progress) {
                return handover.validation_passed ? StatusCode::OK : StatusCode::VALIDATION_FAILED;
            }
        }
        return StatusCode::ERROR_TIMEOUT;
    }

    StatusCode simulateAbruptModeTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        double pitch_jump = 7.0,
        double roll_jump = 0.0) {
        if (autopilot->getActiveMode() != from_mode) return StatusCode::ERROR_INVALID_STATE;

        waitForModeTransitionInterval();
        const StatusCode request_result = autopilot->requestModeEngagement(to_mode);
        if (request_result != StatusCode::OK) return request_result;
        StatusCode result = processCurrentState();
        if (result != StatusCode::OK) return result;
        EXPECT_TRUE(autopilot->getHandoverState().handover_in_progress)
            << "The abrupt deviation must be injected after the handover starts";
        if (!autopilot->getHandoverState().handover_in_progress) {
            return StatusCode::ERROR_INVALID_STATE;
        }

        std::this_thread::sleep_for(1s);
        const double previous_pitch = aircraft_state_.attitude.pitch;
        const double previous_roll = aircraft_state_.attitude.roll;
        aircraft_state_.attitude.pitch += pitch_jump;
        aircraft_state_.attitude.roll += roll_jump;
        aircraft_state_.pitch_rate = pitch_jump;
        aircraft_state_.roll_rate = roll_jump;
        result = processCurrentState();
        EXPECT_DOUBLE_EQ(aircraft_state_.attitude.pitch, previous_pitch + pitch_jump);
        EXPECT_DOUBLE_EQ(aircraft_state_.attitude.roll, previous_roll + roll_jump);
        aircraft_state_.pitch_rate = 0.0;
        aircraft_state_.roll_rate = 0.0;
        return result;
    }

    std::unique_ptr<AutopilotFlightDirector> autopilot;
    AircraftConfiguration aircraft_config_;
    AircraftState aircraft_state_;
    ControlCommands pilot_input_;
};

TEST_F(AutopilotHandoverIntegrationTest, SmoothAltitudeToHeadingHoldTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 PR-AFDM-01 PR-AFDM-02");
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(
        simulateSmoothModeTransition(
            AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD),
        StatusCode::OK);

    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::HEADING_HOLD);
    const auto handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.handover_in_progress);
    EXPECT_TRUE(handover_state.validation_passed);
    EXPECT_LE(handover_state.max_pitch_deviation, 5.0);
    EXPECT_LE(handover_state.max_roll_deviation, 5.0);
    EXPECT_LE(handover_state.max_yaw_deviation, 5.0);
    EXPECT_GE(handover_state.handover_duration, 2000ms);
    EXPECT_LE(handover_state.handover_duration, TimingConstraints::HANDOVER_TIMEOUT);

    const auto timing_metrics = autopilot->getTimingMetrics();
    EXPECT_GT(timing_metrics.at("mode_engagement_time_ms"), 0.0);
    EXPECT_LE(timing_metrics.at("mode_engagement_time_ms"), 1000.0);
}

TEST_F(AutopilotHandoverIntegrationTest, ViolationDuringApproachTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-05");
    ASSERT_EQ(advanceToPhase(FlightPhase::APPROACH), StatusCode::OK);
    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    const StatusCode result = simulateAbruptModeTransition(
        AutopilotMode::APPROACH, AutopilotMode::APPROACH_LNAV, 6.5);
    EXPECT_NE(result, StatusCode::OK);

    const auto handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.validation_passed);
    EXPECT_GT(handover_state.max_pitch_deviation, 5.0);
    const auto validation_metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_GE(validation_metrics.constraint_violations, 1U);
}

TEST_F(AutopilotHandoverIntegrationTest, EmergencyGoAroundTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-04 PR-AFDM-02");
    ASSERT_EQ(advanceToPhase(FlightPhase::APPROACH), StatusCode::OK);
    aircraft_state_.attitude.pitch = -2.0;
    ASSERT_EQ(processCurrentState(), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->requestModeEngagement(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(processCurrentState(), StatusCode::OK);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::GO_AROUND);
    const auto handover = autopilot->getHandoverState();
    EXPECT_FALSE(handover.handover_in_progress);
    EXPECT_TRUE(handover.validation_passed);
    EXPECT_LE(handover.max_pitch_deviation, 5.0);
    EXPECT_LE(handover.max_roll_deviation, 5.0);
    EXPECT_EQ(autopilot->getCurrentFlightPhase(), FlightPhase::EMERGENCY);

    double previous_vertical_speed = aircraft_state_.vertical_speed;
    for (int step = 1; step <= 10; ++step) {
        const auto previous_time = aircraft_state_.timestamp;
        std::this_thread::sleep_for(100ms);
        aircraft_state_.timestamp = std::chrono::steady_clock::now();
        const double elapsed_seconds = std::chrono::duration<double>(
            aircraft_state_.timestamp - previous_time).count();
        aircraft_state_.flight_phase = FlightPhase::EMERGENCY;
        aircraft_state_.attitude.pitch += 0.7;
        aircraft_state_.pitch_rate = 7.0;
        aircraft_state_.vertical_speed = -500.0 + 200.0 * step;
        aircraft_state_.altitude +=
            0.5 * (previous_vertical_speed + aircraft_state_.vertical_speed) *
            elapsed_seconds / 60.0;
        aircraft_state_.radar_altitude = aircraft_state_.altitude;
        aircraft_state_.radio_altitude = aircraft_state_.altitude;
        aircraft_state_.airspeed += 0.5;
        aircraft_state_.ground_speed = aircraft_state_.airspeed;
        previous_vertical_speed = aircraft_state_.vertical_speed;
        ASSERT_EQ(processCurrentState(), StatusCode::OK);
    }

    EXPECT_NEAR(aircraft_state_.attitude.pitch, 5.0, 1e-9);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::GO_AROUND);
    EXPECT_EQ(autopilot->getCurrentFlightPhase(), FlightPhase::EMERGENCY);
}

TEST_F(AutopilotHandoverIntegrationTest, PilotOverrideDuringHandoverTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-06 PR-AFDM-05");
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(processCurrentState(), StatusCode::OK);
    ASSERT_TRUE(autopilot->getHandoverState().handover_in_progress);

    std::this_thread::sleep_for(200ms);
    pilot_input_.pitch = 0.8;
    pilot_input_.roll = -0.5;
    pilot_input_.elevator = 0.8;
    pilot_input_.aileron = -0.5;

    const auto override_start = std::chrono::steady_clock::now();
    ASSERT_EQ(autopilot->processAdvancedPilotOverride(pilot_input_, aircraft_state_), StatusCode::OK);
    const double override_elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - override_start).count();
    EXPECT_TRUE(autopilot->isPilotOverrideActive());
    EXPECT_LE(override_elapsed_ms, 100.0);
    EXPECT_LE(autopilot->getTimingMetrics().at("pilot_override_time_ms"), 100.0);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(autopilot->getHandoverState().handover_in_progress);
}

TEST_F(AutopilotHandoverIntegrationTest, MultipleConsecutiveTransitionsTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-04 SR-AFDM-03");
    ASSERT_EQ(advanceToPhase(FlightPhase::CLIMB), StatusCode::OK);
    const std::vector<AutopilotMode> mode_sequence = {
        AutopilotMode::CLIMB,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD
    };
    ASSERT_EQ(autopilot->engageMode(mode_sequence.front()), StatusCode::OK);

    for (std::size_t index = 1U; index < mode_sequence.size(); ++index) {
        const auto previous_mode = mode_sequence[index - 1U];
        const auto target_mode = mode_sequence[index];
        ASSERT_EQ(simulateSmoothModeTransition(previous_mode, target_mode), StatusCode::OK);
        EXPECT_EQ(autopilot->getActiveMode(), target_mode);
        const auto handover = autopilot->getHandoverState();
        EXPECT_FALSE(handover.handover_in_progress);
        EXPECT_TRUE(handover.validation_passed);
        EXPECT_GE(handover.handover_duration, 2000ms);
        EXPECT_LE(handover.handover_duration, TimingConstraints::HANDOVER_TIMEOUT);
    }

    const auto validation_metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_EQ(validation_metrics.total_handovers, mode_sequence.size() - 1U);
    const double success_rate = 100.0 * validation_metrics.successful_handovers /
        validation_metrics.total_handovers;
    EXPECT_GE(success_rate, 80.0);
}

TEST_F(AutopilotHandoverIntegrationTest, AnnunciationTimingDuringHandoverTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 PR-AFDM-03 SR-AFDM-04");
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto initial_annunciations = autopilot->getModeAnnunciations();
    EXPECT_FALSE(std::any_of(
        initial_annunciations.begin(), initial_annunciations.end(),
        [](const ModeAnnunciation& annunciation) {
            return annunciation.mode == AutopilotMode::HEADING_HOLD && annunciation.active;
        }));

    const auto start_time = std::chrono::steady_clock::now();
    waitForModeTransitionInterval();
    const auto request_time = std::chrono::steady_clock::now();
    ASSERT_EQ(autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    bool annunciation_updated = false;
    while (std::chrono::steady_clock::now() - start_time < 600ms) {
        ASSERT_EQ(processCurrentState(), StatusCode::OK);
        const auto current_annunciations = autopilot->getModeAnnunciations();
        const auto active_annunciation = std::find_if(
            current_annunciations.begin(), current_annunciations.end(),
            [](const ModeAnnunciation& annunciation) {
                return annunciation.mode == AutopilotMode::HEADING_HOLD && annunciation.active;
            });
        if (active_annunciation != current_annunciations.end()) {
            annunciation_updated = true;
            const double update_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - request_time).count();
            EXPECT_LE(update_ms, 500.0);
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    EXPECT_TRUE(annunciation_updated);
}

TEST_F(AutopilotHandoverIntegrationTest, HandoverTelemetryTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 PR-AFDM-02");
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    HandoverValidationConfig config;
    config.log_detailed_telemetry = true;
    config.sampling_interval = 5ms;
    ASSERT_EQ(autopilot->configureHandoverValidation(config), StatusCode::OK);

    const Attitude baseline = aircraft_state_.attitude;
    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(processCurrentState(), StatusCode::OK);
    ASSERT_TRUE(autopilot->getHandoverState().handover_in_progress);

    constexpr auto motion_duration = 2200ms;
    constexpr auto sample_period = 25ms;
    const auto start = std::chrono::steady_clock::now();
    const double motion_seconds = std::chrono::duration<double>(motion_duration).count();
    const double half_cycle_rate = std::acos(-1.0) / motion_seconds;
    for (std::size_t step = 1U; step <= 88U; ++step) {
        std::this_thread::sleep_until(start + sample_period * step);
        const double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        const double progress = std::clamp(elapsed / motion_seconds, 0.0, 1.0);
        const double phase_angle = std::acos(-1.0) * progress;
        aircraft_state_.attitude.pitch = baseline.pitch + 2.0 * std::sin(phase_angle);
        aircraft_state_.attitude.roll = baseline.roll - 1.5 * std::sin(phase_angle);
        aircraft_state_.pitch_rate = progress < 1.0
            ? 2.0 * half_cycle_rate * std::cos(phase_angle) : 0.0;
        aircraft_state_.roll_rate = progress < 1.0
            ? -1.5 * half_cycle_rate * std::cos(phase_angle) : 0.0;

        ASSERT_EQ(processCurrentState(), StatusCode::OK);
        autopilot->generateControlCommands(aircraft_state_, pilot_input_);
        if (!autopilot->getHandoverState().handover_in_progress) break;
    }

    const auto handover = autopilot->getHandoverState();
    EXPECT_FALSE(handover.handover_in_progress);
    EXPECT_TRUE(handover.validation_passed);
    EXPECT_GE(handover.handover_duration, 2000ms);
    EXPECT_LE(handover.handover_duration, TimingConstraints::HANDOVER_TIMEOUT);
    const auto telemetry = autopilot->getHandoverTelemetry();
    EXPECT_GT(telemetry.size(), 10U);

    double max_pitch_from_telemetry = 0.0;
    double max_roll_from_telemetry = 0.0;
    for (const auto& sample : telemetry) {
        max_pitch_from_telemetry = std::max(
            max_pitch_from_telemetry, std::abs(sample.pitch_deviation));
        max_roll_from_telemetry = std::max(
            max_roll_from_telemetry, std::abs(sample.roll_deviation));
    }
    EXPECT_GT(max_pitch_from_telemetry, 1.0);
    EXPECT_GT(max_roll_from_telemetry, 0.5);
}

TEST_F(AutopilotHandoverIntegrationTest, CertificationReportGenerationTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-08");
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(
        simulateSmoothModeTransition(
            AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD),
        StatusCode::OK);

    ASSERT_EQ(advanceToPhase(FlightPhase::APPROACH), StatusCode::OK);
    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->setModeTarget(AutopilotMode::APPROACH, aircraft_state_.altitude),
              StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_NE(
        simulateAbruptModeTransition(
            AutopilotMode::APPROACH, AutopilotMode::APPROACH_LNAV, 6.0),
        StatusCode::OK);
    ASSERT_EQ(autopilot->getActiveMode(), AutopilotMode::APPROACH);

    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->requestModeEngagement(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(processCurrentState(), StatusCode::OK);
    const std::string report = autopilot->generateHandoverCertificationReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
    EXPECT_NE(report.find("Total handovers:"), std::string::npos);
    EXPECT_NE(report.find("Compliance Status:"), std::string::npos);
    EXPECT_NE(report.find("±5° constraint compliance:"), std::string::npos);
}

TEST_F(AutopilotHandoverIntegrationTest, FlightPhaseAdaptiveConstraintsTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-04");
    HandoverValidationConfig config;
    config.enable_adaptive_constraints = true;
    ASSERT_EQ(autopilot->configureHandoverValidation(config), StatusCode::OK);
    ASSERT_EQ(advanceToPhase(FlightPhase::CRUISE), StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(
        simulateSmoothModeTransition(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            2200ms,
            4.5,
            0.0),
        StatusCode::OK);
    EXPECT_TRUE(autopilot->getHandoverState().validation_passed);

    ASSERT_EQ(advanceToPhase(FlightPhase::APPROACH), StatusCode::OK);
    waitForModeTransitionInterval();
    // Keep the selected approach target valid throughout the two second maneuver.
    ASSERT_EQ(autopilot->setModeTarget(AutopilotMode::APPROACH, aircraft_state_.altitude),
              StatusCode::OK);
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    const StatusCode approach_result = simulateSmoothModeTransition(
        AutopilotMode::APPROACH,
        AutopilotMode::APPROACH_LNAV,
        2200ms,
        4.5,
        0.0);
    EXPECT_NE(approach_result, StatusCode::OK);
    const auto approach_handover = autopilot->getHandoverState();
    EXPECT_FALSE(approach_handover.validation_passed);
    EXPECT_GT(approach_handover.max_pitch_deviation, 4.0);
    EXPECT_LT(approach_handover.max_pitch_deviation, 5.0);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::APPROACH);

    ASSERT_EQ(advanceToPhase(FlightPhase::LANDING), StatusCode::OK);
    EXPECT_EQ(autopilot->getCurrentFlightPhase(), FlightPhase::LANDING);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::NONE);
    ASSERT_EQ(
        autopilot->validateControlLawHandover(
            AutopilotMode::NONE,
            AutopilotMode::GO_AROUND,
            aircraft_state_),
        StatusCode::OK);
    const auto landing_handover = autopilot->getHandoverState();
    ASSERT_TRUE(landing_handover.handover_in_progress);
    EXPECT_EQ(landing_handover.from_mode, AutopilotMode::NONE);
    EXPECT_EQ(landing_handover.to_mode, AutopilotMode::GO_AROUND);
    std::this_thread::sleep_for(500ms);
    aircraft_state_.attitude.pitch += 3.5;
    aircraft_state_.pitch_rate = 7.0;
    aircraft_state_.timestamp = std::chrono::steady_clock::now();
    const StatusCode validation_result = autopilot->validateControlLawHandover(
        AutopilotMode::NONE,
        AutopilotMode::GO_AROUND,
        aircraft_state_);

    EXPECT_EQ(autopilot->getCurrentFlightPhase(), FlightPhase::LANDING);
    EXPECT_NE(validation_result, StatusCode::OK);
    const auto handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.validation_passed);
    EXPECT_GT(handover_state.max_pitch_deviation, 3.0);
    EXPECT_LT(handover_state.max_pitch_deviation, 5.0);
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotHandoverIntegrationTest, ModeReversionOnSevereDeviationTest) {
    RecordProperty("requirements", "VR-AFDM-01 VR-AFDM-02 FR-AFDM-05 FR-AFDM-08");
    ASSERT_EQ(advanceToPhase(FlightPhase::APPROACH), StatusCode::OK);
    waitForModeTransitionInterval();
    ASSERT_EQ(autopilot->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    const AutopilotMode initial_mode = autopilot->getActiveMode();

    const StatusCode result = simulateAbruptModeTransition(
        initial_mode, AutopilotMode::APPROACH_LNAV, 8.5, -6.0);
    EXPECT_NE(result, StatusCode::OK);
    const AutopilotMode final_mode = autopilot->getActiveMode();
    EXPECT_TRUE(final_mode == initial_mode || final_mode == AutopilotMode::NONE);

    const auto metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_GE(metrics.failed_handovers, 1U);
    EXPECT_GE(metrics.worst_case_pitch_deviation, 8.0);
}

TEST(ModeTransitionHandlerValidationTest, ConfiguredLimitsCannotRelaxTheAttitudeBound) {
    RecordProperty("requirements", "FR-AFDM-05 PR-AFDM-02 VR-AFDM-02");
    ModeTransitionHandler handler;
    ASSERT_EQ(handler.initialize(), StatusCode::OK);

    constexpr auto source = AutopilotMode::ALTITUDE_HOLD;
    constexpr auto destination = AutopilotMode::HEADING_HOLD;
    auto limits = handler.getTransitionLimits(source, destination);
    limits.max_pitch_change_deg = 8.0;
    limits.max_bank_change_deg = 9.0;
    ASSERT_EQ(handler.configureTransitionLimits(source, destination, limits), StatusCode::OK);
    const auto applied = handler.getTransitionLimits(source, destination);
    EXPECT_DOUBLE_EQ(applied.max_pitch_change_deg, 5.0);
    EXPECT_DOUBLE_EQ(applied.max_bank_change_deg, 5.0);

    ASSERT_EQ(handler.startTransition(source, destination, {}), StatusCode::OK);
    EXPECT_EQ(handler.updateTransition({5.0, -5.0, 0.0}, 5.0), StatusCode::OK);
    EXPECT_EQ(handler.updateTransition({5.0, -5.01, 0.0}, 0.1), StatusCode::VALIDATION_FAILED);
    EXPECT_TRUE(handler.getTransitionState().limits_exceeded);
}

TEST(ModeTransitionHandlerValidationTest, TerminalRateViolationCannotCompleteOrBlend) {
    ModeTransitionHandler handler;
    ASSERT_EQ(handler.initialize(), StatusCode::OK);

    const AutopilotMode from_mode = AutopilotMode::ALTITUDE_HOLD;
    const AutopilotMode to_mode = AutopilotMode::HEADING_HOLD;
    auto limits = handler.getTransitionLimits(from_mode, to_mode);
    limits.transition_time_sec = 0.0;
    ASSERT_EQ(handler.configureTransitionLimits(from_mode, to_mode, limits), StatusCode::OK);

    Attitude initial_attitude;
    ASSERT_EQ(handler.startTransition(from_mode, to_mode, initial_attitude), StatusCode::OK);

    Attitude terminal_attitude = initial_attitude;
    terminal_attitude.pitch = 4.0;
    EXPECT_EQ(handler.updateTransition(terminal_attitude, 1.0), StatusCode::VALIDATION_FAILED);

    const auto state = handler.getTransitionState();
    EXPECT_TRUE(state.in_transition);
    EXPECT_TRUE(state.limits_exceeded);
    EXPECT_DOUBLE_EQ(state.progress, 0.0);
    EXPECT_DOUBLE_EQ(state.max_pitch_rate_observed, 4.0);
    const auto blending = handler.getBlendingState();
    EXPECT_FALSE(blending.blending_active);
    EXPECT_DOUBLE_EQ(blending.blend_factor, 0.0);
    EXPECT_EQ(handler.updateBlending({}, {}), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(handler.completeTransition(), StatusCode::VALIDATION_FAILED);

    const auto validation = handler.validateTransition(terminal_attitude);
    EXPECT_FALSE(validation.valid);
    EXPECT_TRUE(validation.limits_exceeded);
}

TEST(ModeTransitionHandlerValidationTest, UsesProvidedSampleIntervalForRateValidation) {
    ModeTransitionHandler handler;
    ASSERT_EQ(handler.initialize(), StatusCode::OK);

    const AutopilotMode from_mode = AutopilotMode::ALTITUDE_HOLD;
    const AutopilotMode to_mode = AutopilotMode::HEADING_HOLD;
    auto limits = handler.getTransitionLimits(from_mode, to_mode);
    limits.transition_time_sec = 60.0;
    ASSERT_EQ(handler.configureTransitionLimits(from_mode, to_mode, limits), StatusCode::OK);

    Attitude initial_attitude;
    ASSERT_EQ(handler.startTransition(from_mode, to_mode, initial_attitude), StatusCode::OK);

    Attitude sampled_attitude = initial_attitude;
    sampled_attitude.pitch = 1.0;
    EXPECT_EQ(handler.updateTransition(sampled_attitude, 1.0), StatusCode::OK);

    const auto state = handler.getTransitionState();
    EXPECT_FALSE(state.limits_exceeded);
    EXPECT_DOUBLE_EQ(state.max_pitch_rate_observed, 1.0);
}
