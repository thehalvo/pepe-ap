/**
 * @file fcc_pilot_input_integration_test.cpp
 * @brief Unit tests for FR-FCC-06: Pilot Control Input Integration
 *
 * This test suite validates the Flight Control Computer's ability to process
 * pilot control inputs and integrate them with autopilot commands according
 * to the defined control laws per FR-FCC-06.
 *
 * DO-178C DAL A Compliance:
 * - Requirement-based testing per DO-178C Objective A-3
 * - Low-level testing per DO-178C Objective A-4
 * - MC/DC coverage for critical decision logic
 *
 * Requirements Tested:
 * - FR-FCC-06: Pilot control input integration
 * - FR-FCC-05: Accept high-level mode commands from AFD
 * - FR-FCC-07: Control surface command limits
 */

#include "flight_control_computer.h"
#include "control_surface_mixer.h"
#include "redundancy_manager.h"
#include "fcc_memory_protection_test_support.h"
#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "pilot_override_manager.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <atomic>
#include <memory>
#include <limits>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FR-FCC-06 pilot input integration tests
 */
class FCCPilotInputIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create FCC with 50Hz update rate (nominal)
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));
        ASSERT_NE(fcc_, nullptr);

        // Initialize FCC
        StatusCode status = fcc_->initialize();
        ASSERT_EQ(status, StatusCode::OK);

        // Create aircraft configuration
        AircraftConfigurationManager::getInstance()
            .loadConfiguration(AircraftType::GENERIC_NARROW_BODY);
        aircraft_config_ = AircraftConfigurationManager::getInstance().getConfiguration();

        // Set configuration on FCC
        fcc_->setAircraftConfiguration(aircraft_config_);
    }

    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }

    // Helper to create valid sensor data
    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.timestamp = std::chrono::steady_clock::now();

        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.state.sensor_validity_flags = 0x3FU;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.heading = 45.0;
        data.state.track = 45.0;
        data.state.track_valid = true;
        data.state.angle_of_attack = 2.0;
        data.state.sensor_status.aoa_primary_valid = true;
        data.state.sensor_status.any_aoa_valid = true;
        data.state.sensor_status.airspeed_primary_valid = true;
        data.state.sensor_status.any_airspeed_valid = true;
        data.state.flight_phase = FlightPhase::CRUISE;

        return data;
    }

    // Helper to create pilot inputs
    static ControlCommands createPilotInputs(double elevator, double aileron,
                                             double rudder, double throttle) {
        ControlCommands inputs;
        inputs.elevator = elevator;
        inputs.aileron = aileron;
        inputs.rudder = rudder;
        inputs.throttle = throttle;
        return inputs;
    }

    // Helper to create autopilot commands
    static ControlCommands createAutopilotCommands(double elevator, double aileron,
                                                   double rudder, double throttle) {
        ControlCommands cmds;
        cmds.elevator = elevator;
        cmds.aileron = aileron;
        cmds.rudder = rudder;
        cmds.throttle = throttle;
        return cmds;
    }

    ControlCommands configureManualFallback() {
        SafeStateBehavior behavior;
        auto& commands = behavior.commands;
        commands.elevator_deg = 4.0;
        commands.aileron_deg = -3.0;
        commands.rudder_deg = 2.0;
        commands.throttle_pct = 30.0;
        fcc_->configureSafeStateBehavior(behavior);

        const auto& surfaces = aircraft_config_.control_surfaces;
        return createPilotInputs(commands.elevator_deg / surfaces.elevator.coefficient_deg,
                                 commands.aileron_deg / surfaces.aileron.coefficient_deg,
                                 commands.rudder_deg / surfaces.rudder.coefficient_deg,
                                 commands.throttle_pct / 100.0);
    }

    ControlCommands getVotedReference() {
        fcc_->setTargets(10100.0, 45.0, 0.0);
        EXPECT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
        EXPECT_EQ(fcc_->start(), StatusCode::OK);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (!fcc_->getAutopilotCommands().valid && std::chrono::steady_clock::now() < deadline) {
            EXPECT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        EXPECT_EQ(fcc_->stop(), StatusCode::OK);
        const auto voted = fcc_->getAutopilotCommands();
        EXPECT_TRUE(voted.valid);
        EXPECT_NE(voted.elevator, 0.0);
        return voted;
    }

    std::unique_ptr<FlightControlComputer> fcc_;
    AircraftConfiguration aircraft_config_;
};

// =============================================================================
// FR-FCC-06: Basic Pilot Input Processing Tests
// =============================================================================

/**
 * @test Verify pilot inputs can be set and retrieved
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, SetPilotInputs_BasicFunctionality) {
    ControlCommands pilot_inputs = createPilotInputs(-0.2, 0.1, 0.05, 0.7);

    StatusCode status = fcc_->setPilotInputs(pilot_inputs);
    EXPECT_EQ(status, StatusCode::OK);

    PilotInputState state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.inputs_valid);
    EXPECT_NEAR(state.raw_inputs.elevator, -0.2, 1e-6);
    EXPECT_NEAR(state.raw_inputs.aileron, 0.1, 1e-6);
    EXPECT_NEAR(state.raw_inputs.rudder, 0.05, 1e-6);
    EXPECT_NEAR(state.raw_inputs.throttle, 0.7, 1e-6);
}

TEST_F(FCCPilotInputIntegrationTest, PilotRateLimitUsesOnlyNewObservationsOnEachAxis) {
    RecordProperty("requirements", "FR-FCC-06 FR-FCC-07");
    using namespace std::chrono_literals;
    EXPECT_FALSE(fcc_->validatePilotInputTiming());
    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.received_at[PilotInputSample::ELEVATOR] = now - 100ms;
    EXPECT_EQ(fcc_->setPilotInputSample(sample), StatusCode::ERROR_DATA_INVALID);
    sample.commands.valid = true;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);

    sample.commands.elevator = 1.0;
    sample.received_at[PilotInputSample::ELEVATOR] += 20ms;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc_->getPilotInputState().processed_inputs.elevator, 0.1);
    for (const auto time : {TimePoint{}, now - 500ms, now - 90ms, now - 80ms, now + 1s}) {
        auto replay = sample;
        replay.received_at[PilotInputSample::ELEVATOR] = time;
        EXPECT_EQ(fcc_->setPilotInputSample(replay), StatusCode::ERROR_TIMING_VIOLATION);
    }
    auto invalid = sample;
    invalid.received_at[PilotInputSample::ELEVATOR] = now;
    invalid.commands.elevator = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(fcc_->setPilotInputSample(invalid), StatusCode::ERROR_DATA_INVALID);
    EXPECT_EQ(fcc_->getPilotInputState().last_input_time, now - 80ms);
    EXPECT_EQ(fcc_->getPilotInputIntegrationMetrics().at("pilot_input_updates"), 2.0);

    sample.commands.rudder = 0.25;
    sample.received_at[PilotInputSample::RUDDER] = now - 70ms;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc_->getPilotInputState().processed_inputs.elevator, 0.1);
    sample.received_at[PilotInputSample::ELEVATOR] += 20ms;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    const auto state = fcc_->getPilotInputState();
    EXPECT_DOUBLE_EQ(state.processed_inputs.elevator, 0.2);
    EXPECT_DOUBLE_EQ(state.processed_inputs.rudder, 0.25);
    EXPECT_EQ(state.last_input_time, now - 60ms);
    EXPECT_EQ(fcc_->getPilotInputIntegrationMetrics().at("last_input_interval_ms"), 20.0);
}

TEST_F(FCCPilotInputIntegrationTest, EachAxisExpiresWithItsOwnObservationAndRecovers) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    using namespace std::chrono_literals;
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    const auto vote = getVotedReference();
    ASSERT_TRUE(vote.valid);

    const auto safe = configureManualFallback();
    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);

    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = -0.4;
    sample.received_at[PilotInputSample::ELEVATOR] = now - 300ms;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    sample.commands.aileron = 0.25;
    sample.received_at[PilotInputSample::AILERON] = now;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    const auto both = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(both.valid);
    EXPECT_DOUBLE_EQ(both.elevator, sample.commands.elevator);
    EXPECT_DOUBLE_EQ(both.aileron, sample.commands.aileron);
    EXPECT_DOUBLE_EQ(both.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(both.throttle, safe.throttle);

    std::this_thread::sleep_until(now + 200ms);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);
    EXPECT_DOUBLE_EQ(fcc_->getPilotInputIntegrationMetrics().at("pilot_weight"), 0.0);
    EXPECT_NE(fcc_->generatePilotInputIntegrationReport().find("Current Mode: UNAVAILABLE"), std::string::npos);
    const auto partial = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(partial.valid);
    EXPECT_DOUBLE_EQ(partial.elevator, safe.elevator);
    EXPECT_DOUBLE_EQ(partial.aileron, sample.commands.aileron);
    EXPECT_DOUBLE_EQ(partial.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(partial.throttle, safe.throttle);
    EXPECT_DOUBLE_EQ(fcc_->getPilotInputState().processed_inputs.elevator, 0.0);
    EXPECT_TRUE(fcc_->validatePilotInputTiming());

    std::this_thread::sleep_until(now + 500ms);
    EXPECT_FALSE(fcc_->validatePilotInputTiming());
    EXPECT_FALSE(fcc_->getPilotInputState().inputs_valid);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);
    EXPECT_NE(fcc_->generatePilotInputIntegrationReport().find("COMPLIANCE: FAIL"), std::string::npos);
    const auto fallback = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(fallback.valid);
    EXPECT_DOUBLE_EQ(fallback.elevator, safe.elevator);
    EXPECT_DOUBLE_EQ(fallback.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(fallback.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(fallback.throttle, safe.throttle);
    EXPECT_DOUBLE_EQ(fcc_->getIntegratedControlOutput().pilot_contribution, 0.0);

    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    EXPECT_TRUE(fcc_->validatePilotInputTiming());
    const auto recovered = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(recovered.valid);
    EXPECT_DOUBLE_EQ(recovered.elevator, sample.commands.elevator);
    EXPECT_DOUBLE_EQ(recovered.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(recovered.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(recovered.throttle, safe.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, ManualInputAvailabilityReportsPartialLossTotalLossAndRecovery) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05 IR-FCC-04");
    using namespace std::chrono_literals;

    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    auto state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.manual_authority_required);
    EXPECT_TRUE(state.manual_input_degraded);
    EXPECT_TRUE(state.available_axes.none());

    PilotInputSample neutral_elevator;
    neutral_elevator.commands.valid = true;
    neutral_elevator.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(neutral_elevator), StatusCode::OK);
    state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.manual_input_degraded);
    EXPECT_TRUE(state.available_axes[PilotInputSample::ELEVATOR]);
    EXPECT_FALSE(state.available_axes[PilotInputSample::AILERON]);
    EXPECT_FALSE(state.available_axes[PilotInputSample::RUDDER]);
    EXPECT_FALSE(state.available_axes[PilotInputSample::THROTTLE]);
    EXPECT_DOUBLE_EQ(state.raw_inputs.elevator, 0.0);
    EXPECT_TRUE(state.inputs_valid);

    auto metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_DOUBLE_EQ(metrics.at("manual_authority_required"), 1.0);
    EXPECT_DOUBLE_EQ(metrics.at("manual_input_degraded"), 1.0);
    EXPECT_DOUBLE_EQ(metrics.at("pilot_input_lost"), 0.0);
    EXPECT_DOUBLE_EQ(metrics.at("pilot_axis_elevator_available"), 1.0);
    EXPECT_DOUBLE_EQ(metrics.at("pilot_axis_aileron_available"), 0.0);

    ControlCommands neutral_inputs;
    ASSERT_EQ(fcc_->setPilotInputs(neutral_inputs), StatusCode::OK);
    state = fcc_->getPilotInputState();
    ASSERT_TRUE(state.available_axes.all());
    EXPECT_FALSE(state.manual_input_degraded);
    EXPECT_TRUE(state.manual_authority_required);
    EXPECT_DOUBLE_EQ(state.raw_inputs.elevator, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.aileron, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.rudder, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.throttle, 0.0);

    ASSERT_EQ(fcc_->setPilotInputs(createPilotInputs(0.2, -0.1, 0.3, 0.6)), StatusCode::OK);
    state = fcc_->getPilotInputState();
    ASSERT_TRUE(state.available_axes.all());
    const auto recovered_at = state.received_at[PilotInputSample::ELEVATOR];
    std::this_thread::sleep_until(recovered_at + 510ms);
    state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.manual_authority_required);
    EXPECT_TRUE(state.manual_input_degraded);
    EXPECT_FALSE(state.inputs_valid);
    EXPECT_TRUE(state.available_axes.none());
    EXPECT_DOUBLE_EQ(state.raw_inputs.elevator, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.aileron, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.rudder, 0.0);
    EXPECT_DOUBLE_EQ(state.raw_inputs.throttle, 0.0);
    EXPECT_NE(fcc_->generatePilotInputIntegrationReport().find("Manual Input Availability: LOST"),
              std::string::npos);

    metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_DOUBLE_EQ(metrics.at("manual_input_degraded"), 1.0);
    EXPECT_DOUBLE_EQ(metrics.at("pilot_input_lost"), 1.0);
}

TEST_F(FCCPilotInputIntegrationTest, AutomaticAuthorityDoesNotAnnunciateMissingPilotInput) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 IR-FCC-04");
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);

    auto state = fcc_->getPilotInputState();
    EXPECT_FALSE(state.manual_authority_required);
    EXPECT_FALSE(state.manual_input_degraded);
    EXPECT_TRUE(state.available_axes.none());

    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.manual_authority_required);
    EXPECT_TRUE(state.manual_input_degraded);

    ASSERT_EQ(fcc_->setPilotOverrideState(false, false, 0.0), StatusCode::OK);
    state = fcc_->getPilotInputState();
    EXPECT_FALSE(state.manual_authority_required);
    EXPECT_FALSE(state.manual_input_degraded);
    EXPECT_TRUE(state.available_axes.none());

    const auto metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_DOUBLE_EQ(metrics.at("manual_authority_required"), 0.0);
    EXPECT_DOUBLE_EQ(metrics.at("manual_input_degraded"), 0.0);
    EXPECT_DOUBLE_EQ(metrics.at("pilot_input_lost"), 0.0);
    EXPECT_NE(fcc_->generatePilotInputIntegrationReport().find(
                  "Manual Input Availability: NOT REQUIRED"),
              std::string::npos);
}

TEST_F(FCCPilotInputIntegrationTest, AutomaticAuthorityKeepsVotesForMissingPilotAxes) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06");
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    const auto vote = getVotedReference();
    ASSERT_TRUE(vote.valid);

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.3;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::AUTOPILOT_ONLY),
              StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(false, false, 0.0), StatusCode::OK);

    const auto integrated = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(integrated.valid);
    EXPECT_DOUBLE_EQ(integrated.elevator, vote.elevator);
    EXPECT_DOUBLE_EQ(integrated.aileron, vote.aileron);
    EXPECT_DOUBLE_EQ(integrated.rudder, vote.rudder);
    EXPECT_DOUBLE_EQ(integrated.throttle, vote.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, StabilityAugmentationRequiresAnObservedManualAxis) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06");
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto vote = getVotedReference();
    const auto safe = configureManualFallback();
    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_WITH_STABILITY),
              StatusCode::OK);
    const auto unavailable = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(unavailable.valid);
    EXPECT_DOUBLE_EQ(unavailable.elevator, safe.elevator);
    EXPECT_DOUBLE_EQ(fcc_->getIntegratedControlOutput().autopilot_contribution, 0.0);

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.2;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    const auto augmented = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(augmented.valid);
    EXPECT_DOUBLE_EQ(augmented.elevator, sample.commands.elevator + 0.3 * vote.elevator);
    EXPECT_DOUBLE_EQ(augmented.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(augmented.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(augmented.throttle, safe.throttle);

    ASSERT_EQ(fcc_->setPilotOverrideState(false, true, 1.0), StatusCode::OK);
    const auto manual = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(manual.valid);
    EXPECT_DOUBLE_EQ(manual.elevator, sample.commands.elevator);
    EXPECT_DOUBLE_EQ(manual.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(fcc_->getIntegratedControlOutput().autopilot_contribution, 0.0);
}

TEST_F(FCCPilotInputIntegrationTest, GracefulTransferUsesSafeFallbackForMissingAxes) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    const auto vote = getVotedReference();
    ASSERT_TRUE(vote.valid);

    const auto safe = configureManualFallback();

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.2;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, true, 0.4), StatusCode::OK);

    const auto integrated = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(integrated.valid);
    const auto output = fcc_->getIntegratedControlOutput();
    EXPECT_EQ(output.mode_used, PilotInputIntegrationMode::BLENDED);
    EXPECT_DOUBLE_EQ(output.pilot_contribution, 0.4);
    EXPECT_DOUBLE_EQ(output.autopilot_contribution, 0.6);
    EXPECT_DOUBLE_EQ(integrated.elevator, 0.4 * sample.commands.elevator + 0.6 * vote.elevator);
    EXPECT_DOUBLE_EQ(integrated.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(integrated.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(integrated.throttle, safe.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, AuthorityLossInvalidatesIntegratedCommandSnapshot) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_TRUE(getVotedReference().valid);
    ASSERT_EQ(fcc_->setPilotInputs(createPilotInputs(0.2, -0.1, 0.05, 0.6)), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::AUTOPILOT_ONLY),
              StatusCode::OK);

    ASSERT_TRUE(fcc_->integrateControlInputs(AircraftState{}).valid);
    ASSERT_TRUE(fcc_->getIntegratedControlOutput().commands.valid);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);

    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_TRUE(fcc_->integrateControlInputs(AircraftState{}).valid);
    ASSERT_TRUE(fcc_->getIntegratedControlOutput().commands.valid);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);
}

TEST_F(FCCPilotInputIntegrationTest, ZeroWeightOverrideSnapshotExpiresWithPilotInput) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    using namespace std::chrono_literals;
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_TRUE(getVotedReference().valid);
    ASSERT_EQ(fcc_->setPilotInputs(createPilotInputs(-0.2, 0.1, 0.05, 0.7)), StatusCode::OK);
    const auto input_time = fcc_->getPilotInputState().last_input_time;
    ASSERT_EQ(fcc_->setPilotOverrideState(true, true, 0.0), StatusCode::OK);

    const auto integrated = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(integrated.valid);
    const auto output = fcc_->getIntegratedControlOutput();
    ASSERT_TRUE(output.commands.valid);
    EXPECT_EQ(output.mode_used, PilotInputIntegrationMode::BLENDED);
    EXPECT_DOUBLE_EQ(output.pilot_contribution, 0.0);
    EXPECT_DOUBLE_EQ(output.autopilot_contribution, 1.0);

    std::this_thread::sleep_until(input_time + 501ms);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);
}

TEST_F(FCCPilotInputIntegrationTest, DirectorAuthorityLossInvalidatesIntegratedSnapshot) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 FR-FCC-06 FR-AFDM-06");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    fcc_->setAFDMCommandInterface(link);
    ASSERT_EQ(director.processInputs(createValidSensorData().state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::ALTITUDE_HOLD, director.getCurrentState()), StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!fcc_->getIntegratedControlOutput().commands.valid &&
           std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(fcc_->getIntegratedControlOutput().commands.valid);
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);

    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_FALSE(fcc_->integrateControlInputs(AircraftState{}).valid);
    EXPECT_FALSE(fcc_->getIntegratedControlOutput().commands.valid);
}

TEST_F(FCCPilotInputIntegrationTest, ManualDeliveryExpiresWithItsPilotInput) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    using namespace std::chrono_literals;
    ASSERT_EQ(fcc_->setAutopilotCommands(ControlCommands{}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_TRUE(getVotedReference().valid);

    const auto input_time = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands = createPilotInputs(-0.2, 0.1, 0.05, 0.7);
    sample.commands.valid = true;
    sample.received_at.fill(input_time);
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    auto sensor = createValidSensorData();
    ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto input_expiry = input_time + 500ms;
    while (std::chrono::steady_clock::now() < input_expiry - 50ms) {
        sensor.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
        std::this_thread::sleep_for(2ms);
    }

    FCCActuatorDelivery delivery;
    while (std::chrono::steady_clock::now() < input_expiry) {
        sensor.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
        delivery = fcc_->getActuatorDelivery();
        const auto output = fcc_->getIntegratedControlOutput();
        if (delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            output.commands.valid && output.pilot_contribution == 1.0 &&
            delivery.accepted_at >= input_expiry - 50ms) {
            break;
        }
        std::this_thread::sleep_for(2ms);
    }
    ASSERT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    ASSERT_TRUE(fcc_->getIntegratedControlOutput().commands.valid);
    EXPECT_GE(delivery.accepted_at, input_expiry - 50ms);
    EXPECT_LT(delivery.accepted_at, input_expiry);
    EXPECT_EQ(delivery.valid_until, input_expiry);
}

TEST_F(FCCPilotInputIntegrationTest, PartialManualInputUsesConfiguredFallbackWithoutAVote) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    const auto safe = configureManualFallback();

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.25;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY),
              StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);

    const auto integrated = fcc_->integrateControlInputs(AircraftState{});
    ASSERT_TRUE(integrated.valid);
    EXPECT_DOUBLE_EQ(integrated.elevator, sample.commands.elevator);
    EXPECT_DOUBLE_EQ(integrated.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(integrated.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(integrated.throttle, safe.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, ManualOverrideRetainsSafeTargetsAtTheAgeLimit) {
    RecordProperty("requirements", "FR-FCC-06 SR-FCC-05");
    using namespace std::chrono_literals;
    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands = createPilotInputs(0.2, -0.3, 0.4, 0.8);
    sample.received_at = {now - 40ms, now - 39ms, TimePoint{}, now + 1ms};
    const auto safe = createPilotInputs(0.05, 0.02, 0.01, 0.4);
    EXPECT_EQ(PilotInputSample::retainCurrent(sample.commands, sample.received_at, now, 40.0, safe),
              now - 39ms);
    EXPECT_DOUBLE_EQ(sample.commands.elevator, safe.elevator);
    EXPECT_DOUBLE_EQ(sample.commands.aileron, -0.3);
    EXPECT_DOUBLE_EQ(sample.commands.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(sample.commands.throttle, safe.throttle);
}

/**
 * @test Verify autopilot commands can be set
 * @requirement FR-FCC-05, FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, SetAutopilotCommands_BasicFunctionality) {
    ControlCommands ap_commands = createAutopilotCommands(0.05, 0.0, 0.0, 0.65);

    StatusCode status = fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(status, StatusCode::OK);

    EXPECT_EQ(fcc_->getMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(FCCPilotInputIntegrationTest, DirectAFDMGuidanceNeverPublishesSurfaces) {
    RecordProperty("requirements", "FR-FCC-05");
    auto afdm_commands = createAutopilotCommands(0.25, -0.15, 0.05, 0.7);
    afdm_commands.valid = true;

    ASSERT_EQ(fcc_->setAutopilotCommands(afdm_commands, AutopilotMode::HEADING_HOLD),
              StatusCode::OK);

    EXPECT_EQ(fcc_->getMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(fcc_->getAutopilotCommands().valid);
    EXPECT_FALSE(fcc_->integrateControlInputs(AircraftState{}).valid);
    const ControlCommands output = fcc_->getControlCommands();
    EXPECT_FALSE(output.valid);
    EXPECT_DOUBLE_EQ(output.elevator, 0.0);
    EXPECT_DOUBLE_EQ(output.aileron, 0.0);
    EXPECT_DOUBLE_EQ(output.rudder, 0.0);
    EXPECT_DOUBLE_EQ(output.throttle, 0.0);
}

TEST_F(FCCPilotInputIntegrationTest, FCCVoteCannotBeReplacedByDirectCommands) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05");
    ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);

    const ControlCommands afdm_commands = createAutopilotCommands(0.75, 0.4, 0.2, 0.8);
    ASSERT_EQ(fcc_->setAutopilotCommands(afdm_commands, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    EXPECT_EQ(fcc_->setControlCommands(afdm_commands), StatusCode::ERROR_ACCESS_DENIED);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!fcc_->getControlCommands().valid && std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
    const auto voted = fcc_->getAutopilotCommands();
    ASSERT_TRUE(voted.valid);
    ASSERT_EQ(fcc_->setAutopilotCommands(afdm_commands, AutopilotMode::HEADING_HOLD),
              StatusCode::OK);
    const ControlCommands output = fcc_->getControlCommands();
    EXPECT_TRUE(output.valid);
    EXPECT_DOUBLE_EQ(output.elevator, voted.elevator);
    EXPECT_DOUBLE_EQ(output.aileron, voted.aileron);
    EXPECT_DOUBLE_EQ(output.rudder, voted.rudder);
    EXPECT_DOUBLE_EQ(output.throttle, voted.throttle);
    EXPECT_NE(output.elevator, afdm_commands.elevator);
    EXPECT_NE(output.aileron, afdm_commands.aileron);
    EXPECT_NE(output.rudder, afdm_commands.rudder);
    EXPECT_NE(output.throttle, afdm_commands.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, SlowIntegrationProducerInputIsHeldByFccLoop) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 PR-FCC-01");
    using namespace std::chrono_literals;
    const auto safe = configureManualFallback();

    const SensorData sensor_data = createValidSensorData();
    ASSERT_EQ(fcc_->updateSensorData(sensor_data), StatusCode::OK);

    const ControlCommands pilot_inputs = createPilotInputs(-0.25, 0.12, 0.04, 0.72);
    ASSERT_EQ(fcc_->setPilotInputs(pilot_inputs), StatusCode::OK);
    ASSERT_EQ(fcc_->setAutopilotCommands(
                  createAutopilotCommands(0.0, 0.0, 0.0, 0.0),
                  AutopilotMode::NONE),
              StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY),
              StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    std::atomic<bool> sensor_feed_active{true};
    std::atomic<bool> sensor_feed_failed{false};
    std::thread sensor_feed([this, sensor_data, &sensor_feed_active, &sensor_feed_failed]() {
        while (sensor_feed_active.load(std::memory_order_acquire)) {
            SensorData current_sensor_data = sensor_data;
            current_sensor_data.timestamp = current_sensor_data.state.timestamp =
                std::chrono::steady_clock::now();
            if (fcc_->updateSensorData(current_sensor_data) != StatusCode::OK) {
                sensor_feed_failed.store(true, std::memory_order_release);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    const ControlCommands first_output = fcc_->getControlCommands();

    std::this_thread::sleep_for(std::chrono::milliseconds(220));
    const ControlCommands held_output = fcc_->getControlCommands();

    EXPECT_NEAR(first_output.elevator, pilot_inputs.elevator, 1e-6);
    EXPECT_NEAR(first_output.aileron, pilot_inputs.aileron, 1e-6);
    EXPECT_NEAR(held_output.elevator, pilot_inputs.elevator, 1e-6);
    EXPECT_NEAR(held_output.aileron, pilot_inputs.aileron, 1e-6);

    const auto received = fcc_->getPilotInputState().last_input_time;
    std::this_thread::sleep_until(received + 500ms);
    const auto deadline = received + 1s;
    while (std::chrono::steady_clock::now() < deadline &&
           !fcc_->getIntegratedControlOutput().commands.valid) {
        std::this_thread::sleep_for(2ms);
    }
    const auto fallback = fcc_->getIntegratedControlOutput();
    EXPECT_TRUE(fallback.commands.valid);
    EXPECT_EQ(fallback.pilot_contribution, 0.0);
    EXPECT_EQ(fallback.autopilot_contribution, 0.0);
    EXPECT_EQ(fallback.mode_used, PilotInputIntegrationMode::PILOT_ONLY);
    EXPECT_DOUBLE_EQ(fallback.commands.elevator, safe.elevator);
    EXPECT_DOUBLE_EQ(fallback.commands.aileron, safe.aileron);
    EXPECT_DOUBLE_EQ(fallback.commands.rudder, safe.rudder);
    EXPECT_DOUBLE_EQ(fallback.commands.throttle, safe.throttle);
    const auto metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_DOUBLE_EQ(metrics.at("pilot_weight"), 0.0);
    EXPECT_DOUBLE_EQ(metrics.at("autopilot_weight"), 0.0);
    EXPECT_EQ(fcc_->getPilotInputState().last_input_time, received);
    EXPECT_FALSE(fcc_->validatePilotInputTiming());
    EXPECT_EQ(fcc_->getActuatorDelivery().source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_FALSE(fcc_->isInSafeState());

    sensor_feed_active.store(false, std::memory_order_release);
    sensor_feed.join();
    EXPECT_FALSE(sensor_feed_failed.load(std::memory_order_acquire));
}

TEST_F(FCCPilotInputIntegrationTest, ManualInputLossWithoutVoteDoesNotCreateControl) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06");
    FlightControlComputer uninitialized_fcc(50.0);

    const auto integrated = uninitialized_fcc.integrateControlInputs(AircraftState{});
    EXPECT_FALSE(integrated.valid);

    const auto output = uninitialized_fcc.getIntegratedControlOutput();
    EXPECT_FALSE(output.commands.valid);
    EXPECT_EQ(output.mode_used, PilotInputIntegrationMode::PILOT_ONLY);
    EXPECT_DOUBLE_EQ(output.pilot_contribution, 0.0);
    EXPECT_DOUBLE_EQ(output.autopilot_contribution, 0.0);
}

TEST_F(FCCPilotInputIntegrationTest, PilotInputRateLimiting_IsApplied) {
    ASSERT_EQ(fcc_->setPilotInputs(createPilotInputs(0.0, 0.0, 0.0, 0.0)),
              StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    ASSERT_EQ(fcc_->setPilotInputs(createPilotInputs(1.0, -1.0, 1.0, 1.0)),
              StatusCode::OK);

    const PilotInputState state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.inputs_valid);
    EXPECT_TRUE(fcc_->getPilotInputIntegrationMetrics()["rate_limited_applied"] > 0.5);
    EXPECT_GT(state.processed_inputs.elevator, 0.0);
    EXPECT_LT(state.processed_inputs.elevator, 1.0);
    EXPECT_LT(state.processed_inputs.aileron, 0.0);
    EXPECT_GT(state.processed_inputs.aileron, -1.0);
    EXPECT_GT(state.processed_inputs.rudder, 0.0);
    EXPECT_LT(state.processed_inputs.rudder, 1.0);
    EXPECT_GT(state.processed_inputs.throttle, 0.0);
    EXPECT_LT(state.processed_inputs.throttle, 1.0);

    ASSERT_EQ(fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY),
              StatusCode::OK);
    const ControlCommands result = fcc_->integrateControlInputs(AircraftState{});
    const IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_TRUE(output.rate_limited_applied);
    EXPECT_EQ(result.elevator, state.processed_inputs.elevator);
    EXPECT_EQ(result.aileron, state.processed_inputs.aileron);
    EXPECT_EQ(result.rudder, state.processed_inputs.rudder);
}

// =============================================================================
// FR-FCC-06: Integration Mode Tests
// =============================================================================

TEST_F(FCCPilotInputIntegrationTest, DisengagedSimulationLimitsTheFirstManualAileronStep) {
    RecordProperty("requirements", "FR-FCC-06 FR-FCC-07");
    using namespace std::chrono_literals;
    aircraft_config_.control_surfaces.aileron.max_rate_deg_per_sec = 10.0;
    ASSERT_EQ(fcc_->setAircraftConfiguration(aircraft_config_), StatusCode::OK);
    SafeStateBehavior fallback;
    fallback.commands.elevator_deg = 0.125 * aircraft_config_.control_surfaces.elevator.coefficient_deg;
    fcc_->configureSafeStateBehavior(fallback);
    ASSERT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    auto sensor = createValidSensorData();
    sensor.state.attitude.roll = 5.0;
    ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.aileron = 0.4;
    sample.commands.elevator = -0.7;
    sample.received_at[PilotInputSample::AILERON] = now;
    sample.received_at[PilotInputSample::ELEVATOR] = now - 500ms;
    ASSERT_EQ(fcc_->setPilotInputSample(sample), StatusCode::OK);

    const auto manual = fcc_->evaluateSimulationCommands();
    ASSERT_TRUE(manual.valid);
    CrossChannelData channel;
    ASSERT_TRUE(fcc_->getRedundancyManager()->getChannelCrossChannelData(0, channel));
    EXPECT_LT(channel.commands.aileron, 0.0);
    EXPECT_DOUBLE_EQ(manual.aileron, 0.4);
    EXPECT_DOUBLE_EQ(manual.elevator, 0.125);
    EXPECT_NE(manual.elevator, channel.commands.elevator);
    EXPECT_DOUBLE_EQ(fcc_->getIntegratedControlOutput().pilot_contribution, 1.0);
    EXPECT_DOUBLE_EQ(fcc_->getIntegratedControlOutput().autopilot_contribution, 0.0);
    EXPECT_FALSE(fcc_->getControlCommands().valid);

    auto* mixer = fcc_->getControlSurfaceMixer();
    ASSERT_NE(mixer, nullptr);
    const auto first = mixer->mix(manual, sensor.state, 0.02);
    EXPECT_DOUBLE_EQ(first.aileron_left, -0.2);
    EXPECT_DOUBLE_EQ(first.aileron_right, 0.2);
}

TEST_F(FCCPilotInputIntegrationTest, DirectorDisconnectDeliversPilotCommandsWithoutOverride) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 FR-FCC-06 IR-FCC-03 SR-FCC-02");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    fcc_->setAFDMCommandInterface(link);
    ASSERT_EQ(director.processInputs(createValidSensorData().state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::ALTITUDE_HOLD, director.getCurrentState()), StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc_->getMode(), AutopilotMode::ALTITUDE_HOLD);

    auto pilot = createPilotInputs(-0.2, 0.4, 0.05, 0.7);
    pilot.valid = true;
    ASSERT_EQ(fcc_->setPilotInputs(pilot), StatusCode::OK);
    ASSERT_EQ(director.disengageAutopilot(), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::NONE, director.getCurrentState()), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(false, false, 0.0), StatusCode::OK);
    auto sensor = createValidSensorData();
    sensor.state.attitude.roll = 5.0;
    ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    auto delivery = fcc_->getActuatorDelivery();
    while (delivery.source == FCCActuatorSource::NONE && std::chrono::steady_clock::now() < deadline) {
        sensor.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc_->updateSensorData(sensor), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        delivery = fcc_->getActuatorDelivery();
    }
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);
    ASSERT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    ASSERT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_EQ(delivery.channel_mask, 3U);
    const auto vote = fcc_->getAutopilotCommands();
    ASSERT_TRUE(vote.valid);
    EXPECT_LT(vote.aileron, 0.0);
    const auto integrated = fcc_->getIntegratedControlOutput();
    EXPECT_EQ(integrated.mode_used, PilotInputIntegrationMode::PILOT_ONLY);
    EXPECT_DOUBLE_EQ(integrated.pilot_contribution, 1.0);
    EXPECT_DOUBLE_EQ(integrated.autopilot_contribution, 0.0);
    EXPECT_NE(fcc_->generatePilotInputIntegrationReport().find("Current Mode: PILOT_ONLY"), std::string::npos);
    const auto delivered = fcc_->getControlCommands();
    ASSERT_TRUE(delivered.valid);
    EXPECT_DOUBLE_EQ(delivered.elevator, pilot.elevator);
    EXPECT_DOUBLE_EQ(delivered.aileron, pilot.aileron);
    EXPECT_DOUBLE_EQ(delivered.rudder, pilot.rudder);
    EXPECT_DOUBLE_EQ(delivered.throttle, pilot.throttle);
}

TEST_F(FCCPilotInputIntegrationTest, DisconnectSuspendsConfiguredBlendUntilEngagement) {
    RecordProperty("requirements", "FR-FCC-06");
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto vote = getVotedReference();
    auto pilot = createPilotInputs(-0.2, 0.4, 0.05, 0.7);
    pilot.valid = true;
    ASSERT_EQ(fcc_->setPilotInputs(pilot), StatusCode::OK);

    for (auto mode : {PilotInputIntegrationMode::AUTOPILOT_ONLY,
                      PilotInputIntegrationMode::AUTOPILOT_WITH_CWS,
                      PilotInputIntegrationMode::PILOT_WITH_STABILITY,
                      PilotInputIntegrationMode::BLENDED}) {
        SCOPED_TRACE(static_cast<int>(mode));
        if (mode == PilotInputIntegrationMode::BLENDED) {
            ASSERT_EQ(fcc_->setPilotOverrideState(false, true, 0.25), StatusCode::OK);
        } else {
            ASSERT_EQ(fcc_->setPilotInputIntegrationMode(mode), StatusCode::OK);
        }
        const auto engaged = fcc_->integrateControlInputs(AircraftState{});
        ASSERT_TRUE(engaged.valid);
        ASSERT_EQ(fcc_->setMode(AutopilotMode::NONE), StatusCode::OK);
        const auto manual = fcc_->integrateControlInputs(AircraftState{});
        ASSERT_TRUE(manual.valid);
        EXPECT_DOUBLE_EQ(manual.elevator, pilot.elevator);
        EXPECT_DOUBLE_EQ(manual.aileron, pilot.aileron);
        EXPECT_EQ(fcc_->getIntegratedControlOutput().mode_used, PilotInputIntegrationMode::PILOT_ONLY);
        EXPECT_DOUBLE_EQ(fcc_->getAutopilotCommands().elevator, vote.elevator);

        ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
        const auto resumed = fcc_->integrateControlInputs(AircraftState{});
        ASSERT_TRUE(resumed.valid);
        EXPECT_EQ(fcc_->getIntegratedControlOutput().mode_used, mode);
        EXPECT_DOUBLE_EQ(resumed.elevator, engaged.elevator);
        EXPECT_DOUBLE_EQ(resumed.aileron, engaged.aileron);
    }
}

/**
 * @test Verify autopilot-only integration mode
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, IntegrationMode_AutopilotOnly) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06");
    // Set up sensor data
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Set pilot inputs (should be ignored in this mode)
    ControlCommands pilot_inputs = createPilotInputs(-0.5, 0.3, 0.2, 0.8);
    fcc_->setPilotInputs(pilot_inputs);

    // Set autopilot commands
    ControlCommands ap_commands = createAutopilotCommands(0.1, 0.05, 0.0, 0.7);
    ASSERT_EQ(fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto voted = getVotedReference();

    // Set integration mode to autopilot only
    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::AUTOPILOT_ONLY);
    fcc_->setPilotOverrideState(false, false, 0.0);

    // Integrate commands
    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);
    ASSERT_TRUE(result.valid);
    EXPECT_DOUBLE_EQ(fcc_->getControlCommands().elevator, voted.elevator);

    // Verify autopilot commands are used exclusively
    IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_NEAR(output.autopilot_contribution, 1.0, 1e-6);
    EXPECT_NEAR(output.pilot_contribution, 0.0, 1e-6);

    // Result should match autopilot commands
    EXPECT_NEAR(result.elevator, voted.elevator, 1e-6);
    EXPECT_NEAR(result.aileron, voted.aileron, 1e-6);
    EXPECT_NEAR(result.rudder, voted.rudder, 1e-6);
}

/**
 * @test Verify pilot-only integration mode
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, IntegrationMode_PilotOnly) {
    // Set up sensor data
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Set pilot inputs
    ControlCommands pilot_inputs = createPilotInputs(-0.3, 0.15, 0.1, 0.75);
    fcc_->setPilotInputs(pilot_inputs);

    // Set autopilot commands (should be ignored in this mode)
    ControlCommands ap_commands = createAutopilotCommands(0.1, 0.05, 0.0, 0.7);
    fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD);

    // Set integration mode to pilot only
    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY);
    fcc_->setPilotOverrideState(true, false, 1.0);

    // Integrate commands
    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);

    // Verify pilot inputs are used exclusively
    IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_NEAR(output.pilot_contribution, 1.0, 1e-6);
    EXPECT_NEAR(output.autopilot_contribution, 0.0, 1e-6);

    // Result should match pilot inputs
    EXPECT_NEAR(result.elevator, pilot_inputs.elevator, 1e-6);
    EXPECT_NEAR(result.aileron, pilot_inputs.aileron, 1e-6);
    EXPECT_NEAR(result.rudder, pilot_inputs.rudder, 1e-6);
}

/**
 * @test Verify blended integration mode during transition
 * @requirement FR-FCC-06, FR-AFDM-05
 */
TEST_F(FCCPilotInputIntegrationTest, IntegrationMode_Blended) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06");
    // Set up sensor data
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Set pilot inputs
    ControlCommands pilot_inputs = createPilotInputs(-0.4, 0.2, 0.0, 0.8);
    fcc_->setPilotInputs(pilot_inputs);

    // Set autopilot commands
    ControlCommands ap_commands = createAutopilotCommands(0.2, -0.1, 0.0, 0.6);
    ASSERT_EQ(fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto voted = getVotedReference();

    // Set blended mode with 50% transition
    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::BLENDED);
    fcc_->setPilotOverrideState(false, true, 0.5);

    // Integrate commands
    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);
    ASSERT_TRUE(result.valid);
    EXPECT_DOUBLE_EQ(fcc_->getControlCommands().elevator, voted.elevator);

    // Verify blending weights
    IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_NEAR(output.pilot_contribution, 0.5, 1e-6);
    EXPECT_NEAR(output.autopilot_contribution, 0.5, 1e-6);

    // Result should be 50/50 blend
    double expected_elevator = 0.5 * pilot_inputs.elevator + 0.5 * voted.elevator;
    double expected_aileron = 0.5 * pilot_inputs.aileron + 0.5 * voted.aileron;

    EXPECT_NEAR(result.elevator, expected_elevator, 1e-6);
    EXPECT_NEAR(result.aileron, expected_aileron, 1e-6);
}

TEST_F(FCCPilotInputIntegrationTest, GracefulOverrideBlendsAfterDirectorDisengagesMode) {
    RecordProperty("requirements", "FR-FCC-06 FR-AFDM-06");
    AutopilotFlightDirector director(aircraft_config_);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.processInputs(createValidSensorData().state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10100.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc_->setMode(director.getCurrentState().current_mode), StatusCode::OK);
    const ControlCommands voted = getVotedReference();
    ControlCommands pilot = createPilotInputs(-0.3, 0.2, 0.1, 0.8);
    pilot.valid = true;
    ASSERT_EQ(director.processAdvancedPilotOverride(pilot, createValidSensorData().state),
              StatusCode::OK);
    ASSERT_EQ(director.getCurrentState().current_mode, AutopilotMode::NONE);
    ASSERT_EQ(fcc_->setMode(AutopilotMode::NONE), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    const auto transfer = director.getPilotOverrideTransitionState();
    ASSERT_TRUE(transfer.is_active);
    ASSERT_TRUE(transfer.transition_in_progress);
    const double pilot_weight = transfer.transition_progress;
    ASSERT_GT(pilot_weight, 0.0);
    ASSERT_LT(pilot_weight, 1.0);
    ASSERT_EQ(fcc_->setPilotInputs(pilot), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(transfer.is_active, transfer.transition_in_progress,
                                          pilot_weight), StatusCode::OK);

    const ControlCommands blended = fcc_->integrateControlInputs(AircraftState{});
    const IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    ASSERT_TRUE(blended.valid);
    EXPECT_EQ(output.mode_used, PilotInputIntegrationMode::BLENDED);
    EXPECT_DOUBLE_EQ(output.pilot_contribution, pilot_weight);
    EXPECT_DOUBLE_EQ(output.autopilot_contribution, 1.0 - pilot_weight);
    EXPECT_NEAR(blended.elevator,
                pilot_weight * pilot.elevator + (1.0 - pilot_weight) * voted.elevator, 1e-6);

    ASSERT_EQ(director.processPilotOverride(true), StatusCode::OK);
    const auto disconnect = director.getPilotOverrideTransitionState();
    EXPECT_TRUE(disconnect.is_active);
    EXPECT_FALSE(disconnect.transition_in_progress);
    EXPECT_DOUBLE_EQ(disconnect.transition_progress, 1.0);
}

/**
 * @test Verify gradual transition from autopilot to manual
 * @requirement FR-FCC-06, PR-AFDM-02
 */
TEST_F(FCCPilotInputIntegrationTest, GradualTransition_AutopilotToManual) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    ControlCommands pilot_inputs = createPilotInputs(-0.3, 0.1, 0.0, 0.75);
    fcc_->setPilotInputs(pilot_inputs);

    ControlCommands ap_commands = createAutopilotCommands(0.1, 0.0, 0.0, 0.7);
    fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD);

    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::BLENDED);

    // Simulate gradual transition
    for (double progress = 0.0; progress <= 1.0; progress += 0.1) {
        fcc_->setPilotOverrideState(progress > 0.9, progress < 1.0 && progress > 0.0, progress);
        ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);

        IntegratedControlOutput output = fcc_->getIntegratedControlOutput();

        // Verify weights track transition progress
        EXPECT_NEAR(output.pilot_contribution, progress, 0.01);
        EXPECT_NEAR(output.autopilot_contribution, 1.0 - progress, 0.01);
    }
}

// =============================================================================
// FR-FCC-07: Control Surface Limits Tests
// =============================================================================

/**
 * @test Verify control surface limits are enforced
 * @requirement FR-FCC-07
 */
TEST_F(FCCPilotInputIntegrationTest, ControlSurfaceLimits_EnforcedOnExcessiveInput) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Set excessive pilot inputs (exceeding limits)
    ControlCommands pilot_inputs = createPilotInputs(-1.5, 1.2, 1.5, 0.7);
    fcc_->setPilotInputs(pilot_inputs);

    fcc_->setAutopilotCommands(createAutopilotCommands(0, 0, 0, 0), AutopilotMode::NONE);
    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY);
    fcc_->setPilotOverrideState(true, false, 1.0);

    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);

    // Verify limits are enforced (normalized to ~0.83 for 25 deg limit)
    IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_TRUE(output.authority_limited_applied);

    // Commands should be clamped to limits
    EXPECT_LE(std::abs(result.elevator), 25.0 / 30.0 + 0.01);
    EXPECT_LE(std::abs(result.aileron), 20.0 / 30.0 + 0.01);
    EXPECT_LE(std::abs(result.rudder), 30.0 / 30.0 + 0.01);
    EXPECT_GE(result.throttle, 0.0);
    EXPECT_LE(result.throttle, 1.0);
}

/**
 * @test Verify throttle limits are enforced
 * @requirement FR-FCC-07
 */
TEST_F(FCCPilotInputIntegrationTest, ThrottleLimits_Enforced) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Test throttle below 0
    ControlCommands pilot_inputs = createPilotInputs(0.0, 0.0, 0.0, -0.5);
    fcc_->setPilotInputs(pilot_inputs);
    fcc_->setAutopilotCommands(createAutopilotCommands(0, 0, 0, 0), AutopilotMode::NONE);
    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY);
    fcc_->setPilotOverrideState(true, false, 1.0);

    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);
    EXPECT_GE(result.throttle, 0.0);

    // Test throttle above 1
    pilot_inputs = createPilotInputs(0.0, 0.0, 0.0, 1.5);
    fcc_->setPilotInputs(pilot_inputs);
    result = fcc_->integrateControlInputs(sensor_data.state);
    EXPECT_LE(result.throttle, 1.0);
}

// =============================================================================
// Pilot Override State Tests
// =============================================================================

/**
 * @test Verify override state is properly tracked
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, OverrideState_ProperlyTracked) {
    // Initial state should be no override
    PilotInputState state = fcc_->getPilotInputState();
    EXPECT_FALSE(state.override_active);
    EXPECT_FALSE(state.transition_in_progress);
    EXPECT_EQ(state.integration_mode, PilotInputIntegrationMode::AUTOPILOT_ONLY);

    // Set override active
    StatusCode status = fcc_->setPilotOverrideState(true, false, 1.0);
    EXPECT_EQ(status, StatusCode::OK);

    state = fcc_->getPilotInputState();
    EXPECT_TRUE(state.override_active);
    EXPECT_FALSE(state.transition_in_progress);
    EXPECT_EQ(state.integration_mode, PilotInputIntegrationMode::PILOT_ONLY);

    // Set transition in progress
    status = fcc_->setPilotOverrideState(false, true, 0.5);
    EXPECT_EQ(status, StatusCode::OK);

    state = fcc_->getPilotInputState();
    EXPECT_FALSE(state.override_active);
    EXPECT_TRUE(state.transition_in_progress);
    EXPECT_EQ(state.integration_mode, PilotInputIntegrationMode::BLENDED);
}

TEST_F(FCCPilotInputIntegrationTest, OverrideTransitionAccounting) {
    auto metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_EQ(metrics["override_count"], 0.0);

    const auto initial_state = fcc_->getPilotInputState();
    EXPECT_EQ(initial_state.override_start_time,
              std::chrono::steady_clock::time_point{});

    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);

    auto active_state = fcc_->getPilotInputState();
    EXPECT_NE(active_state.override_start_time,
              std::chrono::steady_clock::time_point{});
    metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_EQ(metrics["override_count"], 1.0);

    ASSERT_EQ(fcc_->setPilotOverrideState(true, false, 1.0), StatusCode::OK);
    metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_EQ(metrics["override_count"], 1.0);

    ASSERT_EQ(fcc_->setPilotOverrideState(false, false, 0.0), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(false, true, 0.25), StatusCode::OK);
    ASSERT_EQ(fcc_->setPilotOverrideState(true, true, 0.5), StatusCode::OK);

    metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_EQ(metrics["override_count"], 2.0);
    EXPECT_EQ(metrics["transition_progress"], 0.5);
}

/**
 * @test Verify override callback is invoked on state change
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, OverrideCallback_InvokedOnStateChange) {
    bool callback_invoked = false;
    bool last_override_active = false;
    double last_transition_progress = 0.0;

    fcc_->setPilotOverrideCallback([&](bool active, double progress) {
        callback_invoked = true;
        last_override_active = active;
        last_transition_progress = progress;

        const auto state = fcc_->getPilotInputState();
        EXPECT_EQ(state.override_active, active);
        EXPECT_NEAR(state.transition_progress, progress, 1e-6);
    });

    // Trigger state change
    fcc_->setPilotOverrideState(true, false, 1.0);

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(last_override_active);
    EXPECT_NEAR(last_transition_progress, 1.0, 1e-6);
}

// =============================================================================
// Timing Compliance Tests
// =============================================================================

/**
 * @test Verify pilot input integration timing compliance
 * @requirement FR-FCC-06, PR-FCC-01
 */
TEST_F(FCCPilotInputIntegrationTest, TimingCompliance_WithinBudget) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    ControlCommands pilot_inputs = createPilotInputs(-0.2, 0.1, 0.05, 0.7);
    fcc_->setPilotInputs(pilot_inputs);

    ControlCommands ap_commands = createAutopilotCommands(0.1, 0.0, 0.0, 0.7);
    fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD);

    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::BLENDED);
    fcc_->setPilotOverrideState(false, true, 0.5);

    // Perform integration and check timing
    auto start = std::chrono::steady_clock::now();
    fcc_->integrateControlInputs(sensor_data.state);
    auto end = std::chrono::steady_clock::now();

    double integration_time_ms = std::chrono::duration<double, std::milli>(end - start).count();

    // Integration should complete within 2ms budget
    EXPECT_LT(integration_time_ms, 2.0);

    // Verify timing validation
    EXPECT_TRUE(fcc_->validatePilotInputTiming());
}

// =============================================================================
// Metrics and Reporting Tests
// =============================================================================

/**
 * @test Verify integration metrics are tracked
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, Metrics_ProperlyTracked) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Perform several integrations
    for (int i = 0; i < 5; ++i) {
        ControlCommands pilot_inputs = createPilotInputs(-0.1 * i, 0.05 * i, 0.0, 0.7);
        fcc_->setPilotInputs(pilot_inputs);

        ControlCommands ap_commands = createAutopilotCommands(0.1, 0.0, 0.0, 0.7);
        fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD);

        fcc_->integrateControlInputs(sensor_data.state);
    }

    auto metrics = fcc_->getPilotInputIntegrationMetrics();

    // Verify key metrics are tracked
    EXPECT_GT(metrics["pilot_input_updates"], 0.0);
    EXPECT_GT(metrics["autopilot_command_updates"], 0.0);
    EXPECT_GT(metrics["integration_count"], 0.0);
}

/**
 * @test Verify compliance report generation
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, ComplianceReport_Generated) {
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    fcc_->setPilotInputs(createPilotInputs(-0.2, 0.1, 0.0, 0.7));
    fcc_->setAutopilotCommands(createAutopilotCommands(0.1, 0.0, 0.0, 0.7), AutopilotMode::ALTITUDE_HOLD);
    fcc_->integrateControlInputs(sensor_data.state);

    std::string report = fcc_->generatePilotInputIntegrationReport();

    // Verify report contains key sections
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("FR-FCC-06"), std::string::npos);
    EXPECT_NE(report.find("INTEGRATION MODE STATUS"), std::string::npos);
    EXPECT_NE(report.find("TIMING COMPLIANCE"), std::string::npos);
    EXPECT_NE(report.find("CONTROL SURFACE LIMITS"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE STATUS"), std::string::npos);
}

// =============================================================================
// Control Wheel Steering (CWS) Mode Tests
// =============================================================================

/**
 * @test Verify CWS mode adds pilot inputs to autopilot commands
 * @requirement FR-FCC-06
 */
TEST_F(FCCPilotInputIntegrationTest, CWSMode_AdditiveBlending) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06");
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    ControlCommands pilot_inputs = createPilotInputs(-0.1, 0.05, 0.0, 0.0);
    fcc_->setPilotInputs(pilot_inputs);

    ControlCommands ap_commands = createAutopilotCommands(0.2, 0.1, 0.0, 0.7);
    ASSERT_EQ(fcc_->setAutopilotCommands(ap_commands, AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto voted = getVotedReference();

    fcc_->setPilotInputIntegrationMode(PilotInputIntegrationMode::AUTOPILOT_WITH_CWS);
    fcc_->setPilotOverrideState(false, false, 0.0);

    ControlCommands result = fcc_->integrateControlInputs(sensor_data.state);
    ASSERT_TRUE(result.valid);
    EXPECT_DOUBLE_EQ(fcc_->getControlCommands().elevator, voted.elevator);

    // In CWS mode, pilot inputs are additive (with weight factor)
    // Autopilot contribution should be full
    IntegratedControlOutput output = fcc_->getIntegratedControlOutput();
    EXPECT_NEAR(output.autopilot_contribution, 1.0, 1e-6);

    // Result should include both AP commands and weighted pilot inputs
    // Elevator should be ap.elevator + pilot.elevator * 0.5
    double expected_elevator = voted.elevator + pilot_inputs.elevator * 0.5;
    EXPECT_NEAR(result.elevator, expected_elevator, 1e-6);
}

// =============================================================================
// DO-178C Certification Evidence Tests
// =============================================================================

/**
 * @test Generate DO-178C certification evidence for FR-FCC-06
 * @requirement FR-FCC-06, CR-SW-03
 */
TEST_F(FCCPilotInputIntegrationTest, DO178C_CertificationEvidence) {
    // Perform representative operations
    SensorData sensor_data = createValidSensorData();
    fcc_->updateSensorData(sensor_data);

    // Test all integration modes
    for (auto mode : {PilotInputIntegrationMode::AUTOPILOT_ONLY,
                     PilotInputIntegrationMode::PILOT_ONLY,
                     PilotInputIntegrationMode::BLENDED,
                     PilotInputIntegrationMode::AUTOPILOT_WITH_CWS,
                     PilotInputIntegrationMode::PILOT_WITH_STABILITY}) {

        fcc_->setPilotInputIntegrationMode(mode);
        fcc_->setPilotInputs(createPilotInputs(-0.2, 0.1, 0.0, 0.7));
        fcc_->setAutopilotCommands(createAutopilotCommands(0.1, 0.0, 0.0, 0.7),
                                   AutopilotMode::ALTITUDE_HOLD);
        fcc_->integrateControlInputs(sensor_data.state);

        PilotInputState state = fcc_->getPilotInputState();
        EXPECT_EQ(state.integration_mode, mode);
    }

    // Generate compliance report
    std::string report = fcc_->generatePilotInputIntegrationReport();
    EXPECT_NE(report.find("PASS"), std::string::npos);

    // Verify metrics for certification
    auto metrics = fcc_->getPilotInputIntegrationMetrics();
    EXPECT_EQ(metrics["timing_violations"], 0.0);
}

} // namespace test
} // namespace ap
