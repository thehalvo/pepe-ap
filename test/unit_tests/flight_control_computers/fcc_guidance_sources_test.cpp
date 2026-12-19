#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director_test_support.h"
#include "emergency_descent_system.h"
#include "fcc_memory_protection_test_support.h"
#include "redundancy_manager.h"
#include "speed_intervention_autopilot_integration.h"
#include "test_utils.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <poll.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace ap {
namespace test {
namespace {

class FCCGuidanceSourcesTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(director->initialize(), StatusCode::OK);
        ASSERT_EQ(link->initialize(), StatusCode::OK);
        ASSERT_EQ(director->setFCCCommandInterface(link), StatusCode::OK);
        fcc->setAFDMCommandInterface(link);
        state.flight_phase = FlightPhase::DESCENT;
        state.vertical_speed = -500.0;
        state.heading = state.attitude.yaw;
        ASSERT_EQ(submitCurrentAircraftState(*director, state), StatusCode::OK);
    }

    const AircraftConfiguration config = TestUtils::createTestAircraftConfiguration();
    AircraftState state = TestUtils::createTestAircraftState();
    std::shared_ptr<FlightControlComputer> fcc = std::make_shared<FlightControlComputer>(50.0);
    std::shared_ptr<AutopilotFlightDirector> director =
        std::make_shared<AutopilotFlightDirector>(config);
    std::shared_ptr<AFDMFCCCommandInterface> link = std::make_shared<AFDMFCCCommandInterface>();
};

TEST_F(FCCGuidanceSourcesTest, SpeedSelectionChangesTheDirectorTargetWithoutWritingSurfaces) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03 IR-AFDM-02");
    std::shared_ptr<SpeedInterventionSystem> speed = createSpeedInterventionSystem(config, nullptr);
    SpeedInterventionAutopilotIntegration integration(speed, director.get(), fcc.get());
    ASSERT_EQ(integration.initialize(), StatusCode::OK);
    ASSERT_EQ(integration.enableSpeedMode(SpeedAutopilotMode::SPEED_SELECT, 240.0), StatusCode::OK);
    ASSERT_EQ(integration.update(state, 0.02), StatusCode::OK);

    const auto target = director->getModeTargetInfo(AutopilotMode::SPEED);
    EXPECT_DOUBLE_EQ(target.value, 240.0);
    EXPECT_EQ(target.source, ModeTargetSource::SYSTEM);
    ASSERT_EQ(director->publishCommandToFCC({}, director->getActiveMode()), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.target_airspeed_kts, 240.0);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID, 0U);
    EXPECT_FALSE(fcc->getControlCommands().valid);
}

TEST_F(FCCGuidanceSourcesTest, SpeedSelectionRejectsAnUnconnectedDirector) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    AutopilotFlightDirector other(config);
    std::shared_ptr<SpeedInterventionSystem> speed = createSpeedInterventionSystem(config, nullptr);
    SpeedInterventionAutopilotIntegration integration(speed, &other, fcc.get());
    ASSERT_EQ(integration.initialize(), StatusCode::OK);
    ASSERT_EQ(integration.enableSpeedMode(SpeedAutopilotMode::SPEED_SELECT, 240.0), StatusCode::OK);
    EXPECT_EQ(integration.update(state, 0.02), StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(link->getStatistics().published_messages, 0U);
    EXPECT_FALSE(fcc->getControlCommands().valid);
}

TEST_F(FCCGuidanceSourcesTest, IndependentDirectorProcessPublishesModesToTheFCC) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03 IR-AFDM-02");
    ASSERT_EQ(director->setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc->setAFDMCommandInterface(nullptr);

    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver),
              StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    fcc->setAFDMCommandInterface(receiver);
    EXPECT_EQ(publisher->publish({}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(receiver->publish({}, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_ACCESS_DENIED);

    int publisher_descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(true, publisher_descriptor),
              StatusCode::OK);
    int result_pipe[2] = {-1, -1};
    int acknowledgement_pipe[2] = {-1, -1};
    ASSERT_EQ(pipe(result_pipe), 0);
    ASSERT_EQ(pipe(acknowledgement_pipe), 0);

    const pid_t child = fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        close(result_pipe[0]);
        close(acknowledgement_pipe[1]);
        receiver->closeTransportDescriptor();
        publisher->closeTransportDescriptor();

        std::shared_ptr<AFDMFCCCommandInterface> child_publisher;
        StatusCode child_result = AFDMFCCCommandInterface::adoptInheritedEndpoint(
            publisher_descriptor,
            AFDMFCCCommandInterface::EndpointRole::DIRECTOR_PUBLISHER,
            child_publisher,
            AFDMFCCCommandInterface::Config{});
        close(publisher_descriptor);
        if (child_result == StatusCode::OK) {
            child_result = child_publisher->initialize();
        }

        AutopilotFlightDirector child_director(config);
        if (child_result == StatusCode::OK) child_result = child_director.initialize();
        if (child_result == StatusCode::OK) {
            child_result = child_director.setFCCCommandInterface(child_publisher);
        }
        if (child_result == StatusCode::OK) {
            child_result = submitCurrentAircraftState(child_director, state);
            if (child_result == StatusCode::OK) {
                child_result = child_director.setModeTarget(
                    AutopilotMode::ALTITUDE_HOLD, 12000.0);
            }
            if (child_result == StatusCode::OK) {
                child_result = child_director.engageMode(AutopilotMode::ALTITUDE_HOLD);
            }
            const AutopilotState command_state = child_director.getCurrentState();
            ControlCommands commands;
            commands.pitch = 2.5;
            if (child_result == StatusCode::OK) {
                child_result = child_director.publishCommandToFCC(
                    commands, AutopilotMode::ALTITUDE_HOLD, command_state);
            }
        }

        const int result_value = static_cast<int>(child_result);
        if (write(result_pipe[1], &result_value, sizeof(result_value)) !=
            static_cast<ssize_t>(sizeof(result_value))) {
            _exit(2);
        }
        if (child_result == StatusCode::OK) {
            pollfd acknowledgement{};
            acknowledgement.fd = acknowledgement_pipe[0];
            acknowledgement.events = POLLIN;
            if (poll(&acknowledgement, 1U, 2000) <= 0) _exit(3);
            uint8_t value = 0U;
            if (read(acknowledgement_pipe[0], &value, sizeof(value)) != 1) _exit(4);
        }
        child_director.setFCCCommandInterface(nullptr);
        if (child_publisher) child_publisher->shutdown();
        _exit(child_result == StatusCode::OK ? 0 : 1);
    }

    close(result_pipe[1]);
    close(acknowledgement_pipe[0]);
    close(publisher_descriptor);
    ASSERT_EQ(publisher->closeTransportDescriptor(), StatusCode::OK);
    int child_result_value = -1;
    ASSERT_EQ(read(result_pipe[0], &child_result_value, sizeof(child_result_value)),
              static_cast<ssize_t>(sizeof(child_result_value)));
    ASSERT_EQ(static_cast<StatusCode>(child_result_value), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(fcc->getAutopilotPitchGuidance(), 2.5);

    const uint8_t acknowledgement = 1U;
    ASSERT_EQ(write(acknowledgement_pipe[1], &acknowledgement, sizeof(acknowledgement)), 1);
    close(result_pipe[0]);
    close(acknowledgement_pipe[1]);
    int child_status = 0;
    ASSERT_EQ(waitpid(child, &child_status, 0), child);
    ASSERT_TRUE(WIFEXITED(child_status));
    EXPECT_EQ(WEXITSTATUS(child_status), 0);
    const StatusCode revoked_status = fcc->processAFDMCommandInterface();
    EXPECT_TRUE(revoked_status == StatusCode::ERROR_ACCESS_DENIED ||
                revoked_status == StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
}

TEST_F(FCCGuidanceSourcesTest, TransportBankPermitExpiresAtTheDirectorSelectionDeadline) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 IR-FCC-03");
    ASSERT_EQ(director->setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc->setAFDMCommandInterface(nullptr);

    AFDMFCCCommandInterface::Config transport_config;
    transport_config.max_command_age = std::chrono::milliseconds(50);
    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                  publisher, receiver, transport_config), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    ASSERT_EQ(director->setFCCCommandInterface(publisher), StatusCode::OK);
    fcc->setAFDMCommandInterface(receiver);

    SensorData sample;
    sample.state = state;
    sample.state.heading = sample.state.attitude.yaw;
    sample.airspeed_knots = sample.state.airspeed;
    sample.altitude_ft = sample.state.altitude;
    sample.attitude = sample.state.attitude;
    sample.aoa_deg = sample.state.angle_of_attack;
    sample.airspeed_valid = true;
    sample.altitude_valid = true;
    sample.attitude_valid = true;
    sample.aoa_valid = true;
    sample.rates_valid = true;
    sample.timestamp = std::chrono::steady_clock::now();
    sample.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sample.state.origin = sample.origin;
    sample.state.timestamp = sample.timestamp;
    sample.state.sensor_validity_flags = 0x3FU;
    sample.state.sensor_status.aoa_primary_valid = true;
    sample.state.sensor_status.any_aoa_valid = true;
    sample.state.sensor_status.airspeed_primary_valid = true;
    sample.state.sensor_status.any_airspeed_valid = true;
    sample.state.track = sample.state.heading;
    sample.state.track_valid = true;
    sample.fusion_metadata.valid = true;
    sample.fusion_metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sample.fusion_metadata.fusion_time = sample.timestamp;
    ASSERT_EQ(fcc->updateSensorData(sample), StatusCode::OK);

    sample.state.flight_phase = FlightPhase::DESCENT;
    sample.state.timestamp = sample.timestamp;
    ASSERT_EQ(director->processInputs(sample.state, {}), StatusCode::OK);
    ASSERT_EQ(director->engageMode(AutopilotMode::DESCENT), StatusCode::OK);
    ASSERT_EQ(director->setEmergencyDescentBankTarget(20.0), StatusCode::OK);
    const AutopilotState command_state = director->getCurrentState();
    ASSERT_EQ(director->publishCommandToFCC(
                  {}, AutopilotMode::DESCENT, command_state), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(receiver->peek(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.guidance_commands.bank_angle_command, 20.0);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    const ControlCommands active_turn = fcc->evaluateSimulationCommands();
    ASSERT_TRUE(active_turn.valid);
    EXPECT_NE(active_turn.aileron, 0.0);

    std::this_thread::sleep_for(transport_config.max_command_age +
                                std::chrono::milliseconds(5));
    const ControlCommands expired_turn = fcc->evaluateSimulationCommands();
    ASSERT_TRUE(expired_turn.valid);
    EXPECT_DOUBLE_EQ(expired_turn.aileron, 0.0);
}

TEST_F(FCCGuidanceSourcesTest, EmergencyDescentPublishesGuidanceUntilDisengagement) {
    RecordProperty("requirements", "FR-FCC-05 FR-AFDM-03 FR-AFDM-06 IR-AFDM-02");
    EmergencyDescentConfig descent_config{};
    descent_config.target_altitude_ft = 10000.0;
    descent_config.max_descent_rate_fpm = 6000.0;
    descent_config.initial_turn_angle_deg = 45.0;
    descent_config.max_bank_angle_deg = 30.0;
    EmergencyDescentSystem descent(descent_config, fcc, director);
    ASSERT_EQ(descent.initialize(), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*director, state), StatusCode::OK);
    ASSERT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::OK);
    ASSERT_EQ(descent.update(state, {}, {}), StatusCode::OK);
    EXPECT_TRUE(descent.getStatus().systems_nominal);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_EQ(message.active_mode, static_cast<uint32_t>(AutopilotMode::DESCENT));
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll, descent_config.max_bank_angle_deg);
    EXPECT_DOUBLE_EQ(message.guidance_commands.bank_angle_command, descent_config.max_bank_angle_deg);
    EXPECT_LT(message.target_vertical_speed_fpm, 0.0);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::DESCENT);
    EXPECT_FALSE(fcc->getControlCommands().valid);
    SensorData sample{};
    sample.state = state;
    sample.state.heading = state.attitude.yaw;
    sample.airspeed_knots = state.airspeed;
    sample.altitude_ft = state.altitude;
    sample.attitude = state.attitude;
    sample.aoa_deg = state.angle_of_attack;
    sample.airspeed_valid = sample.altitude_valid = sample.attitude_valid = true;
    sample.aoa_valid = sample.rates_valid = true;
    sample.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc->updateSensorData(sample), StatusCode::OK);
    const auto turn = fcc->evaluateSimulationCommands();
    ASSERT_TRUE(turn.valid);
    EXPECT_GT(turn.aileron, 0.0);
    for (int channel : {0, 1}) {
        CrossChannelData vote;
        ASSERT_TRUE(fcc->getRedundancyManager()->getChannelCrossChannelData(channel, vote));
        ASSERT_TRUE(vote.valid);
        EXPECT_DOUBLE_EQ(vote.commands.aileron, turn.aileron);
    }
    ASSERT_EQ(director->disengageAutopilot(), StatusCode::OK);
    const auto published = link->getStatistics().published_messages;
    for (int cycle = 0; cycle < 2; ++cycle) {
        EXPECT_EQ(descent.update(state, {}, {}), StatusCode::ERROR_INVALID_MODE);
    }
    EXPECT_EQ(link->getStatistics().published_messages, published);
    const auto status = descent.getStatus();
    EXPECT_FALSE(status.systems_nominal);
    EXPECT_EQ(std::count(status.active_warnings.begin(), status.active_warnings.end(),
                         "EMERGENCY DESCENT COMMAND REJECTED"), 1);
    EXPECT_FALSE(fcc->getControlCommands().valid);

    ASSERT_EQ(submitCurrentAircraftState(*director, state), StatusCode::OK);
    ASSERT_EQ(descent.cancelEmergencyDescent(false), StatusCode::OK);
    EXPECT_EQ(director->getActiveMode(), AutopilotMode::NONE);
    fcc->setAFDMCommandInterface(nullptr);
    ASSERT_EQ(director->setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::OK);
    ASSERT_EQ(descent.update(state, {}, {}), StatusCode::OK);
    const auto standalone = fcc->getControlCommands();
    EXPECT_TRUE(standalone.valid);
    EXPECT_DOUBLE_EQ(standalone.roll, descent_config.max_bank_angle_deg);
}

TEST_F(FCCGuidanceSourcesTest, EmergencyDescentRequiresTheConnectedDirector) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    EmergencyDescentConfig descent_config{};
    descent_config.target_altitude_ft = 10000.0;
    descent_config.max_descent_rate_fpm = 6000.0;
    auto other = std::make_shared<AutopilotFlightDirector>(config);
    ASSERT_EQ(other->initialize(), StatusCode::OK);
    EmergencyDescentSystem descent(descent_config, fcc, other);
    ASSERT_EQ(descent.initialize(), StatusCode::OK);
    EXPECT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(descent.update(state, {}, {}), StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(other->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(link->getStatistics().published_messages, 0U);
    EXPECT_FALSE(descent.getStatus().systems_nominal);
    EXPECT_FALSE(fcc->getControlCommands().valid);
    ASSERT_EQ(descent.cancelEmergencyDescent(false), StatusCode::OK);
    EXPECT_EQ(other->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(FCCGuidanceSourcesTest, RejectsInvalidBankSelectionsAndKeepsZeroTurnNeutral) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 PR-AFDM-06");
    EmergencyDescentConfig settings{};
    settings.max_descent_rate_fpm = 3000.0;
    settings.max_bank_angle_deg = 20.0;
    settings.target_altitude_ft = 10000.0;
    EmergencyDescentSystem descent(settings, fcc, director);
    ASSERT_EQ(descent.initialize(), StatusCode::OK);
    settings.max_bank_angle_deg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(descent.updateConfiguration(settings), StatusCode::INVALID_CONFIGURATION);
    settings.max_bank_angle_deg = -25.0;
    EXPECT_EQ(descent.updateConfiguration(settings), StatusCode::INVALID_CONFIGURATION);
    ASSERT_EQ(submitCurrentAircraftState(*director, state), StatusCode::OK);
    ASSERT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::OK);
    ASSERT_EQ(descent.update(state, {}, {}), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.guidance_commands.bank_angle_command, 0.0);
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll, 0.0);
}

}
}
}
