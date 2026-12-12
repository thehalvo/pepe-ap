#include "afdm_fcc_command_interface.h"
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
    }

    const AircraftConfiguration config = TestUtils::createTestAircraftConfiguration();
    const AircraftState state = TestUtils::createTestAircraftState();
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

TEST_F(FCCGuidanceSourcesTest, EmergencyDescentPublishesGuidanceUntilDisengagement) {
    RecordProperty("requirements", "FR-FCC-05 FR-AFDM-03 FR-AFDM-06 IR-AFDM-02");
    EmergencyDescentConfig descent_config{};
    descent_config.target_altitude_ft = 10000.0;
    descent_config.max_descent_rate_fpm = 6000.0;
    descent_config.initial_turn_angle_deg = 45.0;
    descent_config.max_bank_angle_deg = 30.0;
    EmergencyDescentSystem descent(descent_config, fcc, director);
    ASSERT_EQ(descent.initialize(), StatusCode::OK);
    ASSERT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::OK);
    ASSERT_EQ(descent.update(state, {}, {}), StatusCode::OK);
    EXPECT_TRUE(descent.getStatus().systems_nominal);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_EQ(message.active_mode, static_cast<uint32_t>(AutopilotMode::DESCENT));
    EXPECT_DOUBLE_EQ(message.control_commands.roll, descent_config.max_bank_angle_deg);
    EXPECT_DOUBLE_EQ(message.control_commands.bank_angle_command, descent_config.max_bank_angle_deg);
    EXPECT_DOUBLE_EQ(message.control_commands.elevator, 0.0);
    EXPECT_DOUBLE_EQ(message.control_commands.aileron, 0.0);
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
    ASSERT_EQ(descent.triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION),
              StatusCode::OK);
    ASSERT_EQ(descent.update(state, {}, {}), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.control_commands.bank_angle_command, 0.0);
    EXPECT_DOUBLE_EQ(message.control_commands.roll, 0.0);
}

}
}
}
