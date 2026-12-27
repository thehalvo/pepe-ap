#include <gtest/gtest.h>

#include "afd_sps_coordinator.h"
#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "sps_autopilot_interface.h"
#include "autopilot_flight_director_test_support.h"

#include <memory>

using namespace ap;

class SPSAutopilotInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.stall_params.base_stall_aoa_deg = 15.0;
        config_.stall_params.warning_margin_deg = 5.0;
        config_.stall_params.protection_margin_deg = 3.0;

        sps_ = std::make_shared<StandardSPS>(config_, nullptr);
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);

        afdm_ = std::make_shared<AutopilotFlightDirector>(config_);
        ASSERT_EQ(afdm_->initialize(), StatusCode::OK);
        fcc_ = std::make_shared<FlightControlComputer>(config_, 50.0);
        command_interface_ = std::make_shared<AFDMFCCCommandInterface>();
        ASSERT_EQ(command_interface_->initialize(), StatusCode::OK);

        afdm_->setFCCCommandInterface(command_interface_);
        fcc_->setAFDMCommandInterface(command_interface_);
        fcc_->setSPS(sps_);

        adapter_ = std::make_unique<AFDMFCCSPSAutopilotInterface>(
            sps_, afdm_, fcc_);
    }

    StatusCode submitCruiseState() {
        AircraftState state;
        state.altitude = 10000.0;
        state.airspeed = 250.0;
        state.attitude.pitch = 2.0;
        state.attitude.yaw = 90.0;
        state.heading = 90.0;
        state.angle_of_attack = 2.0;
        state.flight_phase = FlightPhase::CRUISE;
        return ap::test::submitCurrentAircraftState(*afdm_, state, ControlCommands{});
    }

    AircraftConfiguration config_;
    std::shared_ptr<StandardSPS> sps_;
    std::shared_ptr<AutopilotFlightDirector> afdm_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AFDMFCCCommandInterface> command_interface_;
    std::unique_ptr<AFDMFCCSPSAutopilotInterface> adapter_;
};

TEST_F(SPSAutopilotInterfaceTest, UsesConfiguredAFDMAndFCCInterfaces) {
    ASSERT_TRUE(adapter_->isConfigured());
    EXPECT_EQ(fcc_->getModeAuthorityOwner(), FCCModeAuthorityOwner::AFDM);

    ASSERT_EQ(submitCruiseState(), StatusCode::OK);
    ASSERT_EQ(afdm_->requestModeChange(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);

    ControlCommands autopilot_commands;
    autopilot_commands.pitch = 4.5;
    autopilot_commands.elevator = -0.2;
    ASSERT_EQ(afdm_->publishCommandToFCC(
                  autopilot_commands,
                  AutopilotMode::ALTITUDE_HOLD,
                  afdm_->getCurrentState()),
              StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);

    EXPECT_EQ(fcc_->setAutopilotCommands(
                  autopilot_commands, AutopilotMode::HEADING_HOLD),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD),
              StatusCode::ERROR_ACCESS_DENIED);
    ASSERT_EQ(sps_->setAutopilotInterface(adapter_.get()), StatusCode::OK);
    const AutopilotCoordinationState state =
        sps_->getAutopilotCoordinationState();

    EXPECT_EQ(state.engagement_status, AutopilotEngagementStatus::ENGAGED);
    EXPECT_EQ(state.current_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(state.autopilot_pitch_command, 4.5);
    EXPECT_TRUE(adapter_->isAutopilotEngaged());
    EXPECT_EQ(adapter_->getCurrentMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(adapter_->getAutopilotPitchCommand(), 4.5);

    EXPECT_EQ(adapter_->notifyOverrideActivation(
                  SPSOverrideAuthority::PITCH_OVERRIDE, -0.25),
              StatusCode::OK);
    EXPECT_EQ(adapter_->notifyOverrideDeactivation(), StatusCode::OK);
}

TEST_F(SPSAutopilotInterfaceTest, DisconnectPublishesNeutralFCCCommand) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    ASSERT_EQ(submitCruiseState(), StatusCode::OK);
    ASSERT_EQ(afdm_->requestModeChange(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);

    ControlCommands autopilot_commands;
    autopilot_commands.pitch = 3.0;
    autopilot_commands.elevator = -0.3;
    ASSERT_EQ(afdm_->publishCommandToFCC(
                  autopilot_commands,
                  AutopilotMode::ALTITUDE_HOLD,
                  afdm_->getCurrentState()),
              StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);

    ASSERT_EQ(adapter_->requestDisconnect(
                  AutopilotDisconnectReason::STICK_PUSHER_ACTIVE),
              StatusCode::OK);

    AFDMFCCCommandMessage message;
    ASSERT_EQ(command_interface_->peek(message), StatusCode::OK);
    EXPECT_EQ(message.active_mode,
              static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(message.guidance_commands.pitch, 0.0);
    EXPECT_EQ(message.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED,
              0U);
    EXPECT_EQ(afdm_->getCurrentMode(), AutopilotMode::NONE);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(adapter_->getAutopilotPitchCommand(), 0.0);
    EXPECT_FALSE(fcc_->getControlCommands().valid);
    EXPECT_FALSE(fcc_->getAutopilotCommands().valid);
}

TEST_F(SPSAutopilotInterfaceTest, DetectsCommandInterfaceMismatch) {
    auto other_command_interface =
        std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(other_command_interface->initialize(), StatusCode::OK);
    fcc_->setAFDMCommandInterface(other_command_interface);
    EXPECT_FALSE(adapter_->isConfigured());

    EXPECT_EQ(adapter_->notifyOverrideActivation(
                  SPSOverrideAuthority::PITCH_OVERRIDE, -0.25),
              StatusCode::NOT_CONFIGURED);
}

TEST_F(SPSAutopilotInterfaceTest, CoordinatorWaitsForPusherBeforeDisconnecting) {
    RecordProperty("requirements", "PR-SP-03 PR-SP-05 FR-SP-06");
    class ReportedStallStatus final : public StandardSPS {
    public:
        using StandardSPS::StandardSPS;
        StallProtectionState getState() const override { return classification; }
        StickPusherStatus getStickPusherStatus() const override { return pusher; }

        StallProtectionState classification = StallProtectionState::STALL_PROTECTION;
        StickPusherStatus pusher{};
    };

    auto status = std::make_shared<ReportedStallStatus>(config_, nullptr);
    auto framework = std::make_shared<CrossSystemCoordinationFramework>();
    AFDSPSCoordinationModule coordinator(afdm_, status, framework);
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);
    ASSERT_EQ(submitCruiseState(), StatusCode::OK);
    ASSERT_EQ(afdm_->requestModeChange(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    for (const auto classification : {StallProtectionState::STALL_PROTECTION,
                                      StallProtectionState::STALLED}) {
        status->classification = classification;
        ASSERT_EQ(coordinator.coordinate(AircraftState{}), StatusCode::OK);
        EXPECT_EQ(afdm_->getCurrentMode(), AutopilotMode::ALTITUDE_HOLD);
        EXPECT_EQ(coordinator.getMetrics().at("pusher_disengagements"), 0.0);
        EXPECT_FALSE(coordinator.isModeDegradationActive());
    }

    status->pusher.active = true;
    ASSERT_EQ(coordinator.coordinate(AircraftState{}), StatusCode::OK);
    EXPECT_EQ(afdm_->getCurrentMode(), AutopilotMode::NONE);
    ASSERT_EQ(coordinator.coordinate(AircraftState{}), StatusCode::OK);
    EXPECT_EQ(coordinator.getMetrics().at("pusher_disengagements"), 1.0);
}
