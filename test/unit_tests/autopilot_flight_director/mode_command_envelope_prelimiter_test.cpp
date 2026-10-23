#include <gtest/gtest.h>
#include "mode_command_envelope_prelimiter.h"
#include "mode_command_structure.h"
#include "aircraft_configuration.h"
#include <cmath>

namespace ap {
namespace test {

void configureValidatedApproachMargins(AircraftConfiguration& config) {
    ApproachEnvelopeMargins& margins = config.approach_envelope_margins;
    margins.pitch_margin_percent = 3.0;
    margins.bank_margin_percent = 8.0;
    margins.roll_rate_margin_dps = 5.0;
    margins.speed_margin_kts = 8.0;
    margins.configured = true;
    margins.aircraft_data_validated = true;
    margins.aircraft_data_reference = "test aircraft envelope data";
    margins.validation_report_reference = "test approach margin validation";
    margins.configuration_revision = "test revision 1";
}

class ModeCommandEnvelopePrelimiterTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.name = "TEST_AIRCRAFT";
        config_.type = AircraftType::GENERIC_NARROW_BODY;
        config_.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 350.0;
        config_.envelope_limits.min_speed_knots.soft_limit = 130.0;
        config_.envelope_limits.min_speed_knots.hard_limit = 120.0;
        config_.envelope_limits.max_bank_angle_deg.soft_limit = 30.0;
        config_.envelope_limits.max_bank_angle_deg.hard_limit = 35.0;
        config_.envelope_limits.max_pitch_up_deg.soft_limit = 20.0;
        config_.envelope_limits.max_pitch_up_deg.hard_limit = 25.0;
        config_.envelope_limits.max_pitch_down_deg.soft_limit = 12.0;
        config_.envelope_limits.max_pitch_down_deg.hard_limit = 15.0;
        config_.stall_params.base_stall_speed_kts = 120.0;
        configureValidatedApproachMargins(config_);

        prelimiter_ = std::make_unique<ModeCommandEnvelopePrelimiter>(config_);
        ASSERT_EQ(prelimiter_->initialize(), StatusCode::SUCCESS);

        state_.airspeed = 250.0;
        state_.altitude = 25000.0;
        state_.attitude.pitch = 0.0;
        state_.attitude.roll = 0.0;
        state_.attitude.yaw = 180.0;
        state_.angle_of_attack = 2.0;
        state_.vertical_speed = 0.0;
        state_.flight_phase = FlightPhase::CRUISE;
        state_.weight_kg = 60000.0;
        state_.flap_position_deg = 0.0;

        ASSERT_EQ(prelimiter_->update(state_), StatusCode::SUCCESS);
    }

    AircraftConfiguration config_;
    std::unique_ptr<ModeCommandEnvelopePrelimiter> prelimiter_;
    AircraftState state_;
};

TEST_F(ModeCommandEnvelopePrelimiterTest, InitializationSucceeds) {
    EXPECT_TRUE(prelimiter_->isEnabled());

    auto stats = prelimiter_->getStatistics();
    EXPECT_EQ(stats.first, 0u);
    EXPECT_EQ(stats.second, 0u);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, EnableDisablePrelimiter) {
    EXPECT_TRUE(prelimiter_->isEnabled());

    prelimiter_->setEnabled(false);
    EXPECT_FALSE(prelimiter_->isEnabled());

    prelimiter_->setEnabled(true);
    EXPECT_TRUE(prelimiter_->isEnabled());
}

TEST_F(ModeCommandEnvelopePrelimiterTest, LateralCommandWithinLimits) {
    LateralModeCommand command;
    command.source_mode = AutopilotMode::HEADING_HOLD;
    command.command_type = ModeCommandType::HEADING_COMMAND;
    command.target_heading_deg = 270.0;
    command.target_bank_angle_deg = 15.0;
    command.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand result = prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_NEAR(result.target_bank_angle_deg, 15.0, 0.1);
    EXPECT_EQ(result.validation_status, CommandValidationStatus::VALID);

    auto pre_limit_results = prelimiter_->getLastPreLimitResults();
    EXPECT_FALSE(pre_limit_results.any_limit_applied);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, LateralCommandExceedsBankLimit) {
    LateralModeCommand command;
    command.source_mode = AutopilotMode::HEADING_HOLD;
    command.command_type = ModeCommandType::HEADING_COMMAND;
    command.target_heading_deg = 270.0;
    command.target_bank_angle_deg = 45.0;
    command.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand result = prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_LT(result.target_bank_angle_deg, 45.0);
    EXPECT_LE(result.target_bank_angle_deg, 35.0);

    auto pre_limit_results = prelimiter_->getLastPreLimitResults();
    EXPECT_TRUE(pre_limit_results.any_limit_applied);
    EXPECT_GT(pre_limit_results.total_limits_applied, 0u);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, LateralCommandNegativeBankLimit) {
    LateralModeCommand command;
    command.source_mode = AutopilotMode::HEADING_HOLD;
    command.command_type = ModeCommandType::HEADING_COMMAND;
    command.target_heading_deg = 90.0;
    command.target_bank_angle_deg = -50.0;
    command.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand result = prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_GT(result.target_bank_angle_deg, -50.0);
    EXPECT_GE(result.target_bank_angle_deg, -35.0);

    auto pre_limit_results = prelimiter_->getLastPreLimitResults();
    EXPECT_TRUE(pre_limit_results.any_limit_applied);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, VerticalCommandWithinLimits) {
    VerticalModeCommand command;
    command.source_mode = AutopilotMode::ALTITUDE_HOLD;
    command.command_type = ModeCommandType::ALTITUDE_COMMAND;
    command.target_altitude_ft = 30000.0;
    command.target_vertical_speed_fpm = 500.0;
    command.validation_status = CommandValidationStatus::VALID;

    VerticalModeCommand result = prelimiter_->preLimitVerticalCommand(command, state_);

    EXPECT_NEAR(result.target_vertical_speed_fpm, 500.0, 50.0);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, VerticalCommandExceedsVSLimit) {
    VerticalModeCommand command;
    command.source_mode = AutopilotMode::CLIMB;
    command.command_type = ModeCommandType::VERTICAL_SPEED_COMMAND;
    command.target_altitude_ft = 35000.0;
    command.target_vertical_speed_fpm = 5000.0;
    command.validation_status = CommandValidationStatus::VALID;

    VerticalModeCommand result = prelimiter_->preLimitVerticalCommand(command, state_);

    EXPECT_LT(result.target_vertical_speed_fpm, 5000.0);
    EXPECT_LE(result.target_vertical_speed_fpm, 3300.0);

    auto pre_limit_results = prelimiter_->getLastPreLimitResults();
    EXPECT_TRUE(pre_limit_results.any_limit_applied);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, SpeedCommandWithinLimits) {
    SpeedModeCommand command;
    command.source_mode = AutopilotMode::ALTITUDE_HOLD;
    command.command_type = ModeCommandType::SPEED_COMMAND;
    command.target_airspeed_kts = 280.0;
    command.min_safe_speed_kts = 120.0;
    command.max_safe_speed_kts = 350.0;
    command.validation_status = CommandValidationStatus::VALID;

    SpeedModeCommand result = prelimiter_->preLimitSpeedCommand(command, state_);

    EXPECT_NEAR(result.target_airspeed_kts, 280.0, 1.0);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, SpeedCommandExceedsMaxLimit) {
    SpeedModeCommand command;
    command.source_mode = AutopilotMode::ALTITUDE_HOLD;
    command.command_type = ModeCommandType::SPEED_COMMAND;
    command.target_airspeed_kts = 400.0;
    command.min_safe_speed_kts = 120.0;
    command.max_safe_speed_kts = 350.0;
    command.validation_status = CommandValidationStatus::VALID;

    SpeedModeCommand result = prelimiter_->preLimitSpeedCommand(command, state_);

    EXPECT_LT(result.target_airspeed_kts, 400.0);

    auto pre_limit_results = prelimiter_->getLastPreLimitResults();
    EXPECT_TRUE(pre_limit_results.any_limit_applied);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, GoAroundCommandPitchLimited) {
    GoAroundCommand command;
    command.source_mode = AutopilotMode::GO_AROUND;
    command.command_type = ModeCommandType::GO_AROUND_SEQUENCE;
    command.current_phase = GoAroundCommand::GoAroundPhase::INITIATION;
    command.target_pitch_deg = 25.0;
    command.target_speed_kts = 160.0;
    command.validation_status = CommandValidationStatus::VALID;

    state_.flight_phase = FlightPhase::APPROACH;
    state_.altitude = 500.0;
    state_.airspeed = 140.0;
    prelimiter_->update(state_);

    GoAroundCommand result = prelimiter_->preLimitGoAroundCommand(command, state_);

    EXPECT_LE(result.target_pitch_deg, 20.0);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, ApproachCommandProcessed) {
    ApproachModeCommand command;
    command.source_mode = AutopilotMode::APPROACH;
    command.command_type = ModeCommandType::APPROACH_SEQUENCE;
    command.approach_type = ApproachModeCommand::ApproachType::ILS;
    command.localizer_deviation_dots = 0.5;
    command.glideslope_deviation_dots = 0.3;
    command.validation_status = CommandValidationStatus::VALID;

    state_.flight_phase = FlightPhase::APPROACH;
    state_.altitude = 3000.0;
    state_.airspeed = 150.0;
    prelimiter_->update(state_);

    ApproachModeCommand result = prelimiter_->preLimitApproachCommand(command, state_);

    EXPECT_EQ(result.validation_status, CommandValidationStatus::VALID);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, ApproachCommandsRequireValidatedAircraftMargins) {
    AircraftConfiguration unvalidated_config = config_;
    unvalidated_config.approach_envelope_margins = {};
    ModeCommandEnvelopePrelimiter unvalidated_prelimiter(unvalidated_config);
    ASSERT_EQ(unvalidated_prelimiter.initialize(), StatusCode::SUCCESS);

    AircraftState approach_state = state_;
    approach_state.flight_phase = FlightPhase::APPROACH;
    EXPECT_EQ(unvalidated_prelimiter.update(approach_state),
              StatusCode::INVALID_CONFIGURATION);

    ApproachModeCommand approach_command;
    approach_command.source_mode = AutopilotMode::APPROACH;
    approach_command.command_type = ModeCommandType::APPROACH_SEQUENCE;
    approach_command.validation_status = CommandValidationStatus::VALID;
    const ApproachModeCommand result = unvalidated_prelimiter.preLimitApproachCommand(
        approach_command, approach_state);

    EXPECT_EQ(result.validation_status, CommandValidationStatus::INVALID_CONFIGURATION);
    EXPECT_FALSE(result.validation_message.empty());
}

TEST_F(ModeCommandEnvelopePrelimiterTest, FlightPhaseMarginConfiguration) {
    FlightPhaseMargins margins;
    margins.phase = FlightPhase::APPROACH;
    margins.pitch_margin_percent = 3.0;
    margins.bank_margin_percent = 8.0;
    margins.roll_rate_margin_dps = 5.0;
    margins.speed_margin_kts = 8.0;
    margins.use_reduced_limits = true;

    ASSERT_TRUE(prelimiter_->setFlightPhaseMargins(margins));
    FlightPhaseMargins retrieved = prelimiter_->getFlightPhaseMargins();

    EXPECT_EQ(retrieved.phase, FlightPhase::APPROACH);
    EXPECT_NEAR(retrieved.pitch_margin_percent, 3.0, 0.01);
    EXPECT_NEAR(retrieved.bank_margin_percent, 8.0, 0.01);
    EXPECT_TRUE(retrieved.use_reduced_limits);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, RejectsApproachMarginOverride) {
    FlightPhaseMargins margins;
    margins.phase = FlightPhase::APPROACH;
    margins.pitch_margin_percent = 4.0;
    margins.bank_margin_percent = 8.0;
    margins.roll_rate_margin_dps = 5.0;
    margins.speed_margin_kts = 8.0;
    margins.use_reduced_limits = true;

    EXPECT_FALSE(prelimiter_->setFlightPhaseMargins(margins));
    EXPECT_EQ(prelimiter_->getFlightPhaseMargins().phase, FlightPhase::CRUISE);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, CustomPitchLimitConfiguration) {
    PreLimitConfiguration pitch_config;
    pitch_config.soft_limit_positive = 12.0;
    pitch_config.soft_limit_negative = -8.0;
    pitch_config.hard_limit_positive = 15.0;
    pitch_config.hard_limit_negative = -10.0;
    pitch_config.rate_limit_positive = 3.0;
    pitch_config.rate_limit_negative = 3.0;
    pitch_config.margin_percent = 10.0;
    pitch_config.enabled = true;

    prelimiter_->configurePitchLimits(pitch_config);

    VerticalModeCommand command;
    command.source_mode = AutopilotMode::CLIMB;
    command.command_type = ModeCommandType::VERTICAL_SPEED_COMMAND;
    command.target_vertical_speed_fpm = 3000.0;
    command.validation_status = CommandValidationStatus::VALID;

    VerticalModeCommand result = prelimiter_->preLimitVerticalCommand(command, state_);

    EXPECT_LE(result.target_vertical_speed_fpm, 3300.0);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, CustomBankLimitConfiguration) {
    PreLimitConfiguration bank_config;
    bank_config.soft_limit_positive = 20.0;
    bank_config.soft_limit_negative = -20.0;
    bank_config.hard_limit_positive = 25.0;
    bank_config.hard_limit_negative = -25.0;
    bank_config.rate_limit_positive = 8.0;
    bank_config.rate_limit_negative = 8.0;
    bank_config.margin_percent = 10.0;
    bank_config.enabled = true;

    prelimiter_->configureBankLimits(bank_config);

    LateralModeCommand command;
    command.source_mode = AutopilotMode::HEADING_HOLD;
    command.target_bank_angle_deg = 30.0;
    command.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand result = prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_LE(result.target_bank_angle_deg, 25.0);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, StatisticsTracking) {
    prelimiter_->resetStatistics();

    auto initial_stats = prelimiter_->getStatistics();
    EXPECT_EQ(initial_stats.first, 0u);
    EXPECT_EQ(initial_stats.second, 0u);

    LateralModeCommand lateral_cmd;
    lateral_cmd.target_bank_angle_deg = 15.0;
    lateral_cmd.validation_status = CommandValidationStatus::VALID;
    prelimiter_->preLimitLateralCommand(lateral_cmd, state_);

    VerticalModeCommand vertical_cmd;
    vertical_cmd.target_vertical_speed_fpm = 500.0;
    vertical_cmd.validation_status = CommandValidationStatus::VALID;
    prelimiter_->preLimitVerticalCommand(vertical_cmd, state_);

    auto stats = prelimiter_->getStatistics();
    EXPECT_EQ(stats.second, 2u);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, CallbackNotification) {
    bool callback_received = false;
    ModeCommandPreLimitResults callback_results;

    prelimiter_->registerPreLimitCallback([&](const ModeCommandPreLimitResults& results) {
        callback_received = true;
        callback_results = results;
    });

    LateralModeCommand command;
    command.target_bank_angle_deg = 50.0;
    command.validation_status = CommandValidationStatus::VALID;

    prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_TRUE(callback_received);
    EXPECT_TRUE(callback_results.any_limit_applied);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, ComplianceReportGeneration) {
    LateralModeCommand command;
    command.target_bank_angle_deg = 45.0;
    command.validation_status = CommandValidationStatus::VALID;
    prelimiter_->preLimitLateralCommand(command, state_);

    std::string report = prelimiter_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("PR-AFDM-06"), std::string::npos);
    EXPECT_NE(report.find("Pre-Limiter Status"), std::string::npos);
    EXPECT_NE(report.find("Pitch Limits"), std::string::npos);
    EXPECT_NE(report.find("Bank Limits"), std::string::npos);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, DisabledPrelimiterPassesThrough) {
    prelimiter_->setEnabled(false);

    LateralModeCommand command;
    command.target_bank_angle_deg = 50.0;
    command.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand result = prelimiter_->preLimitLateralCommand(command, state_);

    EXPECT_NEAR(result.target_bank_angle_deg, 50.0, 0.01);
}

TEST_F(ModeCommandEnvelopePrelimiterTest, GetCurrentEnvelopeLimits) {
    DynamicEnvelopeLimits limits = prelimiter_->getCurrentEnvelopeLimits();

    EXPECT_GT(limits.max_speed, 0.0);
    EXPECT_GT(limits.min_speed, 0.0);
    EXPECT_GT(limits.max_bank_angle, 0.0);
    EXPECT_LT(limits.max_pitch_down, 0.0);
    EXPECT_GT(limits.max_pitch_up, 0.0);
}

class ModeCommandEnvelopePrelimiterFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.name = "TEST_AIRCRAFT";
        config_.type = AircraftType::GENERIC_NARROW_BODY;
        config_.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 350.0;
        config_.envelope_limits.max_bank_angle_deg.hard_limit = 35.0;
        config_.stall_params.base_stall_speed_kts = 120.0;
        configureValidatedApproachMargins(config_);
    }

    AircraftConfiguration config_;
};

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, CreateDALAConfigured) {
    auto prelimiter = ModeCommandEnvelopePrelimiterFactory::createDALAConfigured(config_);

    ASSERT_NE(prelimiter, nullptr);
    EXPECT_TRUE(prelimiter->isEnabled());

    EXPECT_EQ(prelimiter->initialize(), StatusCode::SUCCESS);
}

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, CreateDALBConfigured) {
    auto prelimiter = ModeCommandEnvelopePrelimiterFactory::createDALBConfigured(config_);

    ASSERT_NE(prelimiter, nullptr);
    EXPECT_TRUE(prelimiter->isEnabled());

    EXPECT_EQ(prelimiter->initialize(), StatusCode::SUCCESS);
}

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, CreateApproachConfigured) {
    auto prelimiter = ModeCommandEnvelopePrelimiterFactory::createApproachConfigured(config_);

    ASSERT_NE(prelimiter, nullptr);
    EXPECT_TRUE(prelimiter->isEnabled());

    EXPECT_EQ(prelimiter->initialize(), StatusCode::SUCCESS);

    FlightPhaseMargins margins = prelimiter->getFlightPhaseMargins();
    EXPECT_EQ(margins.phase, FlightPhase::APPROACH);
    EXPECT_TRUE(margins.use_reduced_limits);
}

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, ApproachConfigurationRequiresValidatedAircraftMargins) {
    AircraftConfiguration unvalidated_config(AircraftType::GENERIC_NARROW_BODY);
    auto prelimiter = ModeCommandEnvelopePrelimiterFactory::createApproachConfigured(
        unvalidated_config);

    ASSERT_NE(prelimiter, nullptr);
    EXPECT_EQ(prelimiter->initialize(), StatusCode::INVALID_CONFIGURATION);
}

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, CreateGoAroundConfigured) {
    auto prelimiter = ModeCommandEnvelopePrelimiterFactory::createGoAroundConfigured(config_);

    ASSERT_NE(prelimiter, nullptr);
    EXPECT_TRUE(prelimiter->isEnabled());

    EXPECT_EQ(prelimiter->initialize(), StatusCode::SUCCESS);
}

TEST_F(ModeCommandEnvelopePrelimiterFactoryTest, DALAMoreConservativeThanDALB) {
    auto dal_a = ModeCommandEnvelopePrelimiterFactory::createDALAConfigured(config_);
    auto dal_b = ModeCommandEnvelopePrelimiterFactory::createDALBConfigured(config_);

    ASSERT_NE(dal_a, nullptr);
    ASSERT_NE(dal_b, nullptr);

    dal_a->initialize();
    dal_b->initialize();

    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 20000.0;
    state.flight_phase = FlightPhase::CRUISE;

    dal_a->update(state);
    dal_b->update(state);

    LateralModeCommand aggressive_cmd;
    aggressive_cmd.target_bank_angle_deg = 32.0;
    aggressive_cmd.validation_status = CommandValidationStatus::VALID;

    LateralModeCommand dal_a_result = dal_a->preLimitLateralCommand(aggressive_cmd, state);
    LateralModeCommand dal_b_result = dal_b->preLimitLateralCommand(aggressive_cmd, state);

    EXPECT_LE(dal_a_result.target_bank_angle_deg, dal_b_result.target_bank_angle_deg);
}

} // namespace test
} // namespace ap
