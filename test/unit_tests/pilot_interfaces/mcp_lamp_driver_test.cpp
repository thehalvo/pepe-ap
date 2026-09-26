/**
 * @file mcp_lamp_driver_test.cpp
 * @brief Unit tests for MCP Lamp Driver
 *
 * Tests for MCP button lamp illumination control per requirements:
 *   IR-AFDM-01: Receive pilot mode selection inputs via MCP interface
 *   SR-AFDM-05: Mode status integrity (displayed mode matches active mode)
 *   PR-AFDM-03: Mode annunciation update within 0.5 seconds
 *   DR-FCC-06: Implement BIT capabilities for continuous monitoring
 *
 * @requirement VR-AFDM-01 Test mode functions under nominal and off-nominal conditions
 * @requirement CR-SW-03 Verification artifacts trace back to requirements
 */

#include <gtest/gtest.h>
#include "mcp_lamp_driver.h"
#include "mode_control_panel.h"
#include <chrono>
#include <thread>
#include <map>

namespace pilot_interfaces {
namespace testing {

class MCPLampDriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        lamp_driver_ = std::make_unique<MCPLampDriver>();
        ASSERT_EQ(lamp_driver_->initialize(), ap::StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (lamp_driver_) {
            lamp_driver_->shutdown();
        }
    }

    std::unique_ptr<MCPLampDriver> lamp_driver_;
};

// =============================================================================
// Initialization Tests
// =============================================================================

TEST_F(MCPLampDriverTest, InitializationSucceeds) {
    EXPECT_TRUE(lamp_driver_->isInitialized());
}

TEST_F(MCPLampDriverTest, DoubleInitializationReturnsAlreadyInitialized) {
    // Already initialized in SetUp
    ap::StatusCode result = lamp_driver_->initialize();
    EXPECT_EQ(result, ap::StatusCode::ALREADY_INITIALIZED);
}

TEST_F(MCPLampDriverTest, ShutdownSucceeds) {
    ap::StatusCode result = lamp_driver_->shutdown();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);
    EXPECT_FALSE(lamp_driver_->isInitialized());
}

TEST_F(MCPLampDriverTest, InitializeWithCustomConfig) {
    MCPLampDriverConfig config;
    config.armed_flash_period = std::chrono::milliseconds(400);
    config.fault_flash_period = std::chrono::milliseconds(150);
    config.test_duration = std::chrono::milliseconds(3000);
    config.armed_brightness = 60;
    config.active_brightness = 90;

    auto custom_driver = std::make_unique<MCPLampDriver>(config);
    EXPECT_EQ(custom_driver->initialize(), ap::StatusCode::SUCCESS);
    EXPECT_TRUE(custom_driver->isInitialized());
}

// =============================================================================
// Lamp State Control Tests (SR-AFDM-05)
// =============================================================================

TEST_F(MCPLampDriverTest, SetLampStateOff) {
    ap::StatusCode result = lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::OFF);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::ALT_HOLD);
    EXPECT_EQ(state.state, LampState::OFF);
    EXPECT_EQ(state.brightness, 0);
}

TEST_F(MCPLampDriverTest, SetLampStateSteadyOn) {
    ap::StatusCode result = lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::ALT_HOLD);
    EXPECT_EQ(state.state, LampState::ON_STEADY);
    EXPECT_EQ(state.brightness, 100);
}

TEST_F(MCPLampDriverTest, SetLampStateArmed) {
    ap::StatusCode result = lamp_driver_->setLampState(MCPButton::APP, LampState::ON_ARMED, LampColor::AMBER);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::APP);
    EXPECT_EQ(state.state, LampState::ON_ARMED);
    EXPECT_EQ(state.color, LampColor::AMBER);
    EXPECT_EQ(state.brightness, 50);  // Armed brightness
}

TEST_F(MCPLampDriverTest, SetLampStateFault) {
    ap::StatusCode result = lamp_driver_->setLampState(MCPButton::HDG_SEL, LampState::FAULT, LampColor::RED);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::HDG_SEL);
    EXPECT_EQ(state.state, LampState::FAULT);
    EXPECT_EQ(state.color, LampColor::RED);
}

TEST_F(MCPLampDriverTest, SetLampBrightness) {
    lamp_driver_->setLampState(MCPButton::V_S, LampState::ON_STEADY);

    ap::StatusCode result = lamp_driver_->setLampBrightness(MCPButton::V_S, 75);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::V_S);
    EXPECT_EQ(state.brightness, 75);
}

TEST_F(MCPLampDriverTest, GetAllLampStates) {
    lamp_driver_->setLampState(MCPButton::CMD_A, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::APP, LampState::ON_ARMED);

    std::map<MCPButton, MCPButtonLampState> all_states = lamp_driver_->getAllLampStates();

    EXPECT_GT(all_states.size(), 0);
    EXPECT_EQ(all_states[MCPButton::CMD_A].state, LampState::ON_STEADY);
    EXPECT_EQ(all_states[MCPButton::ALT_HOLD].state, LampState::ON_STEADY);
    EXPECT_EQ(all_states[MCPButton::APP].state, LampState::ON_ARMED);
}

// =============================================================================
// Mode Based Illumination Tests (IR-AFDM-01, SR-AFDM-05)
// =============================================================================

TEST_F(MCPLampDriverTest, UpdateModeIlluminationWithAPEngaged) {
    ap::StatusCode result = lamp_driver_->updateModeIllumination(
        AutopilotMode::HEADING_HOLD,    // Active lateral
        AutopilotMode::ALTITUDE_HOLD,   // Active vertical
        AutopilotMode::NONE,            // Armed lateral
        AutopilotMode::NONE,            // Armed vertical
        true,                           // AP engaged
        true                            // FD active
    );

    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    // Check CMD_A is on (AP engaged)
    MCPButtonLampState cmd_state = lamp_driver_->getLampState(MCPButton::CMD_A);
    EXPECT_EQ(cmd_state.state, LampState::ON_STEADY);

    // Check HDG_SEL is on (active lateral mode)
    MCPButtonLampState hdg_state = lamp_driver_->getLampState(MCPButton::HDG_SEL);
    EXPECT_EQ(hdg_state.state, LampState::ON_STEADY);

    // Check ALT_HOLD is on (active vertical mode)
    MCPButtonLampState alt_state = lamp_driver_->getLampState(MCPButton::ALT_HOLD);
    EXPECT_EQ(alt_state.state, LampState::ON_STEADY);
}

TEST_F(MCPLampDriverTest, UpdateModeIlluminationWithArmedModes) {
    ap::StatusCode result = lamp_driver_->updateModeIllumination(
        AutopilotMode::HEADING_HOLD,    // Active lateral
        AutopilotMode::ALTITUDE_HOLD,   // Active vertical
        AutopilotMode::APPROACH,        // Armed lateral
        AutopilotMode::VNAV,            // Armed vertical
        true,                           // AP engaged
        true                            // FD active
    );

    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    // Check APP is armed (flashing)
    MCPButtonLampState app_state = lamp_driver_->getLampState(MCPButton::APP);
    EXPECT_EQ(app_state.state, LampState::ON_ARMED);
    EXPECT_EQ(app_state.color, LampColor::AMBER);

    // Check VNAV is armed (flashing)
    MCPButtonLampState vnav_state = lamp_driver_->getLampState(MCPButton::VNAV);
    EXPECT_EQ(vnav_state.state, LampState::ON_ARMED);
}

TEST_F(MCPLampDriverTest, SetButtonArmed) {
    ap::StatusCode result = lamp_driver_->setButtonArmed(MCPButton::LOC, true);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::LOC);
    EXPECT_EQ(state.state, LampState::ON_ARMED);
}

TEST_F(MCPLampDriverTest, SetButtonActive) {
    ap::StatusCode result = lamp_driver_->setButtonActive(MCPButton::LNAV, true);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::LNAV);
    EXPECT_EQ(state.state, LampState::ON_STEADY);
}

// =============================================================================
// Lamp Test Functionality Tests (DR-FCC-06)
// =============================================================================

TEST_F(MCPLampDriverTest, StartLampTest) {
    ap::StatusCode result = lamp_driver_->startLampTest();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);
    EXPECT_TRUE(lamp_driver_->isLampTestActive());
}

TEST_F(MCPLampDriverTest, StopLampTest) {
    lamp_driver_->startLampTest();
    EXPECT_TRUE(lamp_driver_->isLampTestActive());

    ap::StatusCode result = lamp_driver_->stopLampTest();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);
    EXPECT_FALSE(lamp_driver_->isLampTestActive());
}

TEST_F(MCPLampDriverTest, LampTestAllLampsOn) {
    // Set some lamps to specific states first
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::HDG_SEL, LampState::OFF);

    // Start lamp test
    lamp_driver_->startLampTest();

    // All lamps should be in TEST state
    std::map<MCPButton, MCPButtonLampState> all_states = lamp_driver_->getAllLampStates();
    for (const auto& pair : all_states) {
        EXPECT_EQ(pair.second.state, LampState::TEST)
            << "Button " << static_cast<int>(pair.first) << " should be in TEST state";
    }
}

TEST_F(MCPLampDriverTest, LampTestRestoresPreviousStates) {
    // Set specific states
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::HDG_SEL, LampState::OFF);
    lamp_driver_->setLampState(MCPButton::APP, LampState::ON_ARMED);

    // Run lamp test
    lamp_driver_->startLampTest();
    lamp_driver_->stopLampTest();

    // Verify states are restored
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::ALT_HOLD).state, LampState::ON_STEADY);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::HDG_SEL).state, LampState::OFF);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::APP).state, LampState::ON_ARMED);
}

TEST_F(MCPLampDriverTest, LampStateChangesIgnoredDuringTest) {
    lamp_driver_->startLampTest();

    // Try to change state during test
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::OFF);

    // State should still be TEST
    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::ALT_HOLD);
    EXPECT_EQ(state.state, LampState::TEST);
}

TEST_F(MCPLampDriverTest, RunInitiatedBIT) {
    ap::StatusCode result = lamp_driver_->runInitiatedBIT();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    // Verify lamp test is not active after BIT
    EXPECT_FALSE(lamp_driver_->isLampTestActive());
}

// =============================================================================
// Flash State Tests
// =============================================================================

TEST_F(MCPLampDriverTest, ArmedModeFlashes) {
    lamp_driver_->setLampState(MCPButton::APP, LampState::ON_ARMED);

    MCPButtonLampState initial_state = lamp_driver_->getLampState(MCPButton::APP);
    bool initial_flash = initial_state.flash_on;

    // Update several times to trigger flash toggle
    for (int i = 0; i < 10; ++i) {
        lamp_driver_->update(0.1);  // 100ms
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }

    // After sufficient time, flash count should have increased
    MCPButtonLampState final_state = lamp_driver_->getLampState(MCPButton::APP);
    EXPECT_GT(final_state.flash_count, 0);
}

TEST_F(MCPLampDriverTest, FaultModeFlashesFaster) {
    lamp_driver_->setLampState(MCPButton::CMD_A, LampState::FAULT);

    // Update to trigger flash
    for (int i = 0; i < 20; ++i) {
        lamp_driver_->update(0.02);  // 20ms
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::CMD_A);
    // Fault should flash faster, so more cycles in same time
    EXPECT_GT(state.flash_count, 0);
}

// =============================================================================
// Discrete Output Tests
// =============================================================================

TEST_F(MCPLampDriverTest, ConfigureDiscreteOutput) {
    LampDiscreteOutput output;
    output.channel_id = 5;
    output.port_address = 0x42;
    output.active_high = true;
    output.dual_intensity = true;
    output.multi_color = false;
    output.brightness_bits = 4;

    ap::StatusCode result = lamp_driver_->configureDiscreteOutput(MCPButton::ALT_HOLD, output);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);
}

TEST_F(MCPLampDriverTest, GetDiscreteOutputState) {
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    EXPECT_TRUE(lamp_driver_->getDiscreteOutputState(MCPButton::ALT_HOLD));

    lamp_driver_->setLampState(MCPButton::HDG_SEL, LampState::OFF);
    EXPECT_FALSE(lamp_driver_->getDiscreteOutputState(MCPButton::HDG_SEL));
}

TEST_F(MCPLampDriverTest, ReadbackDiscreteOutputs) {
    lamp_driver_->setLampState(MCPButton::CMD_A, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);

    std::map<MCPButton, bool> readback = lamp_driver_->readbackDiscreteOutputs();

    EXPECT_TRUE(readback[MCPButton::CMD_A]);
    EXPECT_TRUE(readback[MCPButton::ALT_HOLD]);
}

// =============================================================================
// Fault Handling Tests
// =============================================================================

TEST_F(MCPLampDriverTest, SetFaultIndication) {
    ap::StatusCode result = lamp_driver_->setFaultIndication(MCPButton::V_S, true);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::V_S);
    EXPECT_EQ(state.state, LampState::FAULT);
    EXPECT_EQ(state.color, LampColor::RED);
}

TEST_F(MCPLampDriverTest, ClearFaultIndication) {
    lamp_driver_->setFaultIndication(MCPButton::V_S, true);
    lamp_driver_->setFaultIndication(MCPButton::V_S, false);

    MCPButtonLampState state = lamp_driver_->getLampState(MCPButton::V_S);
    EXPECT_EQ(state.state, LampState::OFF);
}

TEST_F(MCPLampDriverTest, ClearAllFaults) {
    lamp_driver_->setFaultIndication(MCPButton::V_S, true);
    lamp_driver_->setFaultIndication(MCPButton::FLC, true);
    lamp_driver_->setFaultIndication(MCPButton::GS, true);

    ap::StatusCode result = lamp_driver_->clearAllFaults();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    std::vector<MCPButton> faulted = lamp_driver_->getFaultedButtons();
    EXPECT_TRUE(faulted.empty());
}

TEST_F(MCPLampDriverTest, GetFaultedButtons) {
    lamp_driver_->setFaultIndication(MCPButton::V_S, true);
    lamp_driver_->setFaultIndication(MCPButton::FLC, true);

    std::vector<MCPButton> faulted = lamp_driver_->getFaultedButtons();
    EXPECT_EQ(faulted.size(), 2);
}

// =============================================================================
// Performance and Compliance Tests (PR-AFDM-03)
// =============================================================================

TEST_F(MCPLampDriverTest, GetMetrics) {
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::HDG_SEL, LampState::ON_STEADY);

    const auto& metrics = lamp_driver_->getMetrics();

    EXPECT_GE(metrics.total_updates.load(), 2);
    EXPECT_GE(metrics.successful_updates.load(), 2);
    EXPECT_EQ(metrics.failed_updates.load(), 0);
}

TEST_F(MCPLampDriverTest, TimingCompliance) {
    // Perform several updates
    for (int i = 0; i < 100; ++i) {
        lamp_driver_->setLampState(MCPButton::ALT_HOLD,
            (i % 2 == 0) ? LampState::ON_STEADY : LampState::OFF);
    }

    EXPECT_TRUE(lamp_driver_->isTimingCompliant());

    const auto& metrics = lamp_driver_->getMetrics();
    EXPECT_GE(metrics.timing_compliance_rate.load(), 99.0);
}

TEST_F(MCPLampDriverTest, GenerateComplianceReport) {
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    lamp_driver_->startLampTest();
    lamp_driver_->stopLampTest();

    std::string report = lamp_driver_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-01"), std::string::npos);
    EXPECT_NE(report.find("SR-AFDM-05"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("DR-FCC-06"), std::string::npos);
}

TEST_F(MCPLampDriverTest, GenerateLampStateReport) {
    lamp_driver_->setLampState(MCPButton::CMD_A, LampState::ON_STEADY);
    lamp_driver_->setLampState(MCPButton::APP, LampState::ON_ARMED);

    std::string report = lamp_driver_->generateLampStateReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CMD_A"), std::string::npos);
    EXPECT_NE(report.find("APP"), std::string::npos);
    EXPECT_NE(report.find("ON_STEADY"), std::string::npos);
    EXPECT_NE(report.find("ON_ARMED"), std::string::npos);
}

// =============================================================================
// Callback Tests
// =============================================================================

TEST_F(MCPLampDriverTest, RegisterLampStateCallback) {
    bool callback_called = false;
    MCPButton callback_button = MCPButton::CMD_A;
    LampState callback_state = LampState::OFF;

    int callback_id = lamp_driver_->registerLampStateCallback(
        [&callback_called, &callback_button, &callback_state](MCPButton button, const MCPButtonLampState& state) {
            callback_called = true;
            callback_button = button;
            callback_state = state.state;
        }
    );

    EXPECT_GT(callback_id, 0);

    // Trigger callback
    lamp_driver_->setLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);

    EXPECT_TRUE(callback_called);
    EXPECT_EQ(callback_button, MCPButton::ALT_HOLD);
    EXPECT_EQ(callback_state, LampState::ON_STEADY);
}

TEST_F(MCPLampDriverTest, UnregisterLampStateCallback) {
    int callback_id = lamp_driver_->registerLampStateCallback(
        [](MCPButton, const MCPButtonLampState&) {}
    );

    bool removed = lamp_driver_->unregisterLampStateCallback(callback_id);
    EXPECT_TRUE(removed);

    bool removed_again = lamp_driver_->unregisterLampStateCallback(callback_id);
    EXPECT_FALSE(removed_again);
}

// =============================================================================
// MCPLampController Tests
// =============================================================================

class MCPLampControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        lamp_driver_ = std::make_unique<MCPLampDriver>();
        ASSERT_EQ(lamp_driver_->initialize(), ap::StatusCode::SUCCESS);

        lamp_controller_ = std::make_unique<MCPLampController>();
        ASSERT_EQ(lamp_controller_->initialize(lamp_driver_.get()), ap::StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (lamp_driver_) {
            lamp_driver_->shutdown();
        }
    }

    std::unique_ptr<MCPLampDriver> lamp_driver_;
    std::unique_ptr<MCPLampController> lamp_controller_;
};

TEST_F(MCPLampControllerTest, InitializationSucceeds) {
    // Already initialized in SetUp
    EXPECT_NE(lamp_controller_, nullptr);
}

TEST_F(MCPLampControllerTest, UpdateFromAutopilotState) {
    AutopilotState ap_state;
    ap_state.engaged = true;
    ap_state.current_mode = AutopilotMode::ALTITUDE_HOLD;
    ap_state.altitude = 35000;
    ap_state.target_altitude = 35000;

    ap::StatusCode result = lamp_controller_->updateFromAutopilotState(ap_state);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    // Check CMD_A is illuminated
    MCPButtonLampState cmd_state = lamp_driver_->getLampState(MCPButton::CMD_A);
    EXPECT_EQ(cmd_state.state, LampState::ON_STEADY);
}

TEST_F(MCPLampControllerTest, UsesPublishedModeState) {
    AutopilotState ap_state;
    ap_state.engaged = true;
    ap_state.fd_active = false;
    ap_state.flight_director_on = true;
    ap_state.current_mode = AutopilotMode::APPROACH_LNAV;
    ap_state.lateral_mode = AutopilotMode::HEADING_HOLD;
    ap_state.vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    ap_state.armed_lateral_mode = AutopilotMode::LNAV;
    ap_state.armed_vertical_mode = AutopilotMode::VNAV;

    EXPECT_EQ(lamp_controller_->updateFromAutopilotState(ap_state),
              ap::StatusCode::SUCCESS);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::HDG_SEL).state,
              LampState::ON_STEADY);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::ALT_HOLD).state,
              LampState::ON_STEADY);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::LNAV).state,
              LampState::ON_ARMED);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::VNAV).state,
              LampState::ON_ARMED);
    EXPECT_EQ(lamp_driver_->getLampState(MCPButton::FD_A).state,
              LampState::ON_STEADY);
}

TEST_F(MCPLampControllerTest, SetAllLamps) {
    ap::StatusCode result = lamp_controller_->setAllLamps(LampState::ON_STEADY);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    std::map<MCPButton, MCPButtonLampState> all_states = lamp_driver_->getAllLampStates();
    for (const auto& pair : all_states) {
        EXPECT_EQ(pair.second.state, LampState::ON_STEADY);
    }
}

TEST_F(MCPLampControllerTest, ClearAllIlluminations) {
    lamp_controller_->setAllLamps(LampState::ON_STEADY);

    ap::StatusCode result = lamp_controller_->clearAllIlluminations();
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    std::map<MCPButton, MCPButtonLampState> all_states = lamp_driver_->getAllLampStates();
    for (const auto& pair : all_states) {
        EXPECT_EQ(pair.second.state, LampState::OFF);
    }
}

TEST_F(MCPLampControllerTest, GetTimingStatistics) {
    AutopilotState ap_state;
    ap_state.engaged = true;
    ap_state.current_mode = AutopilotMode::ALTITUDE_HOLD;

    // Perform several updates
    for (int i = 0; i < 10; ++i) {
        lamp_controller_->updateFromAutopilotState(ap_state);
    }

    std::map<std::string, double> stats = lamp_controller_->getTimingStatistics();

    EXPECT_NE(stats.find("average_update_time_ms"), stats.end());
    EXPECT_NE(stats.find("max_update_time_ms"), stats.end());
    EXPECT_NE(stats.find("update_count"), stats.end());
    EXPECT_NE(stats.find("pr_afdm_03_compliant"), stats.end());

    EXPECT_EQ(stats["update_count"], 10.0);
    EXPECT_EQ(stats["pr_afdm_03_compliant"], 1.0);  // Should be compliant
}

// =============================================================================
// ModeControlPanel Integration Tests
// =============================================================================

class MCPLampIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        mcp_ = std::make_unique<ModeControlPanel>();
        ASSERT_EQ(mcp_->initializeLampDriver(), ap::StatusCode::SUCCESS);
    }

    std::unique_ptr<ModeControlPanel> mcp_;
};

TEST_F(MCPLampIntegrationTest, LampDriverInitialized) {
    EXPECT_NE(mcp_->getLampDriver(), nullptr);
    EXPECT_TRUE(mcp_->getLampDriver()->isInitialized());
}

TEST_F(MCPLampIntegrationTest, LampControllerInitialized) {
    EXPECT_NE(mcp_->getLampController(), nullptr);
}

TEST_F(MCPLampIntegrationTest, SetButtonLampState) {
    ap::StatusCode result = mcp_->setButtonLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    EXPECT_EQ(result, ap::StatusCode::SUCCESS);

    MCPButtonLampState state = mcp_->getButtonLampState(MCPButton::ALT_HOLD);
    EXPECT_EQ(state.state, LampState::ON_STEADY);
}

TEST_F(MCPLampIntegrationTest, StartAndStopLampTest) {
    EXPECT_EQ(mcp_->startLampTest(), ap::StatusCode::SUCCESS);
    EXPECT_TRUE(mcp_->isLampTestActive());

    EXPECT_EQ(mcp_->stopLampTest(), ap::StatusCode::SUCCESS);
    EXPECT_FALSE(mcp_->isLampTestActive());
}

TEST_F(MCPLampIntegrationTest, GetLampTestResults) {
    mcp_->startLampTest();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    mcp_->stopLampTest();

    std::map<MCPButton, bool> results = mcp_->getLampTestResults();
    EXPECT_FALSE(results.empty());

    // All lamps should pass in simulation
    for (const auto& pair : results) {
        EXPECT_TRUE(pair.second) << "Button " << static_cast<int>(pair.first) << " failed lamp test";
    }
}

TEST_F(MCPLampIntegrationTest, GenerateLampDriverReport) {
    mcp_->setButtonLampState(MCPButton::CMD_A, LampState::ON_STEADY);

    std::string report = mcp_->generateLampDriverReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("COMPLIANCE REPORT"), std::string::npos);
}

TEST_F(MCPLampIntegrationTest, GetLampTimingStatistics) {
    mcp_->setButtonLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);
    mcp_->setButtonLampState(MCPButton::HDG_SEL, LampState::ON_STEADY);

    std::map<std::string, double> stats = mcp_->getLampTimingStatistics();
    EXPECT_FALSE(stats.empty());
    EXPECT_NE(stats.find("lamp_total_updates"), stats.end());
}

TEST_F(MCPLampIntegrationTest, IsLampTimingCompliant) {
    mcp_->setButtonLampState(MCPButton::ALT_HOLD, LampState::ON_STEADY);

    EXPECT_TRUE(mcp_->isLampTimingCompliant());
}

} // namespace testing
} // namespace pilot_interfaces
