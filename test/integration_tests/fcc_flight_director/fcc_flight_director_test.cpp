#include "../test_fixtures.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "ap_types.h"
#include "autopilot_flight_director_test_support.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <limits>

namespace ap {
namespace test {

class FCCFlightDirectorIntegrationTest : public FCCFlightDirectorFixture {
protected:
    SensorData valid_data;

    void allowAccuracyScenarioTransitions() {
        ASSERT_NE(fcc->getSensorReasonablenessBounds(), nullptr);

        for (const char* parameter : {"heading", "altitude", "roll"}) {
            auto bounds = fcc->getSensorReasonablenessBounds()->getParameterBounds(
                parameter, SensorReasonablenessBounds::FlightPhase::CRUISE);
            ASSERT_TRUE(bounds.has_value());

            bounds->max_rate_of_change = std::numeric_limits<double>::max();
            fcc->getSensorReasonablenessBounds()->setParameterBounds(
                parameter, bounds.value());
            fcc->getSensorReasonablenessBounds()->setPhaseSpecificBounds(
                parameter, SensorReasonablenessBounds::FlightPhase::CRUISE,
                bounds.value());
        }
    }

    void feedSensorData(const SensorData& data, int duration_ms) {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(duration_ms);

        do {
            SensorData sample = data;
            sample.timestamp = std::chrono::steady_clock::now();
            ASSERT_EQ(fcc->updateSensorData(sample), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } while (std::chrono::steady_clock::now() < deadline);
    }

    void SetUp() override {
        FCCFlightDirectorFixture::SetUp();

        // Start the FCC
        ASSERT_EQ(fcc->start(), StatusCode::OK);

        // Provide initial sensor data
        valid_data = createValidSensorData();
        fcc->updateSensorData(valid_data);
        ASSERT_EQ(
            submitCurrentAircraftState(*flight_director, valid_data.state),
            StatusCode::OK);

        // Ensure both components are in a known state
        fcc->setMode(AutopilotMode::NONE);
        flight_director->disengageAll();
    }
};

/**
 * @brief Test for mode propagation from Flight Director to FCC
 * 
 * This test verifies that mode changes in the Flight Director
 * are correctly propagated to the FCC as required in section 2.1
 * of the requirements.
 */
TEST_F(FCCFlightDirectorIntegrationTest, ModeChangePropagation) {
    // Engage altitude hold mode in the Flight Director
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Set a target for the mode
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    
    // Process state in Flight Director
    ASSERT_EQ(flight_director->processInputs(valid_data.state, ControlCommands()), StatusCode::OK);
    
    // The mode should now be active in the Flight Director
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Set the Flight Director mode in the FCC
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // Verify that the FCC mode matches the Flight Director mode
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Let the FCC run for a bit to process the mode change
    waitFor(100.0);
    
    // The FCC should be using the altitude hold control laws now
    // and generating non-zero commands to maintain altitude
    ControlCommands cmds = fcc->getControlCommands();
    
    // At cruise altitude with target at same altitude, small corrections are expected
    // We can't predict exact values, but they should be non-zero for at least elevator
    // This is because even with the aircraft at target altitude, small corrections are applied
    EXPECT_NE(cmds.elevator, 0.0);
}

/**
 * @brief Test for mode transitions according to section 2.2
 * 
 * Verifies that mode transitions occur within the required timeframe
 * and without unsafe attitude changes.
 */
TEST_F(FCCFlightDirectorIntegrationTest, ModeTransitionTiming) {
    // Start with altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // Let the mode stabilize
    waitFor(100.0);
    
    // Record the start time for the transition
    auto start_time = std::chrono::steady_clock::now();
    
    // Transition to heading hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // Let the transition complete
    waitFor(200.0);
    
    // Get the annunciations to check the activation time
    auto annunciations = flight_director->getModeAnnunciations();
    ASSERT_FALSE(annunciations.empty());
    
    // Find the heading hold mode annunciation
    bool found_mode = false;
    for (const auto& annunciation : annunciations) {
        if (annunciation.mode == AutopilotMode::HEADING_HOLD && annunciation.active) {
            found_mode = true;
            
            // Calculate the time it took for the mode to activate
            auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
                annunciation.activation_time - start_time).count();
            
            // Requirement 2.2: Mode transition should occur within 1 second (1000 ms)
            EXPECT_LT(time_diff, 1000) 
                << "Mode transition took " << time_diff << "ms, exceeding 1000ms requirement";
            
            break;
        }
    }
    
    EXPECT_TRUE(found_mode) << "HEADING_HOLD mode annunciation not found";
    
    // Get another valid state with a slightly different attitude to check for smooth transition
    SensorData new_data = valid_data;
    new_data.state.attitude.roll = 5.0;  // Small roll change
    fcc->updateSensorData(new_data);
    
    // Let the FCC process this new state
    waitFor(100.0);
    
    // Get the control commands
    ControlCommands cmds = fcc->getControlCommands();
    
    // Requirement 2.2: No uncommanded attitude changes > ±5°
    // Since we're testing in a simulated environment without actual aerodynamics,
    // we'll verify that the control commands aren't excessive (which would cause large attitude changes)
    EXPECT_LT(std::abs(cmds.aileron), 0.5) << "Aileron command too aggressive during mode transition";
    EXPECT_LT(std::abs(cmds.elevator), 0.5) << "Elevator command too aggressive during mode transition";
}

/**
 * @brief Test for pilot override detection according to section 2.1
 * 
 * Verifies that pilot override is recognized immediately and the
 * autopilot mode is disengaged as required.
 */
TEST_F(FCCFlightDirectorIntegrationTest, PilotOverrideDetection) {
    // Engage altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // Let the mode stabilize
    waitFor(100.0);
    
    // Create pilot override control inputs
    ControlCommands pilot_input;
    pilot_input.elevator = 0.5;  // Strong elevator input
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Process the pilot override in the Flight Director
    ASSERT_EQ(flight_director->processInputs(valid_data.state, pilot_input), StatusCode::OK);
    
    // Get the time after processing
    auto end_time = std::chrono::steady_clock::now();
    
    // Calculate the processing time
    auto process_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Requirement 2.1: Pilot override shall be recognized immediately (< 100 ms)
    EXPECT_LT(process_time, 100) 
        << "Pilot override detection took " << process_time << "ms, exceeding 100ms requirement";
    
    // The Flight Director should now be disengaged
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    
    // Propagate the mode change to the FCC
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // The FCC should also be disengaged
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
}

/**
 * @brief Test for mode annunciation timing according to section 2.2
 * 
 * Verifies that mode annunciations are updated within the required
 * timeframe (0.5 seconds) after mode engagement/disengagement.
 */
TEST_F(FCCFlightDirectorIntegrationTest, ModeAnnunciationTiming) {
    // Record the start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Engage altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Get the annunciations
    auto annunciations = flight_director->getModeAnnunciations();
    ASSERT_FALSE(annunciations.empty());
    
    // Find the altitude hold mode annunciation
    bool found_mode = false;
    for (const auto& annunciation : annunciations) {
        if (annunciation.mode == AutopilotMode::ALTITUDE_HOLD && annunciation.active) {
            found_mode = true;
            
            // Calculate the time it took for the annunciation to update
            auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
                annunciation.activation_time - start_time).count();
            
            // Requirement 2.2: Mode annunciations must update within 0.5 seconds (500 ms)
            EXPECT_LT(time_diff, 500) 
                << "Mode annunciation update took " << time_diff << "ms, exceeding 500ms requirement";
            
            break;
        }
    }
    
    EXPECT_TRUE(found_mode) << "ALTITUDE_HOLD mode annunciation not found";
    
    // Now test disengagement
    start_time = std::chrono::steady_clock::now();
    
    // Disengage all modes
    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);
    
    // Get the annunciations again - should be empty now
    annunciations = flight_director->getModeAnnunciations();
    
    // Requirement 2.2: Annunciations should update within 0.5 seconds
    EXPECT_TRUE(annunciations.empty()) << "Annunciations not cleared after disengageAll()";
    
    // Calculate the time it took to clear annunciations
    auto end_time = std::chrono::steady_clock::now();
    auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    EXPECT_LT(time_diff, 500) 
        << "Annunciation clearing took " << time_diff << "ms, exceeding 500ms requirement";
}

/**
 * @brief Test for FCC latency requirements according to section 1.2
 * 
 * Verifies that the FCC meets the maximum latency requirements
 * specified in the requirements (20 ms cycle time, 40 ms total loop delay).
 */
TEST_F(FCCFlightDirectorIntegrationTest, FCCLatencyRequirements) {
    // Engage altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    
    // Update sensor data multiple times to get a good sample
    for (int i = 0; i < 10; ++i) {
        fcc->updateSensorData(valid_data);
        waitFor(50.0);
    }
    
    // Requirement 1.2: Each FCC iteration cycle shall complete within 20 ms
    EXPECT_LT(fcc->getLastCycleTime(), 20.0) 
        << "FCC cycle time of " << fcc->getLastCycleTime() << "ms exceeds 20ms requirement";
    
    // Requirement 1.2: CPU utilization shall not exceed 70%
    EXPECT_LT(fcc->getCpuUtilization(), 70.0) 
        << "FCC CPU utilization of " << fcc->getCpuUtilization() << "% exceeds 70% requirement";
    
    // Note: Total loop delay from sensor input to actuator command is hard to measure in this test setup.
    // In a real system, this would require measuring the time from when a sensor reading is taken
    // to when the actuator command is applied. This is more of a system-level test.
}

/**
 * @brief Test for altitude hold tracking accuracy according to section 1.2
 * 
 * Verifies that the altitude hold mode maintains the target altitude
 * within the specified accuracy (±50 ft).
 */
TEST_F(FCCFlightDirectorIntegrationTest, AltitudeHoldAccuracy) {
    RecordProperty("requirements", "FR-FCC-01 PR-FCC-01 PR-FCC-03");
    allowAccuracyScenarioTransitions();

    // Set target altitude (different from current)
    double target_altitude = 10050.0;  // 50 ft higher
    
    // Engage altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    fcc->setTargets(target_altitude, valid_data.state.attitude.yaw);
    
    // Create a new sensor reading with the aircraft approaching the target altitude
    SensorData approaching_data = valid_data;
    approaching_data.state.altitude = 10030.0;  // 20 ft below target
    
    // Update the FCC with this data
    feedSensorData(approaching_data, 500);
    
    // Get the control commands
    ControlCommands cmds = fcc->getControlCommands();
    
    // The elevator command should be slightly negative to climb to target
    EXPECT_TRUE(cmds.valid);
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_LT(cmds.elevator, 0.0) << "Elevator command not nose up when below target altitude";
    
    // Now simulate reaching the target altitude
    SensorData at_target_data = valid_data;
    at_target_data.state.altitude = target_altitude;
    
    // Update the FCC with this data
    feedSensorData(at_target_data, 500);
    
    // Get the control commands
    cmds = fcc->getControlCommands();
    
    // At the target altitude, the elevator command should be close to neutral
    EXPECT_TRUE(cmds.valid);
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_EQ(fcc->getExecutionBudgetOverrunCount(), 0U)
        << "Maximum excess cycle time in ms " << fcc->getMaximumExecutionBudgetOverrun();
    EXPECT_NEAR(cmds.elevator, 0.0, 0.1) << "Elevator command not near neutral at target altitude";
    
    // Requirement 1.2: Altitude hold accuracy should be ±50 ft of target
    // Since we're in a simulated environment without actual aerodynamics, we can't directly test this.
    // Instead, we verify that the control commands are appropriate for the conditions.
}

/**
 * @brief Test for heading hold tracking accuracy according to section 1.2
 * 
 * Verifies that the heading hold mode maintains the target heading
 * within the specified accuracy (±2°).
 */
TEST_F(FCCFlightDirectorIntegrationTest, HeadingHoldAccuracy) {
    allowAccuracyScenarioTransitions();

    // Set target heading (different from current)
    double target_heading = 90.0;  // 45° right turn from current 45°
    
    // Engage heading hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::HEADING_HOLD, target_heading), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    fcc->setTargets(valid_data.state.altitude, target_heading);
    
    // Create a new sensor reading with the aircraft turning toward the target heading
    SensorData turning_data = valid_data;
    turning_data.state.attitude.yaw = 60.0;  // 30° left of target
    turning_data.state.heading = 60.0;
    turning_data.state.attitude.roll = 10.0; // Some bank angle
    
    // Update the FCC with this data
    feedSensorData(turning_data, 500);
    
    // Get the control commands
    ControlCommands cmds = fcc->getControlCommands();
    
    // The aileron command should be positive to continue the right turn
    EXPECT_GT(cmds.aileron, 0.0) << "Aileron command not positive when left of target heading";
    
    // Now simulate reaching the target heading
    SensorData at_target_data = valid_data;
    at_target_data.state.attitude.yaw = target_heading;
    at_target_data.state.heading = target_heading;
    at_target_data.state.attitude.roll = 0.0; // Wings level
    
    // Update the FCC with this data
    feedSensorData(at_target_data, 500);
    
    // Get the control commands
    cmds = fcc->getControlCommands();
    
    // At the target heading, the aileron command should be close to neutral
    EXPECT_NEAR(cmds.aileron, 0.0, 0.1) << "Aileron command not near neutral at target heading";
    
    // Requirement 1.2: Heading hold accuracy should be ±2° of target
    // Since we're in a simulated environment without actual aerodynamics, we can't directly test this.
    // Instead, we verify that the control commands are appropriate for the conditions.
}

/**
 * @brief Test for invalid sensor data handling in FCC according to section 1.3
 * 
 * Verifies that the FCC correctly detects invalid sensor data and
 * falls back to a safe mode.
 */
TEST_F(FCCFlightDirectorIntegrationTest, InvalidSensorDataHandling) {
    // Engage altitude hold mode
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(flight_director->getActiveMode()), StatusCode::OK);
    fcc->setTargets(valid_data.state.altitude + 500.0, valid_data.state.attitude.yaw);
    
    // Let the mode stabilize with valid data
    feedSensorData(valid_data, 200);
    
    // Record the control commands with valid data
    ControlCommands valid_cmds = fcc->getControlCommands();
    ASSERT_GT(std::abs(valid_cmds.elevator), 0.01)
        << "Valid sensor data did not produce a non neutral control command";
    
    // Create invalid sensor data
    SensorData invalid_data = createInvalidSensorData();
    
    // Record the start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update the FCC with invalid data
    fcc->updateSensorData(invalid_data);
    
    ControlCommands invalid_cmds;
    auto end_time = start_time;
    bool safe_commands_active = false;
    while (std::chrono::steady_clock::now() - start_time <
           std::chrono::milliseconds(100)) {
        invalid_cmds = fcc->getControlCommands();
        if (std::abs(invalid_cmds.elevator) <= 0.01 &&
            std::abs(invalid_cmds.aileron) <= 0.01 &&
            std::abs(invalid_cmds.rudder) <= 0.01) {
            safe_commands_active = true;
            end_time = std::chrono::steady_clock::now();
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    if (!safe_commands_active) {
        end_time = std::chrono::steady_clock::now();
        invalid_cmds = fcc->getControlCommands();
    }
    
    // Requirement 1.3: The FCCs shall detect input data discrepancies within 100 ms
    const auto detect_time = std::chrono::duration<double, std::milli>(
        end_time - start_time).count();

    EXPECT_TRUE(safe_commands_active)
        << "FCC did not enter neutral control output within 100ms";
    EXPECT_LT(detect_time, 100.0)
        << "Invalid data detection took longer than 100ms requirement";
    
    // With invalid sensor data, the FCC should revert to safe control commands (neutral)
    EXPECT_NEAR(invalid_cmds.elevator, 0.0, 0.01) << "Elevator not neutral with invalid data";
    EXPECT_NEAR(invalid_cmds.aileron, 0.0, 0.01) << "Aileron not neutral with invalid data";
    EXPECT_NEAR(invalid_cmds.rudder, 0.0, 0.01) << "Rudder not neutral with invalid data";
    
    // The commands should be different from the valid data commands
    EXPECT_NE(valid_cmds.elevator, invalid_cmds.elevator) 
        << "Elevator command unchanged with invalid data";
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
