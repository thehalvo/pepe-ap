#include <gtest/gtest.h>
#include "control_surface_actuator_manager.h"
#include "control_surface_mixer.h"
#include "aircraft_configuration.h"
#include <cmath>
#include <vector>

using namespace ap;

/**
 * @brief Test fixture for PR-FCC-07 Actuator Command Resolution verification
 *
 * These tests verify that the system maintains actuator command resolution
 * of at least 0.1 degrees of control surface deflection as required by PR-FCC-07.
 *
 * DO-178C DAL A verification requirements are addressed through:
 * - Boundary value testing at resolution limits
 * - Quantization accuracy verification
 * - Metrics tracking validation
 * - Certification report compliance checks
 */
class ActuatorCommandResolutionTest : public ::testing::Test {
protected:
    void SetUp() override {
        actuator_manager_ = std::make_unique<ControlSurfaceActuatorManager>();
        // Exercise all frame fields on accepting simulated paths, including boundary inputs.
        using Surface = ControlSurfaceType;
        for (const auto surface : {
                 Surface::ELEVATOR_LEFT, Surface::ELEVATOR_RIGHT, Surface::HORIZONTAL_STABILIZER,
                 Surface::AILERON_LEFT, Surface::AILERON_RIGHT, Surface::RUDDER_UPPER,
                 Surface::RUDDER_LOWER, Surface::SPOILER_LEFT, Surface::SPOILER_RIGHT,
                 Surface::ELEVON_LEFT, Surface::ELEVON_RIGHT,
                 Surface::FLAPERON_LEFT, Surface::FLAPERON_RIGHT}) {
            ActuatorConfig config;
            config.actuator_id = "resolution_" + std::to_string(static_cast<int>(surface));
            config.bus_device = "SIMULATED_CONTROL_SURFACE_BUS";
            config.min_position = -30.0;
            config.max_position = 30.0;
            config.max_rate = 30.0;
            ASSERT_EQ(actuator_manager_->addActuator(
                          surface, ActuatorInterfaceFactory::createActuator(config)),
                      StatusCode::OK);
        }
        ASSERT_EQ(actuator_manager_->initialize(), StatusCode::OK);
        actuator_manager_->resetResolutionMetrics();
    }

    void TearDown() override {
        actuator_manager_.reset();
    }

    /**
     * @brief Helper to check if a value is quantized to 0.1 degree resolution
     */
    bool isQuantizedToResolution(double value) {
        const double resolution = ControlSurfaceActuatorManager::getCommandResolution();
        double scaled = value / resolution;
        double rounded = std::round(scaled);
        return std::abs(scaled - rounded) < 1e-9;
    }

    std::unique_ptr<ControlSurfaceActuatorManager> actuator_manager_;
};

/**
 * @brief Test: Verify command resolution constant is 0.1 degrees
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, ResolutionConstantValue) {
    EXPECT_DOUBLE_EQ(ACTUATOR_COMMAND_RESOLUTION_DEG, 0.1);
    EXPECT_DOUBLE_EQ(ControlSurfaceActuatorManager::getCommandResolution(), 0.1);
}

/**
 * @brief Test: Verify exact multiple values are not modified by quantization
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, ExactMultiplesUnchanged) {
    // Test exact multiples of 0.1 degrees
    std::vector<double> exact_multiples = {
        0.0, 0.1, 0.2, 0.5, 1.0, 2.5, 5.0, 10.0, 15.0, 20.0, 25.0,
        -0.1, -0.2, -0.5, -1.0, -2.5, -5.0, -10.0, -15.0, -20.0, -25.0
    };

    ControlSurfaceDeflections deflections;
    for (double value : exact_multiples) {
        deflections.elevator_left = value;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        ASSERT_FALSE(commands.empty());

        // Find elevator left command
        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_DOUBLE_EQ(cmd.command.position, value)
                    << "Exact multiple " << value << " was modified";
            }
        }
    }
}

/**
 * @brief Test: Verify values between resolution steps are quantized correctly
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, IntermediateValuesQuantized) {
    // Test values between resolution steps
    struct TestCase {
        double input;
        double expected_output;
    };

    std::vector<TestCase> test_cases = {
        {0.04, 0.0},    // Rounds down
        {0.05, 0.1},    // Rounds up (standard rounding)
        {0.06, 0.1},    // Rounds up
        {0.14, 0.1},    // Rounds down
        {0.15, 0.2},    // Rounds up
        {0.16, 0.2},    // Rounds up
        {5.33, 5.3},    // Rounds down
        {5.35, 5.4},    // Rounds up
        {5.38, 5.4},    // Rounds up
        {-0.04, 0.0},   // Rounds to zero
        {-0.05, -0.1},  // Rounds away from zero
        {-0.06, -0.1},  // Rounds away from zero
        {-5.33, -5.3},  // Rounds toward zero
        {-5.35, -5.4},  // Rounds away from zero
    };

    for (const auto& tc : test_cases) {
        actuator_manager_->resetResolutionMetrics();

        ControlSurfaceDeflections deflections;
        deflections.elevator_left = tc.input;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        ASSERT_FALSE(commands.empty());

        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_NEAR(cmd.command.position, tc.expected_output, 1e-9)
                    << "Input " << tc.input << " expected " << tc.expected_output
                    << " but got " << cmd.command.position;
            }
        }
    }
}

/**
 * @brief Test: Verify all command outputs are multiples of 0.1 degrees
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, AllOutputsMultipleOfResolution) {
    // Test a range of arbitrary input values
    std::vector<double> test_values = {
        0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09,
        1.11, 2.22, 3.33, 4.44, 5.55, 6.66, 7.77, 8.88, 9.99,
        -1.11, -2.22, -3.33, -4.44, -5.55, -6.66, -7.77, -8.88, -9.99,
        12.345, -12.345, 20.001, -20.001, 0.001, -0.001
    };

    for (double input : test_values) {
        ControlSurfaceDeflections deflections;
        deflections.aileron_left = input;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();

        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::AILERON_LEFT) {
                EXPECT_TRUE(isQuantizedToResolution(cmd.command.position))
                    << "Output " << cmd.command.position << " for input " << input
                    << " is not a multiple of " << ACTUATOR_COMMAND_RESOLUTION_DEG;
            }
        }
    }
}

/**
 * @brief Test: Verify maximum quantization adjustment is within half resolution
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, MaxQuantizationAdjustmentWithinBounds) {
    // Test values that should have maximum adjustment
    std::vector<double> max_adjustment_values = {
        0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75, 0.85, 0.95,
        -0.05, -0.15, -0.25, -0.35, -0.45, -0.55, -0.65, -0.75, -0.85, -0.95
    };

    for (double input : max_adjustment_values) {
        ControlSurfaceDeflections deflections;
        deflections.rudder_upper = input;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);
    }

    // Maximum adjustment should be at most 0.05 degrees (half of 0.1)
    const auto& metrics = actuator_manager_->getResolutionMetrics();
    EXPECT_LE(metrics.max_quantization_adjustment_deg,
              ACTUATOR_COMMAND_RESOLUTION_DEG / 2.0 + 1e-9)
        << "Maximum quantization adjustment exceeds half resolution";
}

/**
 * @brief Test: Verify resolution metrics are tracked correctly
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, ResolutionMetricsTracking) {
    actuator_manager_->resetResolutionMetrics();

    // Send commands that require quantization
    ControlSurfaceDeflections deflections;

    // First command: exact multiple (no modification)
    deflections.elevator_left = 5.0;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    // Second command: requires quantization
    deflections.elevator_left = 5.03;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    // Third command: exact multiple (no modification)
    deflections.elevator_left = 5.1;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    // Fourth command: requires quantization
    deflections.elevator_left = 5.17;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    const auto& metrics = actuator_manager_->getResolutionMetrics();

    // Should have processed multiple commands (each sendCommands processes multiple surfaces)
    EXPECT_GT(metrics.total_commands_quantized, 0);

    // At least some commands should have been modified
    EXPECT_GT(metrics.commands_modified_by_quantization, 0);

    // Accumulated error should be positive
    EXPECT_GT(metrics.accumulated_quantization_error_deg, 0.0);
}

/**
 * @brief Test: Verify resolution metrics reset
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, ResolutionMetricsReset) {
    // Generate some metrics
    ControlSurfaceDeflections deflections;
    deflections.elevator_left = 5.03;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    // Verify metrics are non-zero
    const auto& metrics_before = actuator_manager_->getResolutionMetrics();
    EXPECT_GT(metrics_before.total_commands_quantized, 0);

    // Reset metrics
    actuator_manager_->resetResolutionMetrics();

    // Verify metrics are cleared
    const auto& metrics_after = actuator_manager_->getResolutionMetrics();
    EXPECT_EQ(metrics_after.total_commands_quantized, 0);
    EXPECT_EQ(metrics_after.commands_modified_by_quantization, 0);
    EXPECT_DOUBLE_EQ(metrics_after.max_quantization_adjustment_deg, 0.0);
    EXPECT_DOUBLE_EQ(metrics_after.accumulated_quantization_error_deg, 0.0);
}

/**
 * @brief Test: Verify certification report includes PR-FCC-07 compliance
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, CertificationReportIncludesResolutionCompliance) {
    // Generate some activity
    ControlSurfaceDeflections deflections;
    deflections.elevator_left = 5.03;
    deflections.aileron_left = 10.17;
    deflections.rudder_upper = -3.08;
    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    // Get certification report
    std::string report = actuator_manager_->getCertificationReport();

    // Verify report contains PR-FCC-07 compliance information
    EXPECT_NE(report.find("PR-FCC-07"), std::string::npos)
        << "Report should mention PR-FCC-07";
    EXPECT_NE(report.find("Actuator Command Resolution"), std::string::npos)
        << "Report should mention Actuator Command Resolution";
    EXPECT_NE(report.find("0.1"), std::string::npos)
        << "Report should mention 0.1 degree resolution";
    EXPECT_NE(report.find("Commands Quantized"), std::string::npos)
        << "Report should include quantization statistics";
    EXPECT_NE(report.find("Compliance Status"), std::string::npos)
        << "Report should include compliance status";
    EXPECT_NE(report.find("COMPLIANT"), std::string::npos)
        << "Report should indicate compliance";
}

/**
 * @brief Test: Verify boundary values at position limits
 * Requirement: PR-FCC-07, FR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, BoundaryValueAtPositionLimits) {
    // Test values at typical control surface limits
    std::vector<double> boundary_values = {
        24.95, 24.99, 25.0, 25.01, 25.05,   // Near elevator max
        -24.95, -24.99, -25.0, -25.01, -25.05, // Near elevator min
        19.95, 19.99, 20.0, 20.01, 20.05,   // Near aileron max
        -19.95, -19.99, -20.0, -20.01, -20.05  // Near aileron min
    };

    for (double input : boundary_values) {
        ControlSurfaceDeflections deflections;
        deflections.elevator_left = input;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_TRUE(isQuantizedToResolution(cmd.command.position))
                    << "Boundary value " << input << " resulted in non-quantized output "
                    << cmd.command.position;
            }
        }
    }
}

/**
 * @brief Test: Verify very small deflection values are quantized correctly
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, SmallDeflectionQuantization) {
    // Test very small values that should round to zero or 0.1
    std::vector<std::pair<double, double>> small_values = {
        {0.001, 0.0},
        {0.01, 0.0},
        {0.02, 0.0},
        {0.03, 0.0},
        {0.04, 0.0},
        {0.049, 0.0},
        {0.051, 0.1},
        {0.06, 0.1},
        {0.09, 0.1},
        {-0.001, 0.0},
        {-0.04, 0.0},
        {-0.049, 0.0},
        {-0.051, -0.1},
        {-0.09, -0.1}
    };

    for (const auto& [input, expected] : small_values) {
        ControlSurfaceDeflections deflections;
        deflections.spoiler_left = input;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::SPOILER_LEFT) {
                EXPECT_NEAR(cmd.command.position, expected, 1e-9)
                    << "Small value " << input << " expected " << expected
                    << " but got " << cmd.command.position;
            }
        }
    }
}

/**
 * @brief Test: Verify quantization consistency across multiple calls
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, QuantizationConsistency) {
    // Same input should always produce same output
    const double test_value = 12.345;
    double first_output = 0.0;
    bool found_first = false;

    for (int i = 0; i < 100; i++) {
        ControlSurfaceDeflections deflections;
        deflections.elevator_left = test_value;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                if (!found_first) {
                    first_output = cmd.command.position;
                    found_first = true;
                } else {
                    EXPECT_DOUBLE_EQ(cmd.command.position, first_output)
                        << "Quantization produced inconsistent results on iteration " << i;
                }
            }
        }
    }

    EXPECT_TRUE(found_first);
    EXPECT_NEAR(first_output, 12.3, 1e-9);  // 12.345 rounds to 12.3
}

/**
 * @brief Test: Verify all control surface types receive quantized commands
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, AllSurfaceTypesQuantized) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-07");
    // Set arbitrary non-quantized values for all surfaces
    ControlSurfaceDeflections deflections;
    deflections.elevator_left = 5.03;
    deflections.elevator_right = 5.07;
    deflections.horizontal_stabilizer = 2.11;
    deflections.aileron_left = -8.17;
    deflections.aileron_right = 8.23;
    deflections.rudder_upper = -3.08;
    deflections.rudder_lower = -3.12;
    deflections.spoiler_left = 15.55;
    deflections.spoiler_right = 15.59;
    deflections.elevon_left = 7.77;
    deflections.elevon_right = 7.83;
    deflections.flaperon_left = 12.01;
    deflections.flaperon_right = 12.09;

    ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

    auto commands = actuator_manager_->getCurrentCommands();

    ASSERT_EQ(commands.size(), 13U);
    for (const auto& cmd : commands) {
        ASSERT_TRUE(cmd.command_valid);
        EXPECT_TRUE(isQuantizedToResolution(cmd.command.position))
            << "Surface type " << static_cast<int>(cmd.surface_type)
            << " has non-quantized position " << cmd.command.position;
    }
}

/**
 * @brief Test: Verify high-frequency command updates maintain resolution
 * Requirement: PR-FCC-07, FR-FCC-03 (50 Hz update rate)
 */
TEST_F(ActuatorCommandResolutionTest, HighFrequencyCommandUpdates) {
    // Simulate 50 Hz update rate for 1 second with varying deflections
    const int num_iterations = 50;
    double deflection = 0.0;
    const double increment = 0.53;  // Non-quantized increment

    for (int i = 0; i < num_iterations; i++) {
        ControlSurfaceDeflections deflections;
        deflections.elevator_left = deflection;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);

        auto commands = actuator_manager_->getCurrentCommands();
        for (const auto& cmd : commands) {
            if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_TRUE(isQuantizedToResolution(cmd.command.position))
                    << "Iteration " << i << ": position " << cmd.command.position
                    << " is not quantized for input " << deflection;
            }
        }

        deflection += increment;
        if (deflection > 25.0) {
            deflection = -25.0;
        }
    }

    // Verify metrics accumulated correctly
    const auto& metrics = actuator_manager_->getResolutionMetrics();
    EXPECT_GT(metrics.total_commands_quantized, 0);
}

/**
 * @brief Test: Verify quantization does not cause cumulative drift
 * Requirement: PR-FCC-07
 */
TEST_F(ActuatorCommandResolutionTest, NoCumulativeDrift) {
    // Start at a known quantized value
    double current_deflection = 10.0;

    // Apply many small increments that individually round to zero
    const double tiny_increment = 0.02;  // Should round to 0 each time
    const int num_increments = 100;

    for (int i = 0; i < num_increments; i++) {
        current_deflection += tiny_increment;

        ControlSurfaceDeflections deflections;
        deflections.elevator_left = current_deflection;
        ASSERT_EQ(actuator_manager_->sendCommands(deflections), StatusCode::OK);
    }

    // Final value should be properly quantized
    auto commands = actuator_manager_->getCurrentCommands();
    for (const auto& cmd : commands) {
        if (cmd.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
            EXPECT_TRUE(isQuantizedToResolution(cmd.command.position));

            // Expected: 10.0 + 100*0.02 = 12.0, which is already quantized
            EXPECT_NEAR(cmd.command.position, 12.0, 1e-9);
        }
    }
}

TEST_F(ActuatorCommandResolutionTest, PhysicalFailoverStepIsLimited) {
    ControlSurfaceDeflections baseline;
    baseline.elevator_left = 3.0;
    baseline.aileron_right = -4.0;
    baseline.rudder_upper = 1.0;
    ASSERT_EQ(actuator_manager_->sendCommands(baseline), StatusCode::OK);

    ControlSurfaceDeflections failover;
    failover.elevator_left = 10.0;
    failover.aileron_right = -10.0;
    failover.rudder_upper = 5.0;
    ASSERT_EQ(actuator_manager_->sendFailoverCommands(failover), StatusCode::OK);
    const auto feedback = actuator_manager_->getAllFeedback();
    const auto commands = actuator_manager_->getCurrentCommands();
    ASSERT_EQ(commands.size(), feedback.size());
    for (const auto& command : commands) {
        const auto& measurement = feedback.at(command.surface_type);
        ASSERT_TRUE(measurement.position_valid);
        EXPECT_DOUBLE_EQ(command.failover_reference_position, measurement.actual_position);
        EXPECT_LE(std::abs(command.command.position - measurement.actual_position),
                  ControlSurfaceActuatorManager::getFailoverTransientLimit() + 1e-9);
        if (command.surface_type == ControlSurfaceType::ELEVATOR_LEFT ||
            command.surface_type == ControlSurfaceType::AILERON_RIGHT ||
            command.surface_type == ControlSurfaceType::RUDDER_UPPER) {
            EXPECT_TRUE(command.failover_transient_constrained);
        }
    }

    const auto& metrics = actuator_manager_->getFailoverTransientMetrics();
    EXPECT_EQ(metrics.failover_events, 1U);
    EXPECT_GT(metrics.constrained_commands, 0U);
    EXPECT_LE(
        metrics.max_applied_step_deg,
        ControlSurfaceActuatorManager::getFailoverTransientLimit() + 1e-9);
    EXPECT_TRUE(metrics.all_steps_within_limit);
}

TEST(PhysicalFailoverWindowTest, RequiresSettledFeedbackAfterTheLastCommand) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "SR-FCC-07 VR-FCC-04");
    failover::TransferWindow unstarted;
    const TimePoint start{};
    EXPECT_FALSE(unstarted.canRelease(start + 101ms, start + 99ms, true));

    failover::TransferWindow window;
    window.start(start);
    EXPECT_FALSE(window.canRelease(start + 99ms, start + 50ms, true));
    EXPECT_FALSE(window.canRelease(start + 101ms, start - 1ms, true));
    EXPECT_FALSE(window.canRelease(start + 101ms, start + 99ms, false));
    EXPECT_FALSE(window.canRelease(start + 100ms, start + 100ms, true));
    EXPECT_TRUE(window.canRelease(start + 100ms, start + 99ms, true));

    window.start(start + 200ms);
    EXPECT_FALSE(window.canRelease(start + 299ms, start + 298ms, true));
    EXPECT_TRUE(window.canRelease(start + 300ms, start + 299ms, true));
}

TEST_F(ActuatorCommandResolutionTest, PhysicalFailoverWindowRetainsMeasuredOriginUntilRelease) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceDeflections baseline;
    ASSERT_EQ(actuator_manager_->sendCommands(baseline), StatusCode::OK);
    ControlSurfaceDeflections target;
    target.elevator_left = 10.0;
    ASSERT_EQ(actuator_manager_->sendFailoverCommands(target), StatusCode::OK);
    const auto measurement = actuator_manager_->getFeedback(ControlSurfaceType::ELEVATOR_LEFT);
    ASSERT_TRUE(measurement.position_valid);
    const auto measured_origin = measurement.actual_position;
    ASSERT_TRUE(actuator_manager_->getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(actuator_manager_->getLastAcceptedDeflections()->elevator_left, 2.0);

    ASSERT_EQ(actuator_manager_->sendFailoverCommands(target), StatusCode::OK);
    for (const double requested_position : {10.0, 15.0, -15.0}) {
        target.elevator_left = requested_position;
        ASSERT_EQ(actuator_manager_->sendCommands(target), StatusCode::OK);
        for (const auto& command : actuator_manager_->getCurrentCommands()) {
            if (command.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_DOUBLE_EQ(command.failover_reference_position, measured_origin);
                EXPECT_LE(std::abs(command.command.position - measured_origin),
                          ControlSurfaceActuatorManager::getFailoverTransientLimit() + 1e-9);
                EXPECT_TRUE(command.failover_transient_constrained);
            }
        }
    }

    const auto& metrics = actuator_manager_->getFailoverTransientMetrics();
    EXPECT_EQ(metrics.failover_events, 2U);
    EXPECT_LE(metrics.max_applied_step_deg,
              ControlSurfaceActuatorManager::getFailoverTransientLimit() + 1e-9);
    EXPECT_TRUE(metrics.all_steps_within_limit);
}

TEST_F(ActuatorCommandResolutionTest, OrdinaryCommandsAreNotFailoverLimited) {
    ControlSurfaceDeflections baseline;
    ASSERT_EQ(actuator_manager_->sendCommands(baseline), StatusCode::OK);

    ControlSurfaceDeflections ordinary;
    ordinary.elevator_left = 10.0;
    ASSERT_EQ(actuator_manager_->sendCommands(ordinary), StatusCode::OK);

    const auto commands = actuator_manager_->getCurrentCommands();
    for (const auto& command : commands) {
        if (command.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
            EXPECT_DOUBLE_EQ(command.command.position, 10.0);
            EXPECT_FALSE(command.failover_transient_constrained);
        }
    }
    EXPECT_EQ(actuator_manager_->getFailoverTransientMetrics().failover_events, 0U);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
