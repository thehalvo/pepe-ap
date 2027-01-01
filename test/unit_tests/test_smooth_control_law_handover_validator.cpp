#include <gtest/gtest.h>
#include "smooth_control_law_handover_validator.h"
#include <thread>
#include <chrono>
#include <cmath>
#include <limits>

using namespace ap;
using namespace std::chrono_literals;

/**
 * @brief Test fixture for smooth control law handover validation tests
 */
class SmoothControlLawHandoverValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create validator with test configuration
        HandoverValidationConfig config;
        config.max_attitude_deviation_deg = 5.0;
        config.deviation_rate_limit_deg_per_s = 10.0;
        config.sampling_interval = 10ms;
        config.max_handover_duration = 3000ms;
        config.enable_real_time_alerts = true;
        config.enable_predictive_monitoring = true;
        config.log_detailed_telemetry = false;  // Reduce noise in tests

        validator = std::make_unique<SmoothControlLawHandoverValidator>(config);
        validator->initialize();

        // Set up baseline attitude
        baseline_attitude = {0.0, 0.0, 0.0};  // Level flight

        // Reset tracking variables
        start_callback_count = 0;
        complete_callback_count = 0;
        violation_callback_count = 0;
        last_completion_success = false;
        last_violation_data = AttitudeDeviationData{};

        // Register test callbacks
        validator->registerHandoverStartCallback(
            [this](AutopilotMode from, AutopilotMode to) {
                start_callback_count++;
            });

        validator->registerHandoverCompleteCallback(
            [this](AutopilotMode from, AutopilotMode to, bool success) {
                complete_callback_count++;
                last_completion_success = success;
            });

        validator->registerConstraintViolationCallback(
            [this](const AttitudeDeviationData& violation) {
                violation_callback_count++;
                last_violation_data = violation;
            });
    }

    // Test helpers
    void simulateSmoothTransition(double final_pitch, double final_roll, double final_yaw,
                                 std::chrono::milliseconds duration) {
        const int steps = duration.count() / 10;  // 10ms per step
        const double pitch_step = final_pitch / steps;
        const double roll_step = final_roll / steps;
        const double yaw_step = final_yaw / steps;

        Attitude current = baseline_attitude;

        for (int i = 0; i < steps; i++) {
            current.pitch += pitch_step;
            current.roll += roll_step;
            current.yaw += yaw_step;

            validator->updateAttitude(current);
            std::this_thread::sleep_for(10ms);
        }
    }

    void simulateAbruptTransition(double pitch_change, double roll_change, double yaw_change) {
        Attitude current = baseline_attitude;
        current.pitch += pitch_change;
        current.roll += roll_change;
        current.yaw += yaw_change;

        validator->updateAttitude(current);
    }

    // Test fixture members
    std::unique_ptr<SmoothControlLawHandoverValidator> validator;
    Attitude baseline_attitude;
    int start_callback_count;
    int complete_callback_count;
    int violation_callback_count;
    bool last_completion_success;
    AttitudeDeviationData last_violation_data;
};

// Test Cases

TEST_F(SmoothControlLawHandoverValidatorTest, InitializationTest) {
    EXPECT_FALSE(validator->isHandoverInProgress());
    EXPECT_EQ(validator->getHandoverProgress(), 0.0);

    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 0);
    EXPECT_EQ(metrics.successful_handovers, 0);
    EXPECT_EQ(metrics.failed_handovers, 0);
}

TEST_F(SmoothControlLawHandoverValidatorTest, StartHandoverTest) {
    StatusCode result = validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude,
        FlightPhase::CRUISE);

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(validator->isHandoverInProgress());
    EXPECT_EQ(start_callback_count, 1);

    // Starting another handover should fail
    result = validator->startHandover(
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        baseline_attitude);

    EXPECT_EQ(result, StatusCode::ERROR_INVALID_STATE);
}

TEST_F(SmoothControlLawHandoverValidatorTest, SmoothTransitionWithinLimitsTest) {
    // Start handover
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);

    // Simulate smooth transition within limits (4° each axis over 1 second)
    simulateSmoothTransition(4.0, -4.0, 4.0, 1000ms);

    // Complete handover
    StatusCode result = validator->completeHandover();

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(last_completion_success);
    EXPECT_EQ(violation_callback_count, 0);
    EXPECT_FALSE(validator->isHandoverInProgress());

    // Check metrics
    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1);
    EXPECT_EQ(metrics.successful_handovers, 1);
    EXPECT_EQ(metrics.failed_handovers, 0);
    EXPECT_LE(metrics.worst_case_pitch_deviation, 5.0);
    EXPECT_LE(metrics.worst_case_roll_deviation, 5.0);
    EXPECT_LE(metrics.worst_case_yaw_deviation, 5.0);
}

TEST_F(SmoothControlLawHandoverValidatorTest, PitchViolationTest) {
    // Start handover
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        baseline_attitude);

    // Simulate pitch violation (6° sudden change)
    simulateAbruptTransition(6.0, 0.0, 0.0);

    EXPECT_EQ(violation_callback_count, 1);
    EXPECT_GT(std::abs(last_violation_data.pitch_deviation), 5.0);

    // Complete handover
    StatusCode result = validator->completeHandover();

    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
    EXPECT_FALSE(last_completion_success);

    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.failed_handovers, 1);
    EXPECT_EQ(metrics.constraint_violations, 1);
}

TEST_F(SmoothControlLawHandoverValidatorTest, RollViolationTest) {
    // Start handover
    validator->startHandover(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);

    // Simulate roll violation (-5.5° change)
    simulateAbruptTransition(0.0, -5.5, 0.0);

    EXPECT_EQ(violation_callback_count, 1);
    EXPECT_GT(std::abs(last_violation_data.roll_deviation), 5.0);

    StatusCode result = validator->completeHandover();
    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
}

TEST_F(SmoothControlLawHandoverValidatorTest, YawViolationTest) {
    // Start handover
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude);

    // Simulate yaw violation (7° change)
    simulateAbruptTransition(0.0, 0.0, 7.0);

    EXPECT_EQ(violation_callback_count, 1);
    EXPECT_GT(std::abs(last_violation_data.yaw_deviation), 5.0);

    StatusCode result = validator->completeHandover();
    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
}

TEST_F(SmoothControlLawHandoverValidatorTest, RateViolationTest) {
    // Configure validator with strict rate limit
    HandoverValidationConfig config;
    config.deviation_rate_limit_deg_per_s = 5.0;  // Very strict rate limit
    validator->updateConfiguration(config);

    // Start handover
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        baseline_attitude);

    // Simulate rapid but small changes (3° in 100ms = 30°/s rate)
    Attitude current = baseline_attitude;
    validator->updateAttitude(current);
    std::this_thread::sleep_for(100ms);

    current.pitch += 3.0;
    validator->updateAttitude(current);

    // Should have rate violation even though absolute deviation is within limits
    EXPECT_GE(violation_callback_count, 1);

    StatusCode result = validator->completeHandover();
    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
}

TEST_F(SmoothControlLawHandoverValidatorTest, YawWrapAroundTest) {
    // Test yaw wrap-around handling
    baseline_attitude.yaw = 358.0;  // Near 360°

    validator->startHandover(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);

    // Change yaw from 358° to 2° (should be 4° change, not 356°)
    Attitude current = baseline_attitude;
    current.yaw = 2.0;
    validator->updateAttitude(current);

    double pitch_dev, roll_dev, yaw_dev;
    validator->getCurrentMaxDeviations(pitch_dev, roll_dev, yaw_dev);

    EXPECT_NEAR(yaw_dev, 4.0, 0.01);
    EXPECT_EQ(violation_callback_count, 0);  // Should not violate 5° limit
}

TEST_F(SmoothControlLawHandoverValidatorTest, HardLimitCannotBeRaisedByConfigurationOrEmergencyPhase) {
    HandoverValidationConfig config;
    config.max_attitude_deviation_deg = 12.0;
    config.enable_adaptive_constraints = true;
    ASSERT_EQ(validator->updateConfiguration(config), StatusCode::OK);

    ASSERT_EQ(validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::WINDSHEAR_ESCAPE,
        baseline_attitude,
        FlightPhase::EMERGENCY), StatusCode::OK);

    Attitude current = baseline_attitude;
    current.pitch = 5.01;
    EXPECT_EQ(validator->updateAttitude(current), StatusCode::VALIDATION_FAILED);
    EXPECT_EQ(violation_callback_count, 1);
    EXPECT_EQ(validator->completeHandover(), StatusCode::VALIDATION_FAILED);
}

TEST_F(SmoothControlLawHandoverValidatorTest, InvalidAttitudeDoesNotCreateTelemetryAndFailureIsLatched) {
    ASSERT_EQ(validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude), StatusCode::OK);
    const auto telemetry_size = validator->getTelemetryHistory().size();

    Attitude invalid = baseline_attitude;
    invalid.roll = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(validator->updateAttitude(invalid), StatusCode::VALIDATION_FAILED);
    EXPECT_EQ(validator->getTelemetryHistory().size(), telemetry_size);
    ASSERT_EQ(violation_callback_count, 1);
    EXPECT_TRUE(last_violation_data.constraint_violated);

    EXPECT_EQ(validator->updateAttitude(baseline_attitude), StatusCode::VALIDATION_FAILED);
    EXPECT_EQ(validator->completeHandover(), StatusCode::VALIDATION_FAILED);
    EXPECT_FALSE(last_completion_success);
}

TEST_F(SmoothControlLawHandoverValidatorTest, InvalidBaselineCannotStartHandover) {
    Attitude invalid_baseline = baseline_attitude;
    invalid_baseline.yaw = std::numeric_limits<double>::infinity();

    EXPECT_EQ(validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        invalid_baseline), StatusCode::VALIDATION_FAILED);
    EXPECT_FALSE(validator->isHandoverInProgress());
}

TEST_F(SmoothControlLawHandoverValidatorTest, DeviationRatesUseSensorAcquisitionTimes) {
    RecordProperty("requirements", "FR-AFDM-05 PR-AFDM-02 VR-AFDM-02");
    HandoverValidationConfig limits;
    limits.deviation_rate_limit_deg_per_s = 10.0;
    ASSERT_EQ(validator->updateConfiguration(limits), StatusCode::OK);
    const auto baseline_time = std::chrono::steady_clock::now() - 200ms;
    ASSERT_EQ(validator->startHandover(
                  AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD,
                  baseline_attitude, FlightPhase::CRUISE, baseline_time),
              StatusCode::OK);
    auto sample = baseline_attitude;
    sample.roll += 0.8;
    EXPECT_EQ(validator->updateAttitude(sample, baseline_time + 100ms), StatusCode::OK);
    sample.roll += 0.6;
    EXPECT_EQ(validator->updateAttitude(sample, baseline_time + 150ms),
              StatusCode::VALIDATION_FAILED);
    EXPECT_EQ(validator->completeHandover(), StatusCode::VALIDATION_FAILED);
    EXPECT_EQ(violation_callback_count, 1);
}

TEST_F(SmoothControlLawHandoverValidatorTest, TimeoutTest) {
    // Configure short timeout
    HandoverValidationConfig config;
    config.max_handover_duration = 100ms;
    validator->updateConfiguration(config);

    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        baseline_attitude);

    // Wait for timeout
    std::this_thread::sleep_for(150ms);

    // Any update should trigger timeout
    StatusCode result = validator->updateAttitude(baseline_attitude);
    EXPECT_EQ(result, StatusCode::ERROR_TIMEOUT);
}

TEST_F(SmoothControlLawHandoverValidatorTest, CompletionAfterTimeoutFailsWithoutAttitudeUpdate) {
    HandoverValidationConfig config;
    config.max_handover_duration = 30ms;
    ASSERT_EQ(validator->updateConfiguration(config), StatusCode::OK);
    ASSERT_EQ(validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude), StatusCode::OK);

    std::this_thread::sleep_for(45ms);
    EXPECT_EQ(validator->completeHandover(), StatusCode::ERROR_TIMEOUT);
    EXPECT_FALSE(validator->isHandoverInProgress());
    EXPECT_FALSE(last_completion_success);
    const auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
    EXPECT_GE(metrics.max_handover_duration_ms, config.max_handover_duration.count());
}

TEST_F(SmoothControlLawHandoverValidatorTest, AbortHandoverTest) {
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);

    // Abort handover
    StatusCode result = validator->abortHandover("Pilot override detected");

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_FALSE(validator->isHandoverInProgress());
    EXPECT_EQ(complete_callback_count, 1);
    EXPECT_FALSE(last_completion_success);

    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.failed_handovers, 1);
}

TEST_F(SmoothControlLawHandoverValidatorTest, PredictiveMonitoringTest) {
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        baseline_attitude);

    // Start with small deviation
    Attitude current = baseline_attitude;
    current.pitch = 2.0;
    validator->updateAttitude(current);

    // Add velocity to the change
    std::this_thread::sleep_for(100ms);
    current.pitch = 4.0;
    validator->updateAttitude(current);

    // Predict future deviation (should predict violation)
    auto predicted = validator->predictFutureDeviation(250ms);

    // At current rate of 20°/s, in 250ms we'd add 5° more
    EXPECT_GT(predicted.pitch_deviation, 5.0);
    EXPECT_TRUE(predicted.constraint_violated);
}

TEST_F(SmoothControlLawHandoverValidatorTest, TelemetryHistoryTest) {
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude);

    // Generate some telemetry
    for (int i = 0; i < 10; i++) {
        Attitude current = baseline_attitude;
        current.pitch = i * 0.3;
        current.roll = -i * 0.2;
        validator->updateAttitude(current);
        std::this_thread::sleep_for(50ms);
    }

    // Get telemetry history
    auto telemetry = validator->getTelemetryHistory();

    EXPECT_GE(telemetry.size(), 10);

    // Verify telemetry is ordered by time
    for (size_t i = 1; i < telemetry.size(); i++) {
        EXPECT_GT(telemetry[i].time_since_start_ms, telemetry[i-1].time_since_start_ms);
    }

    validator->completeHandover();
}

TEST_F(SmoothControlLawHandoverValidatorTest, MultipleTransitionsTest) {
    // Test multiple successful and failed transitions
    struct TransitionTest {
        AutopilotMode from;
        AutopilotMode to;
        double pitch_change;
        double roll_change;
        double yaw_change;
        bool should_succeed;
    };

    std::vector<TransitionTest> transitions = {
        {AutopilotMode::NONE, AutopilotMode::ALTITUDE_HOLD, 2.0, -1.5, 3.0, true},
        {AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD, 6.0, 0.0, 0.0, false},
        {AutopilotMode::HEADING_HOLD, AutopilotMode::APPROACH, -3.0, 4.5, -2.0, true},
        {AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, 8.0, -5.5, 1.0, false},
        {AutopilotMode::GO_AROUND, AutopilotMode::CLIMB, 1.0, 0.5, -1.0, true}
    };

    for (const auto& test : transitions) {
        validator->startHandover(test.from, test.to, baseline_attitude);

        simulateAbruptTransition(test.pitch_change, test.roll_change, test.yaw_change);

        StatusCode result = validator->completeHandover();

        if (test.should_succeed) {
            EXPECT_EQ(result, StatusCode::OK);
        } else {
            EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
        }
    }

    // Verify metrics
    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, transitions.size());
    EXPECT_EQ(metrics.successful_handovers, 3);
    EXPECT_EQ(metrics.failed_handovers, 2);
}

TEST_F(SmoothControlLawHandoverValidatorTest, CertificationReportTest) {
    // Generate some test data
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);
    simulateSmoothTransition(3.0, -4.0, 2.0, 1000ms);
    validator->completeHandover();

    validator->startHandover(
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        baseline_attitude);
    simulateAbruptTransition(7.0, 0.0, 0.0);  // Violation
    validator->completeHandover();

    // Generate report
    std::string report = validator->generateCertificationReport();

    // Verify report contains key information
    EXPECT_TRUE(report.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(report.find("Total handovers: 2") != std::string::npos);
    EXPECT_TRUE(report.find("Successful: 1") != std::string::npos);
    EXPECT_TRUE(report.find("Failed: 1") != std::string::npos);
    EXPECT_TRUE(report.find("Worst-case pitch deviation:") != std::string::npos);
}

TEST_F(SmoothControlLawHandoverValidatorTest, AdaptiveConstraintsTest) {
    // Test with adaptive constraints enabled
    HandoverValidationConfig config;
    config.enable_adaptive_constraints = true;
    validator->updateConfiguration(config);

    // Test stricter constraint for critical phase
    validator->startHandover(
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        baseline_attitude,
        FlightPhase::LANDING);  // Critical phase

    // 3.5° change should violate landing constraint (3°)
    simulateAbruptTransition(3.5, 0.0, 0.0);

    EXPECT_GE(violation_callback_count, 1);

    validator->completeHandover();

    // Emergency phase still observes the hard five degree limit
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::WINDSHEAR_ESCAPE,
        baseline_attitude,
        FlightPhase::EMERGENCY);

    // 6° change must violate the hard limit
    simulateAbruptTransition(6.0, 0.0, 0.0);

    EXPECT_EQ(violation_callback_count, 2);

    StatusCode result = validator->completeHandover();
    EXPECT_EQ(result, StatusCode::VALIDATION_FAILED);
}

TEST_F(SmoothControlLawHandoverValidatorTest, ProgressTrackingTest) {
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        baseline_attitude);

    // Check progress at various points
    EXPECT_NEAR(validator->getHandoverProgress(), 0.0, 5.0);

    std::this_thread::sleep_for(750ms);
    EXPECT_NEAR(validator->getHandoverProgress(), 25.0, 5.0);

    std::this_thread::sleep_for(750ms);
    EXPECT_NEAR(validator->getHandoverProgress(), 50.0, 5.0);

    std::this_thread::sleep_for(750ms);
    EXPECT_NEAR(validator->getHandoverProgress(), 75.0, 5.0);

    validator->completeHandover();
}

TEST_F(SmoothControlLawHandoverValidatorTest, ConcurrentOperationsTest) {
    // Test thread safety with concurrent operations
    std::atomic<bool> stop{false};

    // Thread to continuously check status
    std::thread status_thread([this, &stop]() {
        while (!stop) {
            validator->isHandoverInProgress();
            validator->getHandoverProgress();
            validator->getValidationMetrics();
            std::this_thread::sleep_for(1ms);
        }
    });

    // Main test thread
    validator->startHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        baseline_attitude);

    for (int i = 0; i < 50; i++) {
        Attitude current = baseline_attitude;
        current.pitch = (i % 10) * 0.4;
        validator->updateAttitude(current);
        std::this_thread::sleep_for(10ms);
    }

    validator->completeHandover();

    stop = true;
    status_thread.join();

    // Verify no crashes or data corruption
    auto metrics = validator->getValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1);
}

// Factory function tests
TEST(HandoverValidatorFactoryTest, CreateForFlightPhaseTest) {
    // Test factory function for different flight phases
    auto taxi_validator = createHandoverValidatorForPhase(FlightPhase::TAXI);
    EXPECT_NE(taxi_validator, nullptr);

    auto cruise_validator = createHandoverValidatorForPhase(FlightPhase::CRUISE);
    EXPECT_NE(cruise_validator, nullptr);

    auto emergency_validator = createHandoverValidatorForPhase(FlightPhase::EMERGENCY);
    EXPECT_NE(emergency_validator, nullptr);

    // Each should have different configurations
    // (Would need accessor methods to fully verify, but existence is validated)
}
