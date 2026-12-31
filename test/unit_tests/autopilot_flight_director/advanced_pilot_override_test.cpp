#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "autopilot_flight_director.h"
#include "pilot_override_manager.h"
#include "autopilot_flight_director_test_support.h"

namespace ap {
namespace test {

class AdvancedPilotOverrideTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        config_.max_altitude = 50000.0;
        config_.envelope_limits.max_speed_knots = {500.0, 520.0};
        config_.envelope_limits.min_speed_knots = {60.0, 50.0};
        config_.max_climb_rate = 6000.0;
        config_.mode_params.default_turn_rate_deg_s = 3.0;

        // Create autopilot flight director
        autopilot_ = std::make_unique<AutopilotFlightDirector>(config_);
        autopilot_->initialize();

        // Initialize test aircraft state
        aircraft_state_.altitude = 10000.0;
        aircraft_state_.airspeed = 250.0;
        aircraft_state_.heading = 90.0;
        aircraft_state_.attitude.pitch = 0.0;
        aircraft_state_.attitude.roll = 0.0;
        aircraft_state_.attitude.yaw = 0.0;
        aircraft_state_.vertical_speed = 0.0;

        // Initialize neutral pilot inputs
        pilot_input_.elevator = 0.0;
        pilot_input_.aileron = 0.0;
        pilot_input_.rudder = 0.0;
        pilot_input_.throttle = 0.5;
    }

    void engageWithCurrentSnapshot(AutopilotMode mode) {
        if (mode == AutopilotMode::APPROACH) {
            aircraft_state_.nav_valid = true;
            aircraft_state_.localizer_captured = true;
            aircraft_state_.glideslope_captured = true;
        }
        aircraft_state_.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(
            autopilot_->updateScheduledInputSnapshot(aircraft_state_, pilot_input_),
            StatusCode::OK);
        ASSERT_TRUE(autopilot_->areSensorInputsValid());
        ASSERT_EQ(autopilot_->engageMode(mode), StatusCode::OK);
    }
    
    void TearDown() override {
        autopilot_.reset();
    }
    
    // Helper function to create override detection configuration
    OverrideDetectionConfig createDetectionConfig() {
        OverrideDetectionConfig config;
        
        // Set timing constraints
        config.detection_timeout = std::chrono::milliseconds(100);
        config.confirmation_time = std::chrono::milliseconds(50);
        config.hysteresis_time = std::chrono::milliseconds(200);
        
        // Set force thresholds for cruise phase
        config.elevator_force_thresholds[FlightPhase::CRUISE] = 0.2;
        config.aileron_force_thresholds[FlightPhase::CRUISE] = 0.2;
        config.rudder_force_thresholds[FlightPhase::CRUISE] = 0.3;
        
        // Set more sensitive thresholds for approach phase
        config.elevator_force_thresholds[FlightPhase::APPROACH] = 0.15;
        config.aileron_force_thresholds[FlightPhase::APPROACH] = 0.15;
        config.rudder_force_thresholds[FlightPhase::APPROACH] = 0.2;
        
        // Rate thresholds
        config.elevator_rate_threshold = 0.5;
        config.aileron_rate_threshold = 0.5;
        config.rudder_rate_threshold = 0.4;
        
        // Advanced features
        config.enable_predictive_detection = true;
        config.enable_tactile_feedback = true;
        
        return config;
    }
    
    // Helper function to create transition configuration
    OverrideTransitionConfig createTransitionConfig() {
        OverrideTransitionConfig config;
        
        // Transition timing
        config.fade_out_duration = std::chrono::milliseconds(500);
        config.ramp_down_duration = std::chrono::milliseconds(300);
        config.hysteresis_duration = std::chrono::milliseconds(2000);
        
        // Transition behavior
        config.enable_smooth_handover = true;
        config.preserve_trim_state = true;
        config.enable_command_blending = true;
        
        // Recovery behavior
        config.auto_resume_capability = false;
        config.min_manual_time = std::chrono::milliseconds(5000);
        
        // Safety limits
        config.max_attitude_deviation_deg = 5.0;
        config.max_control_rate_change = 0.1;
        
        return config;
    }

    void transitionToCruise() {
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::TAKEOFF_ROLL));
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::INITIAL_CLIMB));
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::CLIMB));
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::CRUISE));
    }

    void transitionToApproach() {
        transitionToCruise();
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::DESCENT));
        EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::APPROACH));
    }

protected:
    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    AircraftState aircraft_state_;
    ControlCommands pilot_input_;
};

// Test basic override detection with force thresholds
TEST_F(AdvancedPilotOverrideTest, BasicForceThresholdDetection) {
    // Configure advanced override handling
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    // Engage altitude hold mode
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_EQ(StatusCode::OK, autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10500.0));
    
    // Verify autopilot is active
    EXPECT_TRUE(autopilot_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_FALSE(autopilot_->isPilotOverrideActive());
    
    // Apply control input above threshold to trigger override
    pilot_input_.elevator = 0.25;  // Above 0.2 threshold
    
    // Process inputs
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Verify override is detected
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    
    // Check that graceful transition is initiated
    EXPECT_TRUE(autopilot_->isGracefulTransitionInProgress());
    
    // Verify timing metrics
    auto metrics = autopilot_->getOverrideMetrics();
    EXPECT_GT(metrics["detection_time_ms"], 0.0);
    EXPECT_LE(metrics["detection_time_ms"], 100.0);  // Within 100ms requirement
}

// Test flight phase adaptive thresholds
TEST_F(AdvancedPilotOverrideTest, FlightPhaseAdaptiveThresholds) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    // Test during approach phase (more sensitive)
    transitionToApproach();
    aircraft_state_.airspeed = 180.0;
    aircraft_state_.flight_phase = FlightPhase::APPROACH;
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::APPROACH));
    
    // Apply input that would be below cruise threshold but above approach threshold
    pilot_input_.elevator = 0.18;  // Below 0.2 but above 0.15 (approach threshold)
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Override should be detected due to lower approach threshold
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
}

// Test graceful transition with command blending
TEST_F(AdvancedPilotOverrideTest, GracefulTransitionBlending) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = std::chrono::milliseconds(100);  // Shorter for testing
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    // Engage altitude hold
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_EQ(StatusCode::OK, autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10500.0));
    
    // Trigger override
    pilot_input_.elevator = 0.25;
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Verify transition is in progress
    EXPECT_TRUE(autopilot_->isGracefulTransitionInProgress());
    
    // Get control commands during transition
    ControlCommands commands = autopilot_->generateControlCommands(aircraft_state_, pilot_input_);
    
    // Commands should be a blend of autopilot and pilot inputs
    // At the start of transition, should be mostly autopilot
    EXPECT_GT(std::abs(commands.elevator), 0.0);  // Some control activity
    EXPECT_LT(std::abs(commands.elevator), std::abs(pilot_input_.elevator));  // Less than pure pilot input
    
    // Wait for transition to progress
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Process again to update transition state
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Transition should be complete
    EXPECT_FALSE(autopilot_->isGracefulTransitionInProgress());
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    
    // Commands should now be pure pilot input
    commands = autopilot_->generateControlCommands(aircraft_state_, pilot_input_);
    EXPECT_NEAR(commands.elevator, pilot_input_.elevator, 0.01);
}

TEST_F(AdvancedPilotOverrideTest, OverrideProgressSnapshotAdvancesAndReversesContinuously) {
    RecordProperty("requirements", "FR-AFDM-06 SR-AFDM-06");
    using namespace std::chrono_literals;
    auto detection_config = createDetectionConfig();
    detection_config.enable_predictive_detection = false;
    detection_config.hysteresis_time = 0ms;
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = 120ms;
    transition_config.ramp_down_duration = 120ms;
    transition_config.min_manual_time = 0ms;

    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.configure(detection_config, transition_config), StatusCode::OK);

    ControlCommands input;
    input.valid = true;
    input.elevator = 0.3;
    ASSERT_EQ(manager.processInputs(aircraft_state_, input, FlightPhase::CRUISE,
                                    AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto transition_start = manager.getOverrideState();
    ASSERT_TRUE(transition_start.transition_in_progress);
    ASSERT_TRUE(transition_start.is_active);

    std::this_thread::sleep_for(30ms);
    const auto progressing = manager.getOverrideState();
    EXPECT_GT(progressing.transition_progress, transition_start.transition_progress);
    EXPECT_LT(progressing.transition_progress, 1.0);

    std::this_thread::sleep_for(120ms);
    const auto manual = manager.getOverrideState();
    EXPECT_FALSE(manual.transition_in_progress);
    EXPECT_TRUE(manual.is_active);
    EXPECT_DOUBLE_EQ(manual.transition_progress, 1.0);

    input.elevator = 0.0;
    ASSERT_EQ(manager.processInputs(aircraft_state_, input, FlightPhase::CRUISE,
                                    AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_TRUE(manager.canReengageAutopilot());
    ASSERT_EQ(manager.clearOverride(), StatusCode::OK);
    const auto recovery_start = manager.getOverrideState();
    ASSERT_TRUE(recovery_start.transition_in_progress);
    EXPECT_FALSE(recovery_start.is_active);
    EXPECT_NEAR(recovery_start.transition_progress, 1.0, 0.01);

    std::this_thread::sleep_for(60ms);
    const auto recovering = manager.getOverrideState();
    ASSERT_TRUE(recovering.transition_in_progress);
    ASSERT_LT(recovering.transition_progress, recovery_start.transition_progress);
    ASSERT_GT(recovering.transition_progress, 0.0);

    input.elevator = 0.3;
    ASSERT_EQ(manager.processInputs(aircraft_state_, input, FlightPhase::CRUISE,
                                    AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto reversed = manager.getOverrideState();
    EXPECT_TRUE(reversed.transition_in_progress);
    EXPECT_TRUE(reversed.is_active);
    EXPECT_NEAR(reversed.transition_progress, recovering.transition_progress, 0.05);

    std::this_thread::sleep_for(20ms);
    EXPECT_GT(manager.getTransitionProgress(), reversed.transition_progress);
}

TEST_F(AdvancedPilotOverrideTest, ManualModeAndDisabledBlendingUseImmediatePilotAuthority) {
    RecordProperty("requirements", "FR-AFDM-06");
    auto detection_config = createDetectionConfig();
    detection_config.enable_predictive_detection = false;
    auto transition_config = createTransitionConfig();

    PilotOverrideManager manual_manager(config_);
    ASSERT_EQ(manual_manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manual_manager.configure(detection_config, transition_config), StatusCode::OK);
    ControlCommands input;
    input.valid = true;
    input.elevator = 0.3;
    ASSERT_EQ(manual_manager.processInputs(aircraft_state_, input, FlightPhase::CRUISE,
                                           AutopilotMode::NONE), StatusCode::OK);
    auto state = manual_manager.getOverrideState();
    EXPECT_TRUE(state.is_active);
    EXPECT_FALSE(state.transition_in_progress);
    EXPECT_DOUBLE_EQ(state.transition_progress, 1.0);

    PilotOverrideManager direct_manager(config_);
    ASSERT_EQ(direct_manager.initialize(), StatusCode::OK);
    transition_config.enable_command_blending = false;
    ASSERT_EQ(direct_manager.configure(detection_config, transition_config), StatusCode::OK);
    ASSERT_EQ(direct_manager.processInputs(aircraft_state_, input, FlightPhase::CRUISE,
                                           AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    state = direct_manager.getOverrideState();
    EXPECT_TRUE(state.is_active);
    EXPECT_FALSE(state.transition_in_progress);
    EXPECT_DOUBLE_EQ(state.transition_progress, 1.0);
}

// Test multiple detection methods
TEST_F(AdvancedPilotOverrideTest, MultipleDetectionMethods) {
    auto detection_config = createDetectionConfig();
    detection_config.require_multiple_axes = true;  // Enable multi-axis detection
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    
    // Single axis input should not trigger override with multi-axis requirement
    pilot_input_.elevator = 0.25;
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    EXPECT_FALSE(autopilot_->isPilotOverrideActive());
    
    // Multiple axis input should trigger override
    pilot_input_.aileron = 0.15;  // Add aileron input
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
}

// Test rate-based detection
TEST_F(AdvancedPilotOverrideTest, RateBasedDetection) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::HEADING_HOLD));
    
    // Start with small input
    pilot_input_.aileron = 0.1;
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    EXPECT_FALSE(autopilot_->isPilotOverrideActive());
    
    // Rapidly increase input to trigger rate detection
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    pilot_input_.aileron = 0.6;  // Rapid change should trigger rate threshold
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Should detect override based on rate of change
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
}

TEST_F(AdvancedPilotOverrideTest, AxisExpiryAndRecoveryAreNotPilotMovement) {
    RecordProperty("requirements", "FR-FCC-06 FR-AFDM-05");
    using namespace std::chrono_literals;
    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.12;
    sample.commands.aileron = 0.12;
    sample.received_at[PilotInputSample::ELEVATOR] = now - 300ms;
    sample.received_at[PilotInputSample::AILERON] = now;
    const auto process = [&] {
        return manager.processInputSample(aircraft_state_, sample, FlightPhase::CRUISE,
                                          AutopilotMode::HEADING_HOLD);
    };
    ASSERT_EQ(process(), StatusCode::OK);
    EXPECT_FALSE(manager.isOverrideActive());

    std::this_thread::sleep_until(now + 200ms);
    ASSERT_EQ(process(), StatusCode::OK);
    EXPECT_FALSE(manager.isOverrideActive());

    sample.commands.elevator = -0.12;
    sample.received_at[PilotInputSample::ELEVATOR] = now + 180ms;
    sample.received_at[PilotInputSample::AILERON] = now + 180ms;
    ASSERT_EQ(process(), StatusCode::OK);
    EXPECT_FALSE(manager.isOverrideActive());

    sample.received_at[PilotInputSample::AILERON] = now + 200ms;
    sample.commands.aileron = 0.18;
    ASSERT_EQ(process(), StatusCode::OK);
    ASSERT_TRUE(manager.isOverrideActive());
    EXPECT_EQ(manager.getOverrideState().detection_method, OverrideDetectionMethod::CONTROL_RATE);
}

TEST_F(AdvancedPilotOverrideTest, ExpiredAxisCannotTriggerOverrideAlongsideFreshPartialInput) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-06 FR-AFDM-06 PR-AFDM-05");
    using namespace std::chrono_literals;
    auto detection_config = createDetectionConfig();
    detection_config.enable_predictive_detection = false;
    auto transition_config = createTransitionConfig();

    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.configure(detection_config, transition_config), StatusCode::OK);

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.3;
    const auto now = std::chrono::steady_clock::now();
    sample.received_at[PilotInputSample::ELEVATOR] = now - 600ms;
    sample.received_at[PilotInputSample::AILERON] = now;
    ASSERT_EQ(manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    EXPECT_FALSE(manager.isOverrideActive());

    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    EXPECT_TRUE(manager.isOverrideActive());
}

TEST_F(AdvancedPilotOverrideTest, FirstReadingOnAnAxisCannotCreateAnIncreasingTrend) {
    RecordProperty("requirements", "FR-FCC-06 FR-AFDM-05");
    using namespace std::chrono_literals;
    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    const auto now = std::chrono::steady_clock::now();
    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.aileron = 0.11;
    sample.received_at[PilotInputSample::AILERON] = now - 200ms;
    const auto process = [&] {
        return manager.processInputSample(aircraft_state_, sample, FlightPhase::CRUISE,
                                          AutopilotMode::HEADING_HOLD);
    };
    ASSERT_EQ(process(), StatusCode::OK);
    sample.commands.aileron = 0.12;
    sample.received_at[PilotInputSample::AILERON] = now - 100ms;
    ASSERT_EQ(process(), StatusCode::OK);
    sample.commands.elevator = 0.08;
    sample.received_at[PilotInputSample::ELEVATOR] = now;
    ASSERT_EQ(process(), StatusCode::OK);
    EXPECT_FALSE(manager.isOverrideActive());
}

TEST_F(AdvancedPilotOverrideTest, ReleaseEvidenceUsesFreshInterveningAxesAndObservations) {
    RecordProperty("requirements", "FR-AFDM-06 SR-AFDM-06");
    auto detection_config = createDetectionConfig();
    detection_config.detection_timeout = std::chrono::milliseconds(100);
    detection_config.hysteresis_time = std::chrono::milliseconds(20);
    detection_config.enable_predictive_detection = false;
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = std::chrono::milliseconds(1);
    transition_config.min_manual_time = std::chrono::milliseconds(0);

    PilotOverrideManager manager(config_);
    ASSERT_EQ(StatusCode::OK, manager.initialize());
    ASSERT_EQ(StatusCode::OK, manager.configure(detection_config, transition_config));

    PilotInputSample sample;
    sample.commands.valid = true;
    sample.commands.elevator = 0.3;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD));
    ASSERT_TRUE(manager.isOverrideActive());
    EXPECT_FALSE(manager.canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    sample.commands.elevator = 0.05;
    sample.commands.aileron = 0.2;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    sample.received_at[PilotInputSample::AILERON] = sample.received_at[PilotInputSample::ELEVATOR];
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_FALSE(manager.canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    sample.commands.aileron = 0.05;
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    sample.received_at[PilotInputSample::AILERON] = sample.received_at[PilotInputSample::ELEVATOR];
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_FALSE(manager.canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_FALSE(manager.canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    sample.received_at[PilotInputSample::ELEVATOR] = std::chrono::steady_clock::now();
    sample.received_at[PilotInputSample::AILERON] = sample.received_at[PilotInputSample::ELEVATOR];
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_TRUE(manager.canReengageAutopilot());
    EXPECT_TRUE(manager.isOverrideActive());

    PilotInputSample renewed_held_sample = sample;
    renewed_held_sample.commands.aileron = 0.1;
    renewed_held_sample.received_at[PilotInputSample::AILERON] =
        std::chrono::steady_clock::now();
    EXPECT_FALSE(manager.canReengageAutopilot(&renewed_held_sample));

    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    EXPECT_FALSE(manager.canReengageAutopilot());
}

TEST_F(AdvancedPilotOverrideTest, ExplicitReengagementSnapshotMustBeFreshAndMonotonic) {
    RecordProperty("requirements", "FR-FCC-06 FR-AFDM-06 PR-AFDM-05 SR-AFDM-06");
    using namespace std::chrono_literals;
    auto detection_config = createDetectionConfig();
    detection_config.detection_timeout = 100ms;
    detection_config.hysteresis_time = 10ms;
    detection_config.enable_predictive_detection = false;
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = 1ms;
    transition_config.min_manual_time = 0ms;

    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.configure(detection_config, transition_config), StatusCode::OK);

    ControlCommands held;
    held.valid = true;
    held.elevator = 0.3;
    ASSERT_EQ(manager.processInputs(
        aircraft_state_, held, FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    ASSERT_TRUE(manager.isOverrideActive());

    ControlCommands neutral;
    neutral.valid = true;
    ASSERT_EQ(manager.processInputs(
        aircraft_state_, neutral, FlightPhase::CRUISE, AutopilotMode::NONE),
        StatusCode::OK);
    std::this_thread::sleep_for(12ms);
    PilotInputSample release_sample = PilotInputSample::simultaneous(
        neutral, std::chrono::steady_clock::now());
    ASSERT_EQ(manager.processInputSample(
        aircraft_state_, release_sample, FlightPhase::CRUISE, AutopilotMode::NONE),
        StatusCode::OK);
    ASSERT_TRUE(manager.canReengageAutopilot());

    PilotInputSample partial_release_snapshot = release_sample;
    partial_release_snapshot.received_at[PilotInputSample::AILERON] =
        std::chrono::steady_clock::now() - 200ms;
    partial_release_snapshot.received_at[PilotInputSample::RUDDER] =
        partial_release_snapshot.received_at[PilotInputSample::AILERON];
    EXPECT_TRUE(manager.canReengageAutopilot(&partial_release_snapshot));

    PilotInputSample missing_required_axis = release_sample;
    missing_required_axis.received_at[PilotInputSample::ELEVATOR] = {};
    EXPECT_FALSE(manager.canReengageAutopilot(&missing_required_axis));

    PilotInputSample stale_required_axis = release_sample;
    stale_required_axis.received_at[PilotInputSample::ELEVATOR] =
        std::chrono::steady_clock::now() - 200ms;
    EXPECT_FALSE(manager.canReengageAutopilot(&stale_required_axis));

    PilotInputSample future_required_axis = release_sample;
    future_required_axis.received_at[PilotInputSample::ELEVATOR] =
        std::chrono::steady_clock::now() + 1s;
    EXPECT_FALSE(manager.canReengageAutopilot(&future_required_axis));

    PilotInputSample regressed_required_axis = release_sample;
    regressed_required_axis.received_at[PilotInputSample::ELEVATOR] -= 1ms;
    EXPECT_FALSE(manager.canReengageAutopilot(&regressed_required_axis));

    EXPECT_TRUE(manager.canReengageAutopilot(&release_sample));
    EXPECT_EQ(manager.clearOverride(&release_sample), StatusCode::OK);
}

TEST_F(AdvancedPilotOverrideTest, ExpiredNeutralObservationRestartsTheReleaseWindow) {
    RecordProperty("requirements", "FR-FCC-06 FR-AFDM-06 PR-AFDM-05 SR-AFDM-06");
    using namespace std::chrono_literals;
    auto detection_config = createDetectionConfig();
    detection_config.detection_timeout = 1s;
    detection_config.hysteresis_time = 10ms;
    detection_config.enable_predictive_detection = false;
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = 1ms;
    transition_config.min_manual_time = 0ms;

    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.configure(detection_config, transition_config), StatusCode::OK);
    const auto observe = [&](double elevator, TimePoint received) {
        PilotInputSample sample;
        sample.commands.valid = true;
        sample.commands.elevator = elevator;
        sample.received_at[PilotInputSample::ELEVATOR] = received;
        return manager.processInputSample(
            aircraft_state_, sample, FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD);
    };

    const auto now = std::chrono::steady_clock::now();
    ASSERT_EQ(observe(0.3, now - 425ms), StatusCode::OK);
    ASSERT_TRUE(manager.isOverrideActive());
    ASSERT_EQ(observe(0.0, now - 400ms), StatusCode::OK);
    std::this_thread::sleep_until(now + 110ms);
    ASSERT_EQ(observe(0.0, std::chrono::steady_clock::now()), StatusCode::OK);
    EXPECT_FALSE(manager.canReengageAutopilot());
    std::this_thread::sleep_for(12ms);
    ASSERT_EQ(observe(0.0, std::chrono::steady_clock::now()), StatusCode::OK);
    EXPECT_TRUE(manager.canReengageAutopilot());
}

TEST_F(AdvancedPilotOverrideTest, DisconnectSwitchRequiresExplicitRelease) {
    RecordProperty("requirements", "FR-AFDM-06 SR-AFDM-06");
    auto detection_config = createDetectionConfig();
    detection_config.detection_timeout = std::chrono::milliseconds(100);
    detection_config.hysteresis_time = std::chrono::milliseconds(20);
    auto transition_config = createTransitionConfig();
    transition_config.min_manual_time = std::chrono::milliseconds(0);

    PilotOverrideManager manager(config_);
    ASSERT_EQ(StatusCode::OK, manager.initialize());
    ASSERT_EQ(StatusCode::OK, manager.configure(detection_config, transition_config));
    ASSERT_EQ(StatusCode::OK, manager.forceOverride("test switch"));

    ControlCommands neutral;
    neutral.valid = true;
    ASSERT_EQ(StatusCode::OK, manager.processInputs(
        aircraft_state_, neutral, FlightPhase::CRUISE, AutopilotMode::NONE));
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    ASSERT_EQ(StatusCode::OK, manager.processInputs(
        aircraft_state_, neutral, FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_FALSE(manager.canReengageAutopilot());
    EXPECT_TRUE(manager.isOverrideActive());

    manager.releaseDisconnectSwitch();
    // A sample at the instant of release cannot establish neutral input after release.
    const auto first_neutral = std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
    const auto confirmed_neutral = first_neutral + detection_config.hysteresis_time;
    std::this_thread::sleep_until(confirmed_neutral);
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, PilotInputSample::simultaneous(neutral, first_neutral),
        FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_FALSE(manager.canReengageAutopilot());
    ASSERT_EQ(StatusCode::OK, manager.processInputSample(
        aircraft_state_, PilotInputSample::simultaneous(neutral, confirmed_neutral),
        FlightPhase::CRUISE, AutopilotMode::NONE));
    EXPECT_TRUE(manager.canReengageAutopilot());
    EXPECT_TRUE(manager.isOverrideActive());
}

// Test timing requirements compliance
TEST_F(AdvancedPilotOverrideTest, TimingRequirementsCompliance) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    
    // Measure timing of override detection
    auto start_time = std::chrono::high_resolution_clock::now();
    
    pilot_input_.elevator = 0.3;
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Verify override was detected
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    
    // Verify timing requirement (≤ 100ms)
    EXPECT_LE(detection_time, 100);
    
    // Check performance metrics
    auto metrics = autopilot_->getOverrideMetrics();
    EXPECT_LE(metrics["detection_time_ms"], 100.0);
    EXPECT_EQ(metrics["timing_violations"], 0.0);
}

// Test override recovery and re-engagement prevention
TEST_F(AdvancedPilotOverrideTest, OverrideRecoveryAndReengagement) {
    auto detection_config = createDetectionConfig();
    detection_config.hysteresis_time = std::chrono::milliseconds(40);
    auto transition_config = createTransitionConfig();
    transition_config.fade_out_duration = std::chrono::milliseconds(40);
    transition_config.min_manual_time = std::chrono::milliseconds(100);  // Shorter for testing
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    
    // Trigger override
    pilot_input_.elevator = 0.3;
    EXPECT_EQ(StatusCode::OK, 
              submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    
    // The pilot must hold neutral input continuously through the release window.
    pilot_input_.elevator = 0.0;
    ASSERT_EQ(StatusCode::OK,
              submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    ASSERT_EQ(StatusCode::OK,
              submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    EXPECT_FALSE(autopilot_->canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    ASSERT_EQ(StatusCode::OK,
              submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
    EXPECT_FALSE(autopilot_->canReengageAutopilot());

    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    ASSERT_EQ(StatusCode::OK,
              submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
    EXPECT_TRUE(autopilot_->canReengageAutopilot());
}

// Test emergency override (immediate disconnect)
TEST_F(AdvancedPilotOverrideTest, EmergencyOverride) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    aircraft_state_.flight_phase = FlightPhase::APPROACH;
    aircraft_state_.altitude = 3000.0;
    aircraft_state_.radar_altitude = 3000.0;
    aircraft_state_.radio_altitude = 3000.0;
    aircraft_state_.airspeed = 180.0;
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::APPROACH));
    
    // Simulate emergency disconnect switch
    // This should bypass graceful transition
    pilot_input_.elevator = 0.5;  // Large input
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->processInputs(aircraft_state_, pilot_input_));
    
    // Override should be active immediately without transition
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    
    // Check override history
    auto metrics = autopilot_->getOverrideMetrics();
    EXPECT_GT(metrics["override_count"], 0.0);
}

// Test performance metrics collection
TEST_F(AdvancedPilotOverrideTest, PerformanceMetricsCollection) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::HEADING_HOLD));
    
    // Trigger multiple overrides to test metrics accumulation
    for (int i = 0; i < 3; ++i) {
        pilot_input_.aileron = 0.3;
        EXPECT_EQ(StatusCode::OK, 
                  submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        pilot_input_.aileron = 0.0;
        EXPECT_EQ(StatusCode::OK, 
                  submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_));
        
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    
    // Check accumulated metrics
    auto metrics = autopilot_->getOverrideMetrics();
    EXPECT_EQ(metrics["override_count"], 3.0);
    EXPECT_GT(metrics["avg_detection_time_ms"], 0.0);
    EXPECT_LE(metrics["avg_detection_time_ms"], 100.0);
    EXPECT_EQ(metrics["timing_violations"], 0.0);
}

// Test integration with flight phase state machine
TEST_F(AdvancedPilotOverrideTest, FlightPhaseIntegration) {
    RecordProperty("requirements", "FR-AFDM-06 SR-AFDM-06");
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    // Start in cruise phase
    transitionToCruise();
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    
    // A movement of 0.19 over 400 ms stays below the rate threshold of 0.5.
    const auto applyElevator = [&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        pilot_input_.elevator = 0.19;
        return submitCurrentAircraftState(*autopilot_, aircraft_state_, pilot_input_);
    };
    ASSERT_EQ(StatusCode::OK, applyElevator());
    EXPECT_FALSE(autopilot_->isPilotOverrideActive());
    
    // Transition to approach phase
    EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::DESCENT));
    EXPECT_EQ(StatusCode::OK, requestPhaseTransitionWithObservedState(*autopilot_, FlightPhase::APPROACH));
    aircraft_state_.flight_phase = FlightPhase::APPROACH;
    aircraft_state_.altitude = 3000.0;
    aircraft_state_.airspeed = 180.0;
    pilot_input_.elevator = 0.0;
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::APPROACH));
    
    // Same input should now trigger override due to lower approach threshold
    ASSERT_EQ(StatusCode::OK, applyElevator());
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());
    EXPECT_TRUE(autopilot_->getPilotOverrideTransitionState().force_threshold_exceeded);
}

// Test thread safety and concurrent access
TEST_F(AdvancedPilotOverrideTest, ThreadSafety) {
    auto detection_config = createDetectionConfig();
    auto transition_config = createTransitionConfig();
    
    EXPECT_EQ(StatusCode::OK, 
              autopilot_->configureOverrideHandling(detection_config, transition_config));
    
    ASSERT_NO_FATAL_FAILURE(engageWithCurrentSnapshot(AutopilotMode::ALTITUDE_HOLD));
    
    std::atomic<bool> test_complete(false);
    std::atomic<int> successful_operations(0);
    
    // Launch multiple threads performing operations
    std::vector<std::thread> threads;
    
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([&, i]() {
            ControlCommands local_input = pilot_input_;
            AircraftState local_state = aircraft_state_;
            
            while (!test_complete.load()) {
                local_input.elevator = (i % 2 == 0) ? 0.3 : 0.0;
                
                if (submitCurrentAircraftState(*autopilot_, local_state, local_input) == StatusCode::OK) {
                    successful_operations.fetch_add(1);
                }
                
                // Check state without causing issues
                autopilot_->isPilotOverrideActive();
                autopilot_->isGracefulTransitionInProgress();
                autopilot_->getOverrideMetrics();
                
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        });
    }
    
    // Let threads run for a short time
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    test_complete.store(true);
    
    // Wait for all threads to complete
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Verify operations completed successfully
    EXPECT_GT(successful_operations.load(), 0);
    
    // Verify system is still in a consistent state
    auto metrics = autopilot_->getOverrideMetrics();
    EXPECT_GE(metrics["override_count"], 0.0);
}

TEST_F(AdvancedPilotOverrideTest, OverrideCallbackCanReenterManager) {
    PilotOverrideManager manager(config_);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    bool callback_invoked = false;
    bool callback_state_is_active = false;
    manager.setOverrideStateCallback([&](const OverrideState& state) {
        callback_invoked = true;
        callback_state_is_active = state.is_active && manager.getOverrideState().is_active;
    });

    pilot_input_.elevator = 0.3;
    ASSERT_EQ(manager.processInputs(aircraft_state_, pilot_input_,
                                    FlightPhase::CRUISE,
                                    AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(callback_state_is_active);
}

} // namespace test
} // namespace ap
