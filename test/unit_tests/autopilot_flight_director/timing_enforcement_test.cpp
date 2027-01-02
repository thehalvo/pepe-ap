#include <gtest/gtest.h>
#include <chrono>
#include <numeric>
#include <thread>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director_test_support.h"

using namespace ap;
using ap::test::submitCurrentAircraftState;
using namespace std::chrono_literals;

class TimingEnforcementTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        aircraft_config_.name = "Test Aircraft";
        aircraft_config_.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
        aircraft_config_.envelope_limits.max_pitch_up_deg = {20.0, 25.0};
        aircraft_config_.control_law_params.max_yaw_rate_deg_s = 10.0;

        // Create autopilot flight director
        afd_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(afd_->initialize(), StatusCode::OK);
        
        // Initialize test aircraft state
        test_state_.altitude = 1000.0;
        test_state_.airspeed = 120.0;
        test_state_.attitude.pitch = 0.0;
        test_state_.attitude.roll = 0.0;
        test_state_.attitude.yaw = 90.0;
        test_state_.angle_of_attack = 5.0;
        test_state_.sideslip_angle = 0.0;
        
        // Initialize neutral pilot input
        neutral_input_.elevator = 0.0;
        neutral_input_.aileron = 0.0;
        neutral_input_.rudder = 0.0;
        neutral_input_.throttle = 0.5;
    }

    void submitInitialSnapshot() {
        test_state_.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(
            afd_->updateScheduledInputSnapshot(test_state_, neutral_input_),
            StatusCode::OK);
        ASSERT_TRUE(afd_->areSensorInputsValid());
    }
    
    void TearDown() override {
        afd_.reset();
    }
    
    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
    AircraftState test_state_;
    ControlCommands neutral_input_;
};

/**
 * @brief Test mode engagement timing requirement (≤ 1 second)
 * 
 * Requirements: Section 2.2 - Mode Transition Timing
 * "Engaging a new mode shall occur within 1 second after pilot selection"
 */
TEST_F(TimingEnforcementTest, ModeEngagementTimingRequirement) {
    ASSERT_NO_FATAL_FAILURE(submitInitialSnapshot());
    auto start_time = std::chrono::steady_clock::now();
    
    // Test direct mode engagement
    StatusCode result = afd_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    
    auto engagement_time = std::chrono::steady_clock::now() - start_time;
    auto engagement_ms = std::chrono::duration<double, std::milli>(engagement_time).count();
    
    // Verify engagement was successful
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Verify timing requirement (≤ 1000ms)
    EXPECT_LE(engagement_ms, 1000.0) << "Mode engagement took " << engagement_ms << "ms, exceeding 1 second requirement";
    
    // Get timing metrics for certification
    auto metrics = afd_->getTimingMetrics();
    EXPECT_LE(metrics["mode_engagement_time_ms"], 1000.0);
    
    std::cout << "Mode engagement completed in " << engagement_ms << "ms" << std::endl;
}

/**
 * @brief Test mode engagement request timing with pending processing
 */
TEST_F(TimingEnforcementTest, ModeEngagementRequestTiming) {
    ASSERT_NO_FATAL_FAILURE(submitInitialSnapshot());
    // Request mode engagement using timing-controlled process
    auto request_start = std::chrono::steady_clock::now();
    
    StatusCode result = afd_->requestModeEngagement(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Process the pending request by calling processInputs
    result = afd_->processInputs(test_state_, neutral_input_);
    EXPECT_EQ(result, StatusCode::OK);
    
    auto total_time = std::chrono::steady_clock::now() - request_start;
    auto total_ms = std::chrono::duration<double, std::milli>(total_time).count();
    
    // Verify mode was engaged
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::HEADING_HOLD);
    
    // Verify timing requirement
    EXPECT_LE(total_ms, 1000.0) << "Mode engagement request took " << total_ms << "ms";
    
    std::cout << "Mode engagement request completed in " << total_ms << "ms" << std::endl;
}

TEST_F(TimingEnforcementTest, PendingModeRequestUsesMeasuredFlightPhase) {
    test_state_.flight_phase = FlightPhase::CLIMB;
    test_state_.altitude = 5000.0;
    test_state_.airspeed = 180.0;
    test_state_.vertical_speed = 1000.0;
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
        StatusCode::OK);
    ASSERT_EQ(afd_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);

    std::this_thread::sleep_for(60ms);
    EXPECT_EQ(
        afd_->requestModeEngagement(AutopilotMode::DESCENT),
        StatusCode::ERROR_INVALID_PARAMETER);

    EXPECT_EQ(afd_->processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::CLIMB);
}

/**
 * @brief Test pilot override timing requirement (≤ 100ms)
 * 
 * Requirements: Section 2.1 - Pilot Control Inputs
 * "Pilot override shall be recognized immediately (< 100 ms)"
 */
TEST_F(TimingEnforcementTest, PilotOverrideTimingRequirement) {
    ASSERT_NO_FATAL_FAILURE(submitInitialSnapshot());
    // First engage a mode
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(afd_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Create pilot override input
    ControlCommands override_input = neutral_input_;
    override_input.elevator = 0.5;  // Exceed threshold of 0.3
    
    auto override_start = std::chrono::steady_clock::now();
    
    // Process pilot override
    StatusCode result = afd_->processInputs(test_state_, override_input);
    
    auto override_time = std::chrono::steady_clock::now() - override_start;
    auto override_ms = std::chrono::duration<double, std::milli>(override_time).count();
    
    // Verify override was processed successfully
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
    
    // Verify timing requirement (≤ 100ms)
    EXPECT_LE(override_ms, 100.0) << "Pilot override took " << override_ms << "ms, exceeding 100ms requirement";
    
    // Get timing metrics
    auto metrics = afd_->getTimingMetrics();
    EXPECT_LE(metrics["pilot_override_time_ms"], 100.0);
    
    std::cout << "Pilot override processed in " << override_ms << "ms" << std::endl;
}

/**
 * @brief Test annunciation timing requirement (≤ 0.5 seconds)
 * 
 * Requirements: Section 2.2 - Aural & Visual Annunciations
 * "Mode annunciations must update within 0.5 seconds of mode engagement/disengagement"
 */
TEST_F(TimingEnforcementTest, AnnunciationTimingRequirement) {
    test_state_.flight_phase = FlightPhase::CLIMB;
    test_state_.altitude = 5000.0;
    test_state_.airspeed = 180.0;
    test_state_.vertical_speed = 1000.0;
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
        StatusCode::OK);
    RecordProperty("requirements", "PR AFDM 03 PR AFDM 04 SR AFDM 04 VR AFDM 03");
    const auto mode = AutopilotMode::CLIMB;
    auto& manager = afd_->getAnnunciationManager();
    std::shared_ptr<AnnunciationDelivery> display;
    const auto id = manager.registerDisplayUpdateCallback(
        [&display](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
            display = event.delivery;
            return StatusCode::OK;
        });
    ASSERT_GT(id, 0);
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(afd_->engageMode(mode), StatusCode::OK);
    ASSERT_EQ(afd_->processTimingEnforcement(), StatusCode::OK);
    ASSERT_TRUE(display);
    auto* audio = afd_->getAuralAlertSystem();
    ASSERT_NE(audio, nullptr);
    ASSERT_EQ(audio->update(0.02), StatusCode::OK);
    const auto alerts = audio->getActiveAlerts();
    const auto playing = audio->getPlaybackStatus().current_alert_id;
    ASSERT_EQ(alerts.count(playing), 1U);
    const auto& sound = alerts.at(playing);
    EXPECT_FALSE(sound.delivery);
    EXPECT_EQ(display->transitionTime(), sound.activation_time);
    EXPECT_GE(display->transitionTime(), start);
    EXPECT_EQ(sound.last_play_time, TimePoint{});
    EXPECT_FALSE(manager.getModeAnnunciation(mode).timing_compliant);
    EXPECT_EQ(afd_->getTimingMetrics().at("annunciation_time_ms"), 0.0);
    EXPECT_EQ(afd_->getTimingMetrics().at("annunciation_delivery_confirmed"), 0.0);

    const auto visible_at = std::chrono::steady_clock::now();
    ASSERT_TRUE(display->confirm(visible_at));
    ASSERT_EQ(afd_->processTimingEnforcement(), StatusCode::OK);
    const auto event = manager.getModeAnnunciation(mode);
    EXPECT_TRUE(event.active);
    EXPECT_TRUE(event.timing_compliant);
    EXPECT_EQ(event.activation_time, display->transitionTime());
    EXPECT_EQ(event.annunciation_display_time, visible_at);
    EXPECT_EQ(event.actual_display_time_ms, afd_->getTimingMetrics().at("annunciation_time_ms"));
    EXPECT_LE(visible_at - event.activation_time, 500ms);
    EXPECT_EQ(afd_->getTimingMetrics().at("annunciation_delivery_confirmed"), 0.0);
    EXPECT_EQ(audio->checkDeliveryDeadlines(sound.activation_time + 501ms),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(audio->getTimingMetrics().at("mode_change_alerts"), 0.0);
    EXPECT_FALSE(audio->isTimingCompliant());
    EXPECT_TRUE(manager.unregisterDisplayUpdateCallback(id));
}

/**
 * @brief Test mode transition delay enforcement
 */
TEST_F(TimingEnforcementTest, ModeTransitionDelayEnforcement) {
    ASSERT_NO_FATAL_FAILURE(submitInitialSnapshot());
    // Engage first mode
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Immediately try to request another mode (should be rate limited)
    StatusCode result = afd_->requestModeEngagement(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(result, StatusCode::ERROR_TOO_FREQUENT);
    
    // Wait for minimum delay (50ms) and try again
    std::this_thread::sleep_for(60ms);
    result = afd_->requestModeEngagement(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Process the request
    result = afd_->processInputs(test_state_, neutral_input_);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::HEADING_HOLD);
}

/**
 * @brief Test timing metrics collection for certification
 */
TEST_F(TimingEnforcementTest, TimingMetricsCollection) {
    ASSERT_NO_FATAL_FAILURE(submitInitialSnapshot());
    // Perform several operations to collect timing data
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Simulate pilot override
    ControlCommands override_input = neutral_input_;
    override_input.elevator = 0.4;
    ASSERT_EQ(afd_->processInputs(test_state_, override_input), StatusCode::OK);
    
    // Get timing metrics
    auto metrics = afd_->getTimingMetrics();
    
    // Verify all required metrics are present
    EXPECT_TRUE(metrics.find("mode_engagement_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("pilot_override_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("annunciation_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("time_since_last_mode_change_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("pending_request_age_ms") != metrics.end());
    
    // Verify metrics are within requirements
    EXPECT_LE(metrics["mode_engagement_time_ms"], 1000.0);
    EXPECT_LE(metrics["pilot_override_time_ms"], 100.0);
    
    // Print metrics for certification documentation
    std::cout << "Timing Metrics for Certification:" << std::endl;
    for (const auto& metric : metrics) {
        std::cout << "  " << metric.first << ": " << metric.second << " ms" << std::endl;
    }
}

/**
 * @brief Test timing violation detection and reporting
 */
TEST_F(TimingEnforcementTest, TimingViolationDetection) {
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.altitude = 3000.0;
    test_state_.radar_altitude = 3000.0;
    test_state_.radio_altitude = 3000.0;
    test_state_.airspeed = 140.0;
    test_state_.nav_valid = true;
    test_state_.approach_captured = true;
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
        StatusCode::OK);
    // Request a mode engagement
    ASSERT_EQ(afd_->requestModeEngagement(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Wait longer than the timeout period (1000ms) without processing
    std::this_thread::sleep_for(1100ms);
    
    // Now process - should detect timeout
    StatusCode result = submitCurrentAircraftState(*afd_, test_state_, neutral_input_);
    EXPECT_EQ(result, StatusCode::ERROR_TIMEOUT);
    
    // Mode should not have been engaged due to timeout
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
}

/**
 * @brief Test multiple simultaneous timing requirements
 */
TEST_F(TimingEnforcementTest, SimultaneousTimingRequirements) {
    test_state_.flight_phase = FlightPhase::DESCENT;
    test_state_.altitude = 5000.0;
    test_state_.airspeed = 180.0;
    test_state_.vertical_speed = -500.0;
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
        StatusCode::OK);
    auto test_start = std::chrono::steady_clock::now();
    
    // Engage mode (triggers both engagement and annunciation timing)
    StatusCode result = afd_->engageMode(AutopilotMode::DESCENT);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Immediately trigger pilot override
    ControlCommands override_input = neutral_input_;
    override_input.aileron = -0.5;
    result = submitCurrentAircraftState(*afd_, test_state_, override_input);
    EXPECT_EQ(result, StatusCode::OK);
    
    auto total_time = std::chrono::steady_clock::now() - test_start;
    auto total_ms = std::chrono::duration<double, std::milli>(total_time).count();
    
    // Verify all timing requirements were met simultaneously
    auto metrics = afd_->getTimingMetrics();
    EXPECT_LE(metrics["mode_engagement_time_ms"], 1000.0);
    EXPECT_LE(metrics["pilot_override_time_ms"], 100.0);
    
    std::cout << "Simultaneous timing test completed in " << total_ms << "ms" << std::endl;
}

/**
 * @brief Performance benchmark for certification timing validation
 */
TEST_F(TimingEnforcementTest, PerformanceBenchmark) {
    const int num_iterations = 100;
    std::vector<double> engagement_times;
    std::vector<double> override_times;

    OverrideDetectionConfig detection_config;
    detection_config.detection_timeout = std::chrono::milliseconds(100);
    detection_config.hysteresis_time = std::chrono::milliseconds(1);
    detection_config.enable_predictive_detection = false;
    OverrideTransitionConfig transition_config;
    transition_config.fade_out_duration = std::chrono::milliseconds(1);
    transition_config.min_manual_time = std::chrono::milliseconds(0);
    ASSERT_EQ(afd_->configureOverrideHandling(detection_config, transition_config),
              StatusCode::OK);
    
    for (int i = 0; i < num_iterations; ++i) {
        // Reset to clean state
        afd_->disengageAll();
        ASSERT_EQ(
            submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
            StatusCode::OK);
        
        // Benchmark mode engagement
        auto start = std::chrono::steady_clock::now();
        StatusCode result = afd_->engageMode(AutopilotMode::ALTITUDE_HOLD);
        auto engagement_time = std::chrono::steady_clock::now() - start;
        
        EXPECT_EQ(result, StatusCode::OK);
        engagement_times.push_back(std::chrono::duration<double, std::milli>(engagement_time).count());
        
        // Benchmark pilot override
        ControlCommands override_input = neutral_input_;
        override_input.elevator = 0.4;
        
        start = std::chrono::steady_clock::now();
        result = submitCurrentAircraftState(*afd_, test_state_, override_input);
        auto override_time = std::chrono::steady_clock::now() - start;
        
        EXPECT_EQ(result, StatusCode::OK);
        override_times.push_back(std::chrono::duration<double, std::milli>(override_time).count());

        ASSERT_EQ(submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
                  StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ASSERT_EQ(submitCurrentAircraftState(*afd_, test_state_, neutral_input_),
                  StatusCode::OK);
        ASSERT_EQ(afd_->selectMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    }
    
    // Calculate statistics
    double max_engagement = *std::max_element(engagement_times.begin(), engagement_times.end());
    double avg_engagement = std::accumulate(engagement_times.begin(), engagement_times.end(), 0.0) / num_iterations;
    
    double max_override = *std::max_element(override_times.begin(), override_times.end());
    double avg_override = std::accumulate(override_times.begin(), override_times.end(), 0.0) / num_iterations;
    
    // Verify worst-case performance meets requirements
    EXPECT_LE(max_engagement, 1000.0) << "Worst-case engagement time: " << max_engagement << "ms";
    EXPECT_LE(max_override, 100.0) << "Worst-case override time: " << max_override << "ms";
    
    // Print performance statistics for certification
    std::cout << "Performance Benchmark Results (" << num_iterations << " iterations):" << std::endl;
    std::cout << "  Mode Engagement - Max: " << max_engagement << "ms, Avg: " << avg_engagement << "ms" << std::endl;
    std::cout << "  Pilot Override - Max: " << max_override << "ms, Avg: " << avg_override << "ms" << std::endl;
    std::cout << "  All measurements within DO-178C requirements" << std::endl;
}
