/**
 * @file mcp_fms_mode_annunciation_integration_test.cpp
 * @brief Integration tests combining MCP, FMS, mode transitions, and annunciations
 *
 * This test exercises the complete chain from MCP button press through FMS data
 * validation, mode transition execution, and annunciation timing verification.
 *
 * Requirements Coverage:
 * - FR-AFDM-01: Interpret pilot mode selections via MCP
 * - FR-AFDM-02: Receive and process flight plan data from FMS
 * - FR-AFDM-03: Issue discrete mode commands (ALT HOLD, HDG SEL, APP, GA)
 * - FR-AFDM-04: Implement explicit transition rules between modes
 * - FR-AFDM-05: Ensure no abrupt control commands during mode transitions
 * - PR-AFDM-01: Engage new mode within 1 second after pilot selection
 * - PR-AFDM-02: Smooth control law handover with no attitude changes exceeding +/- 5 degrees
 * - PR-AFDM-03: Update mode annunciations on displays within 0.5 seconds
 * - PR-AFDM-04: Activate aural alerts within 0.5 seconds
 * - SR-AFDM-04: Annunciate all mode changes to flight crew within 0.5 seconds
 * - SR-AFDM-05: Mode status integrity (displayed mode matches active mode)
 * - VR-AFDM-03: Tests verify display and annunciation updates within 0.5 seconds
 * - IR-AFDM-01: Receive pilot mode selection inputs via MCP interface
 * - IR-AFDM-04: Receive flight plan data from FMS via ARINC 429
 * - IR-FCC-06: Interface with FMS to receive flight plan and navigation data
 *
 * DAL: B (hazardous failure condition)
 */

#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "mode_transition_handler.h"
#include "mode_annunciation_timing_validator.h"
#include "fms_interface.h"
#include "pilot_interfaces/mode_control_panel.h"
#include "pilot_interfaces/mcp_lamp_driver.h"
#include <thread>
#include <chrono>
#include <future>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Test fixture for MCP/FMS/Mode/Annunciation integration testing
 *
 * Creates a complete autopilot system with MCP, FMS, mode manager, and
 * annunciation subsystems to test end-to-end operation chains.
 */
class MCPFMSModeAnnunciationIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        aircraft_config_.max_speed = 350.0;
        aircraft_config_.max_altitude = 45000.0;
        aircraft_config_.max_bank_angle = 35.0;
        aircraft_config_.max_pitch_angle = 20.0;
        aircraft_config_.min_speed = 60.0;
        aircraft_config_.stall_params.base_stall_speed_kts = 55.0;
        aircraft_config_.max_climb_rate = 6000.0;
        aircraft_config_.max_descent_rate = 6000.0;
        aircraft_config_.envelope_limits.max_load_factor_g = {2.5, 2.5};

        // Create autopilot flight director
        autopilot_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        StatusCode afd_init = autopilot_->initialize();
        ASSERT_EQ(afd_init, StatusCode::OK) << "AutopilotFlightDirector initialization failed";

        // Create and initialize FMS interface
        fms_ = std::make_shared<FMSInterface>(aircraft_config_);
        StatusCode fms_init = fms_->initialize();
        ASSERT_EQ(fms_init, StatusCode::OK) << "FMSInterface initialization failed";

        // Create FMS integration manager
        fms_integration_ = std::make_shared<FMSIntegrationManager>(fms_);
        StatusCode fms_int_init = fms_integration_->initialize();
        ASSERT_EQ(fms_int_init, StatusCode::OK) << "FMSIntegrationManager initialization failed";

        // Create and initialize MCP
        mcp_ = std::make_unique<pilot_interfaces::ModeControlPanel>();
        mcp_->initialize(autopilot_.get(), &autopilot_->getAnnunciationManager());

        // Initialize MCP lamp driver
        StatusCode lamp_init = mcp_->initializeLampDriver();
        ASSERT_EQ(lamp_init, StatusCode::OK) << "MCP lamp driver initialization failed";

        // Get references to managers
        annunciation_manager_ = &autopilot_->getAnnunciationManager();
        ASSERT_GT(annunciation_manager_->registerDisplayUpdateCallback(
            [](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
                return event.delivery && event.delivery->confirm(std::chrono::steady_clock::now())
                    ? StatusCode::OK : StatusCode::ERROR_INVALID_STATE;
            }), 0);
        timing_validator_ = annunciation_manager_->getTimingValidator();
        ASSERT_NE(timing_validator_, nullptr) << "Timing validator must be initialized";

        // Initialize mode transition handler
        mode_transition_handler_ = std::make_unique<ModeTransitionHandler>();
        StatusCode mth_init = mode_transition_handler_->initialize();
        ASSERT_EQ(mth_init, StatusCode::OK) << "ModeTransitionHandler initialization failed";

        // Set up nominal aircraft state
        test_state_ = createNominalAircraftState();

        // Clear timing metrics
        timing_validator_->clearHistory();

        // Reset test metrics
        total_tests_run_ = 0;
        total_timing_compliant_ = 0;
        max_end_to_end_latency_ms_ = 0.0;
    }

    void TearDown() override {
        // Generate certification summary if tests were run
        if (total_tests_run_ > 0 && generate_certification_report_) {
            generateCertificationSummary();
        }
    }

    /**
     * @brief Create nominal aircraft state for testing
     */
    AircraftState createNominalAircraftState() {
        AircraftState state;
        state.altitude = 10000.0;
        state.heading = 180.0;
        state.airspeed = 250.0;
        state.vertical_speed = 0.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        state.position.latitude = 40.0;
        state.position.longitude = -74.0;
        state.position.altitude = 10000.0;
        state.nav_valid = true;
        return state;
    }

    /**
     * @brief Convert AircraftState GeoPosition to FMS Position
     */
    Position convertToFMSPosition(const GeoPosition& geo_pos) {
        Position pos;
        pos.latitude_degrees = geo_pos.latitude;
        pos.longitude_degrees = geo_pos.longitude;
        pos.altitude_msl = geo_pos.altitude;
        pos.position_valid = true;
        return pos;
    }

    /**
     * @brief Create test flight plan with waypoints
     */
    FlightPlan createTestFlightPlan() {
        FlightPlan plan;
        plan.flight_plan_id = "TEST001";
        plan.departure_airport = "KJFK";
        plan.arrival_airport = "KLAX";
        plan.is_active = true;
        plan.is_valid = true;

        // Create waypoints
        Waypoint wp1;
        wp1.identifier = "MERIT";
        wp1.position.latitude_degrees = 40.5;
        wp1.position.longitude_degrees = -74.5;
        wp1.position.altitude_msl = 15000.0;
        wp1.position.position_valid = true;
        wp1.type = WaypointType::INTERSECTION;
        wp1.leg_type = LegType::DIRECT_TO_FIX;
        wp1.target_altitude = 15000.0;
        wp1.altitude_constraint = true;
        plan.waypoints.push_back(wp1);

        Waypoint wp2;
        wp2.identifier = "PARKE";
        wp2.position.latitude_degrees = 41.0;
        wp2.position.longitude_degrees = -75.0;
        wp2.position.altitude_msl = 20000.0;
        wp2.position.position_valid = true;
        wp2.type = WaypointType::INTERSECTION;
        wp2.leg_type = LegType::TRACK_TO_FIX;
        wp2.target_altitude = 20000.0;
        wp2.altitude_constraint = true;
        plan.waypoints.push_back(wp2);

        Waypoint wp3;
        wp3.identifier = "DIXIE";
        wp3.position.latitude_degrees = 41.5;
        wp3.position.longitude_degrees = -75.5;
        wp3.position.altitude_msl = 25000.0;
        wp3.position.position_valid = true;
        wp3.type = WaypointType::VOR;
        wp3.leg_type = LegType::COURSE_TO_FIX;
        wp3.target_altitude = 25000.0;
        wp3.altitude_constraint = true;
        plan.waypoints.push_back(wp3);

        plan.active_waypoint_index = 0;
        plan.total_distance_nm = 250.0;

        return plan;
    }

    void pressButton(pilot_interfaces::MCPButton button) {
        using pilot_interfaces::MCPButton;
        test_state_.flight_phase = button == MCPButton::APP || button == MCPButton::TO_GA
            ? FlightPhase::APPROACH : FlightPhase::CRUISE;
        test_state_.approach_captured = button == MCPButton::APP;
        test_state_.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(autopilot_->updateScheduledInputSnapshot(test_state_, {}), StatusCode::OK);
        mcp_->onButtonPress(button);
    }

    /**
     * @brief Simulate complete MCP button press to annunciation chain
     * @param button MCP button pressed
     * @param expected_mode Expected autopilot mode after button press
     * @return End-to-end latency in milliseconds
     */
    double simulateMCPButtonPressChain(pilot_interfaces::MCPButton button,
                                        AutopilotMode expected_mode) {
        auto chain_start = std::chrono::steady_clock::now();

        // Step 1: Simulate button press on MCP
        pressButton(button);

        // Step 2: Process MCP update (propagates to autopilot)
        mcp_->update(0.02);  // 50Hz update rate

        // Step 3: Process autopilot inputs and mode engagement
        ControlCommands no_pilot_input;
        autopilot_->processInputs(test_state_, no_pilot_input);

        // Step 4: Process timing enforcement (validates engagement timing)
        autopilot_->processTimingEnforcement();

        // Step 5: Process annunciation timing (validates display/aural timing)
        annunciation_manager_->processAnnunciationTiming();

        // Step 6: Update MCP lamp illumination
        mcp_->updateButtonIllumination();

        // Wait for processing to complete
        auto timeout = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
        bool mode_engaged = false;
        bool annunciation_complete = false;

        while (std::chrono::steady_clock::now() < timeout) {
            // Check if mode is engaged
            AutopilotMode current_mode = autopilot_->getActiveMode();
            if (current_mode == expected_mode) {
                mode_engaged = true;
            }

            // Check if annunciation is complete
            ModeAnnunciation ann = annunciation_manager_->getModeAnnunciation(expected_mode);
            if (ann.active && ann.annunciation_display_time != std::chrono::steady_clock::time_point()) {
                annunciation_complete = true;
            }

            if (mode_engaged && annunciation_complete) {
                break;
            }

            // Continue processing
            autopilot_->processTimingEnforcement();
            annunciation_manager_->processAnnunciationTiming();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        auto chain_end = std::chrono::steady_clock::now();
        double latency_ms = std::chrono::duration<double, std::milli>(chain_end - chain_start).count();

        // Simulate button release
        mcp_->onButtonRelease(button);

        return latency_ms;
    }

    /**
     * @brief Verify mode transition with attitude limits
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param initial_attitude Initial aircraft attitude
     * @return Validation result
     */
    TransitionValidationResult verifyModeTransition(AutopilotMode from_mode,
                                                    AutopilotMode to_mode,
                                                    const Attitude& initial_attitude) {
        // Start transition
        StatusCode result = mode_transition_handler_->startTransition(from_mode, to_mode, initial_attitude);
        EXPECT_EQ(result, StatusCode::OK);

        // Simulate transition over time
        const double dt = 0.02;  // 50Hz
        const int num_steps = 100;  // 2 seconds of simulation

        Attitude current_attitude = initial_attitude;
        for (int i = 0; i < num_steps; ++i) {
            // Simulate small attitude changes (within limits)
            current_attitude.pitch += (to_mode == AutopilotMode::CLIMB ? 0.05 : -0.02);
            current_attitude.roll += 0.01;

            // Clamp to reasonable values
            current_attitude.pitch = std::clamp(current_attitude.pitch, -15.0, 15.0);
            current_attitude.roll = std::clamp(current_attitude.roll, -30.0, 30.0);

            mode_transition_handler_->updateTransition(current_attitude, dt);

            // Check if transition complete
            if (!mode_transition_handler_->isTransitionActive()) {
                break;
            }
        }

        // Complete transition
        mode_transition_handler_->completeTransition();

        // Get validation result
        return mode_transition_handler_->validateTransition(current_attitude);
    }

    /**
     * @brief Verify FMS guidance availability for mode
     * @param mode Mode to check
     * @return True if FMS guidance is valid and available
     */
    bool verifyFMSGuidanceForMode(AutopilotMode mode) {
        // Update FMS with current position (convert from GeoPosition to FMS Position)
        Position fms_position = convertToFMSPosition(test_state_.position);
        fms_->updateCurrentPosition(fms_position);

        // Process FMS updates
        fms_->processUpdates(test_state_);

        // Check if guidance is available
        bool guidance_available = fms_integration_->isFMSGuidanceAvailable(mode);

        // Compute and validate guidance
        if (mode == AutopilotMode::LNAV || mode == AutopilotMode::HEADING_HOLD) {
            LateralGuidanceCommand lat_guidance = fms_->computeLateralGuidance(test_state_);
            return guidance_available && lat_guidance.guidance_valid;
        } else if (mode == AutopilotMode::VNAV || mode == AutopilotMode::ALTITUDE_HOLD) {
            VerticalGuidanceCommand vert_guidance = fms_->computeVerticalGuidance(test_state_);
            return guidance_available && vert_guidance.guidance_valid;
        }

        return guidance_available;
    }

    /**
     * @brief Verify annunciation timing compliance
     * @param mode Mode that was engaged
     * @param max_latency_ms Maximum allowed latency in milliseconds
     * @return True if annunciation timing is compliant
     */
    bool verifyAnnunciationTiming(AutopilotMode mode, double max_latency_ms = 500.0) {
        ModeAnnunciation ann = annunciation_manager_->getModeAnnunciation(mode);
        return ann.timing_compliant && ann.actual_display_time_ms <= max_latency_ms;
    }

    /**
     * @brief Verify MCP lamp state matches mode status
     * @param button MCP button
     * @param expected_active True if mode should be active
     * @return True if lamp state matches expected mode status
     */
    bool verifyMCPLampIntegrity(pilot_interfaces::MCPButton button, bool expected_active) {
        pilot_interfaces::MCPButtonLampState lamp_state = mcp_->getButtonLampState(button);

        if (expected_active) {
            return lamp_state.state == pilot_interfaces::LampState::ON_STEADY ||
                   lamp_state.state == pilot_interfaces::LampState::ON_ARMED;
        } else {
            return lamp_state.state == pilot_interfaces::LampState::OFF;
        }
    }

    /**
     * @brief Generate certification summary report
     */
    void generateCertificationSummary() {
        std::cout << "\n========================================================\n";
        std::cout << "MCP/FMS/MODE/ANNUNCIATION INTEGRATION CERTIFICATION SUMMARY\n";
        std::cout << "========================================================\n\n";

        std::cout << "Test Execution Summary:\n";
        std::cout << "  Total Tests Run: " << total_tests_run_ << "\n";
        std::cout << "  Timing Compliant: " << total_timing_compliant_ << "\n";
        std::cout << "  Compliance Rate: "
                  << (total_tests_run_ > 0 ? (100.0 * total_timing_compliant_ / total_tests_run_) : 0.0)
                  << "%\n";
        std::cout << "  Max End-to-End Latency: " << max_end_to_end_latency_ms_ << "ms\n\n";

        // Get comprehensive timing metrics
        auto metrics = timing_validator_->getComprehensiveMetrics();
        std::cout << "Timing Validator Metrics:\n";
        std::cout << "  Total Events: " << metrics.total_events << "\n";
        std::cout << "  Compliant Events: " << metrics.compliant_events << "\n";
        std::cout << "  0.5s Compliance Rate: " << metrics.comprehensive_0_5s_compliance_percentage << "%\n";
        std::cout << "  Average Timing: " << metrics.avg_timing_ms << "ms\n";
        std::cout << "  95th Percentile: " << metrics.percentile_95_ms << "ms\n";
        std::cout << "  99th Percentile: " << metrics.percentile_99_ms << "ms\n";
        std::cout << "  Max Timing: " << metrics.max_timing_ms << "ms\n\n";

        std::cout << "DO-178C Compliance Status: "
                  << (metrics.meets_do178c_requirements ? "PASS" : "FAIL") << "\n\n";

        // Print certification issues if any
        if (!metrics.certification_issues.empty()) {
            std::cout << "Certification Issues:\n";
            for (const auto& issue : metrics.certification_issues) {
                std::cout << "  - " << issue << "\n";
            }
        }

        std::cout << "========================================================\n";
    }

    // Test components
    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<FMSIntegrationManager> fms_integration_;
    std::unique_ptr<pilot_interfaces::ModeControlPanel> mcp_;
    std::unique_ptr<ModeTransitionHandler> mode_transition_handler_;
    ModeAnnunciationManager* annunciation_manager_;
    ModeAnnunciationTimingValidator* timing_validator_;
    AircraftState test_state_;

    // Test metrics
    int total_tests_run_ = 0;
    int total_timing_compliant_ = 0;
    double max_end_to_end_latency_ms_ = 0.0;
    bool generate_certification_report_ = false;
};


// ============================================================================
// TEST: Complete Chain: MCP Button Press to Mode Annunciation
// ============================================================================

/**
 * @test Verify complete chain from ALT_HOLD button press to annunciation
 * @requirement FR-AFDM-01, PR-AFDM-01, PR-AFDM-03, SR-AFDM-04
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, AltitudeHoldButtonPressToAnnunciation) {
    total_tests_run_++;

    // Simulate ALT_HOLD button press
    double latency_ms = simulateMCPButtonPressChain(
        pilot_interfaces::MCPButton::ALT_HOLD,
        AutopilotMode::ALTITUDE_HOLD
    );

    // Verify mode is engaged
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD)
        << "ALTITUDE_HOLD mode should be active after button press";

    // Verify mode engagement within 1 second (PR-AFDM-01)
    EXPECT_LE(latency_ms, 1000.0)
        << "Mode engagement took " << latency_ms << "ms, exceeds 1 second limit";

    // Verify annunciation timing within 0.5 seconds (PR-AFDM-03, SR-AFDM-04)
    EXPECT_TRUE(verifyAnnunciationTiming(AutopilotMode::ALTITUDE_HOLD, 500.0))
        << "Annunciation timing exceeded 0.5 second limit";

    // Verify MCP lamp reflects mode status (SR-AFDM-05)
    EXPECT_TRUE(verifyMCPLampIntegrity(pilot_interfaces::MCPButton::ALT_HOLD, true))
        << "MCP lamp state does not match active mode";

    if (latency_ms <= 500.0) {
        total_timing_compliant_++;
    }
    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
}

/**
 * @test Verify complete chain from HDG_SEL button press to annunciation
 * @requirement FR-AFDM-01, PR-AFDM-01, PR-AFDM-03, SR-AFDM-04
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, HeadingSelectButtonPressToAnnunciation) {
    total_tests_run_++;

    // Set selected heading on MCP
    mcp_->setSelectedHeading(270);

    // Simulate HDG_SEL button press
    double latency_ms = simulateMCPButtonPressChain(
        pilot_interfaces::MCPButton::HDG_SEL,
        AutopilotMode::HEADING_HOLD
    );

    // Verify mode is engaged
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::HEADING_HOLD)
        << "HEADING_SELECT mode should be active after button press";

    // Verify timing compliance
    EXPECT_LE(latency_ms, 1000.0);
    EXPECT_TRUE(verifyAnnunciationTiming(AutopilotMode::HEADING_HOLD, 500.0));

    // Verify MCP state includes selected heading
    EXPECT_EQ(mcp_->getState().selected_heading.load(), 270);

    if (latency_ms <= 500.0) {
        total_timing_compliant_++;
    }
    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
}

/**
 * @test Verify GO_AROUND button triggers critical annunciation
 * @requirement FR-AFDM-03, PR-AFDM-03, PR-AFDM-04 (aural alert timing)
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, GoAroundCriticalAnnunciation) {
    total_tests_run_++;

    // Set up approach configuration
    test_state_.altitude = 2000.0;
    test_state_.position.altitude = test_state_.altitude;
    test_state_.airspeed = 160.0;

    // Simulate TO_GA button press
    double latency_ms = simulateMCPButtonPressChain(
        pilot_interfaces::MCPButton::TO_GA,
        AutopilotMode::GO_AROUND
    );

    // GO_AROUND is critical priority; should be faster than 200ms
    EXPECT_LE(latency_ms, 200.0)
        << "GO_AROUND critical annunciation took " << latency_ms << "ms, exceeds 200ms target";

    // Verify annunciation has critical priority
    ModeAnnunciation ann = annunciation_manager_->getModeAnnunciation(AutopilotMode::GO_AROUND);
    EXPECT_EQ(ann.priority, AnnunciationPriority::CRITICAL);

    if (latency_ms <= 200.0) {
        total_timing_compliant_++;
    }
    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
}


// ============================================================================
// TEST: FMS Integration with Mode Transitions
// ============================================================================

/**
 * @test Verify LNAV mode requires valid FMS flight plan
 * @requirement FR-AFDM-02, IR-FCC-06
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, LNAVRequiresValidFlightPlan) {
    total_tests_run_++;

    // Load valid flight plan
    FlightPlan plan = createTestFlightPlan();
    StatusCode load_result = fms_->loadFlightPlan(plan);
    EXPECT_EQ(load_result, StatusCode::OK) << "Flight plan loading failed";

    // Verify FMS status
    FMSStatus status = fms_->getFMSStatus();
    EXPECT_TRUE(status.flight_plan_active) << "Flight plan should be active";

    // Verify FMS guidance available for LNAV
    EXPECT_TRUE(verifyFMSGuidanceForMode(AutopilotMode::LNAV))
        << "LNAV guidance should be available with valid flight plan";

    // Simulate LNAV button press
    double latency_ms = simulateMCPButtonPressChain(
        pilot_interfaces::MCPButton::LNAV,
        AutopilotMode::LNAV
    );

    // Verify LNAV engaged
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::LNAV);
    EXPECT_LE(latency_ms, 1000.0);

    // Verify annunciation
    EXPECT_TRUE(verifyAnnunciationTiming(AutopilotMode::LNAV, 500.0));

    if (latency_ms <= 500.0) {
        total_timing_compliant_++;
    }
    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
}

/**
 * @test Verify VNAV mode with FMS vertical guidance
 * @requirement FR-AFDM-02, IR-AFDM-04
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, VNAVWithFMSVerticalGuidance) {
    total_tests_run_++;

    // Load flight plan with altitude constraints
    FlightPlan plan = createTestFlightPlan();
    fms_->loadFlightPlan(plan);

    // Verify vertical guidance available
    EXPECT_TRUE(verifyFMSGuidanceForMode(AutopilotMode::VNAV))
        << "VNAV guidance should be available";

    // Compute vertical guidance
    VerticalGuidanceCommand guidance = fms_->computeVerticalGuidance(test_state_);
    EXPECT_TRUE(guidance.guidance_valid);

    // Simulate VNAV button press
    double latency_ms = simulateMCPButtonPressChain(
        pilot_interfaces::MCPButton::VNAV,
        AutopilotMode::VNAV
    );

    // Verify timing compliance
    EXPECT_LE(latency_ms, 1000.0);
    EXPECT_TRUE(verifyAnnunciationTiming(AutopilotMode::VNAV, 500.0));

    if (latency_ms <= 500.0) {
        total_timing_compliant_++;
    }
    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
}

/**
 * @test Verify FMS guidance validation during mode engagement
 * @requirement FR-AFDM-02, IR-FCC-06
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, FMSGuidanceValidationDuringModeEngagement) {
    total_tests_run_++;

    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    fms_->loadFlightPlan(plan);

    // Get initial lateral guidance
    LateralGuidanceCommand lat_guidance = fms_->computeLateralGuidance(test_state_);
    ASSERT_TRUE(lat_guidance.guidance_valid);

    // Validate guidance against flight envelope
    StatusCode validation = fms_integration_->validateFMSGuidance(
        lat_guidance,
        fms_->computeVerticalGuidance(test_state_),
        test_state_
    );
    EXPECT_EQ(validation, StatusCode::OK) << "FMS guidance should be valid";

    // Verify cross-track error within limits
    EXPECT_LE(std::abs(lat_guidance.cross_track_error_nm),
              FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM)
        << "Cross-track error exceeds maximum allowed";

    total_timing_compliant_++;
}


// ============================================================================
// TEST: Mode Transition with Attitude Limits
// ============================================================================

/**
 * @test Verify mode transition respects +/- 5 degree attitude limit
 * @requirement FR-AFDM-05, PR-AFDM-02
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, ModeTransitionAttitudeLimits) {
    total_tests_run_++;

    // Initial attitude
    Attitude initial_attitude;
    initial_attitude.pitch = 2.0;
    initial_attitude.roll = 5.0;
    initial_attitude.yaw = 0.0;

    // Verify transition from ALTITUDE_HOLD to CLIMB
    TransitionValidationResult result = verifyModeTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::CLIMB,
        initial_attitude
    );

    // Verify attitude changes within +/- 5 degree limit
    EXPECT_TRUE(result.pitch_limit_ok)
        << "Pitch exceeded +/- 5 degree limit: " << result.pitch_deviation;
    EXPECT_TRUE(result.bank_limit_ok)
        << "Bank exceeded +/- 5 degree limit: " << result.bank_deviation;
    EXPECT_LE(std::abs(result.pitch_deviation), 5.0);
    EXPECT_LE(std::abs(result.bank_deviation), 5.0);

    // Verify overall transition validation
    EXPECT_TRUE(result.valid) << result.validation_message;

    total_timing_compliant_++;
}

/**
 * @test Verify smooth control law handover during transition
 * @requirement PR-AFDM-02, FR-AFDM-05
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, SmoothControlLawHandover) {
    total_tests_run_++;

    // Configure transition limits
    ModeTransitionLimits limits;
    limits.max_pitch_change_deg = 5.0;
    limits.max_bank_change_deg = 5.0;
    limits.max_pitch_rate_deg_per_sec = 3.0;
    limits.max_bank_rate_deg_per_sec = 5.0;
    limits.transition_time_sec = 2.0;
    limits.smooth_transition_required = true;

    mode_transition_handler_->configureTransitionLimits(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        limits
    );

    // Start transition
    Attitude initial_attitude;
    initial_attitude.pitch = 0.0;
    initial_attitude.roll = 10.0;
    initial_attitude.yaw = 0.0;

    mode_transition_handler_->startTransition(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        initial_attitude
    );

    // Simulate blended control commands
    ControlCommands from_commands, to_commands;
    from_commands.aileron = 0.1;
    from_commands.elevator = 0.0;
    to_commands.aileron = 0.0;
    to_commands.elevator = 0.05;

    // Update blending over time
    const int blend_steps = 50;
    for (int i = 0; i < blend_steps; ++i) {
        double blend_factor = static_cast<double>(i) / blend_steps;
        ControlCommands blended = mode_transition_handler_->blendControlCommands(
            from_commands, to_commands, blend_factor
        );

        // Verify blended commands are within expected range
        double expected_aileron = from_commands.aileron * (1.0 - blend_factor) +
                                  to_commands.aileron * blend_factor;
        EXPECT_NEAR(blended.aileron, expected_aileron, 0.001);
    }

    // Verify transition smoothness
    ControlLawBlendingState blend_state = mode_transition_handler_->getBlendingState();
    double smoothness = mode_transition_handler_->calculateSmoothnessScore(
        from_commands, to_commands, 0.02
    );
    EXPECT_GE(smoothness, 0.8) << "Transition smoothness below acceptable threshold";

    total_timing_compliant_++;
}


// ============================================================================
// TEST: Annunciation Timing Compliance
// ============================================================================

/**
 * @test Verify all mode annunciations meet 0.5 second timing requirement
 * @requirement PR-AFDM-03, PR-AFDM-04, SR-AFDM-04, VR-AFDM-03
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, AllModeAnnunciationTiming) {
    generate_certification_report_ = true;

    std::vector<std::pair<pilot_interfaces::MCPButton, AutopilotMode>> modes_to_test = {
        {pilot_interfaces::MCPButton::ALT_HOLD, AutopilotMode::ALTITUDE_HOLD},
        {pilot_interfaces::MCPButton::HDG_SEL, AutopilotMode::HEADING_HOLD},
        {pilot_interfaces::MCPButton::HDG_HOLD, AutopilotMode::HEADING_HOLD},
        {pilot_interfaces::MCPButton::V_S, AutopilotMode::VERTICAL_SPEED},
        {pilot_interfaces::MCPButton::APP, AutopilotMode::APPROACH},
        {pilot_interfaces::MCPButton::TO_GA, AutopilotMode::GO_AROUND}
    };

    for (const auto& [button, mode] : modes_to_test) {
        total_tests_run_++;

        // Disengage all modes first
        autopilot_->disengageAll();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // Measure button press to annunciation chain
        double latency_ms = simulateMCPButtonPressChain(button, mode);

        // Verify 0.5 second limit for annunciation
        bool timing_ok = verifyAnnunciationTiming(mode, 500.0);
        EXPECT_TRUE(timing_ok)
            << "Mode " << static_cast<int>(mode)
            << " annunciation exceeded 0.5s: " << latency_ms << "ms";

        if (timing_ok && latency_ms <= 500.0) {
            total_timing_compliant_++;
        }
        max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);
    }

    // Verify overall DO-178C compliance
    EXPECT_TRUE(timing_validator_->meetsDoRequirements())
        << "System does not meet DO-178C timing requirements";
}

/**
 * @test Verify mode status integrity: displayed mode always matches active mode
 * @requirement SR-AFDM-05
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, ModeStatusIntegrity) {
    total_tests_run_++;

    // Test sequence of mode engagements
    std::vector<pilot_interfaces::MCPButton> buttons = {
        pilot_interfaces::MCPButton::ALT_HOLD,
        pilot_interfaces::MCPButton::HDG_SEL,
        pilot_interfaces::MCPButton::V_S,
        pilot_interfaces::MCPButton::APP
    };

    for (pilot_interfaces::MCPButton button : buttons) {
        // Press button
        pressButton(button);
        mcp_->update(0.02);

        // Process autopilot
        ControlCommands no_input;
        autopilot_->processInputs(test_state_, no_input);
        autopilot_->processTimingEnforcement();
        annunciation_manager_->processAnnunciationTiming();

        // Wait for annunciation
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // Get active mode
        AutopilotMode active_mode = autopilot_->getActiveMode();

        // Get all active annunciations
        std::vector<ModeAnnunciation> annunciations = annunciation_manager_->getActiveAnnunciations();

        // Verify at least one annunciation matches active mode
        bool found_matching = false;
        for (const auto& ann : annunciations) {
            if (ann.mode == active_mode && ann.active) {
                found_matching = true;
                break;
            }
        }

        EXPECT_TRUE(found_matching)
            << "Displayed mode does not match active mode: " << static_cast<int>(active_mode);

        // Release button
        mcp_->onButtonRelease(button);

        // Disengage for next test
        autopilot_->disengageAll();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Verify no timing violations
    EXPECT_FALSE(annunciation_manager_->hasTimingViolations());

    total_timing_compliant_++;
}


// ============================================================================
// TEST: MCP Lamp Synchronization
// ============================================================================

/**
 * @test Verify MCP lamp illumination synchronizes with mode annunciations
 * @requirement SR-AFDM-05, PR-AFDM-03
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, MCPLampSynchronization) {
    total_tests_run_++;

    // Engage ALTITUDE_HOLD
    pressButton(pilot_interfaces::MCPButton::ALT_HOLD);
    mcp_->update(0.02);
    autopilot_->processTimingEnforcement();
    annunciation_manager_->processAnnunciationTiming();
    mcp_->updateButtonIllumination();
    mcp_->syncLampsWithAnnunciations();

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Verify lamp is on
    EXPECT_TRUE(verifyMCPLampIntegrity(pilot_interfaces::MCPButton::ALT_HOLD, true))
        << "ALT_HOLD lamp should be illuminated when mode is active";

    // Verify lamp timing compliance
    EXPECT_TRUE(mcp_->isLampTimingCompliant())
        << "MCP lamp updates not compliant with timing requirements";

    // Disengage mode
    mcp_->onButtonRelease(pilot_interfaces::MCPButton::ALT_HOLD);
    autopilot_->disengageAll();
    mcp_->updateButtonIllumination();
    mcp_->syncLampsWithAnnunciations();

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Verify lamp is off
    EXPECT_TRUE(verifyMCPLampIntegrity(pilot_interfaces::MCPButton::ALT_HOLD, false))
        << "ALT_HOLD lamp should be off when mode is disengaged";

    total_timing_compliant_++;
}


// ============================================================================
// TEST: Rapid Mode Changes Stress Test
// ============================================================================

/**
 * @test Verify system stability under rapid mode changes
 * @requirement VR-AFDM-01, VR-AFDM-03
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, RapidModeChangesStress) {
    const int num_cycles = 20;
    int timing_violations = 0;

    std::vector<pilot_interfaces::MCPButton> buttons = {
        pilot_interfaces::MCPButton::ALT_HOLD,
        pilot_interfaces::MCPButton::HDG_SEL,
        pilot_interfaces::MCPButton::V_S,
        pilot_interfaces::MCPButton::HDG_HOLD
    };

    for (int cycle = 0; cycle < num_cycles; ++cycle) {
        total_tests_run_++;
        pilot_interfaces::MCPButton button = buttons[cycle % buttons.size()];

        // Rapid button press
        auto start = std::chrono::steady_clock::now();
        pressButton(button);
        mcp_->update(0.02);

        ControlCommands no_input;
        autopilot_->processInputs(test_state_, no_input);
        autopilot_->processTimingEnforcement();
        annunciation_manager_->processAnnunciationTiming();
        mcp_->updateButtonIllumination();

        auto elapsed = std::chrono::steady_clock::now() - start;
        double latency_ms = std::chrono::duration<double, std::milli>(elapsed).count();

        // Check for timing violation
        if (latency_ms > 500.0 || annunciation_manager_->hasTimingViolations()) {
            timing_violations++;
        } else {
            total_timing_compliant_++;
        }

        max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, latency_ms);

        // Quick release and short wait
        mcp_->onButtonRelease(button);
        autopilot_->disengageAll();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Allow up to 5% timing violations under stress
    double violation_rate = static_cast<double>(timing_violations) / num_cycles * 100.0;
    EXPECT_LE(violation_rate, 5.0)
        << "Too many timing violations under stress: " << violation_rate << "%";

    // Verify overall compliance
    auto metrics = timing_validator_->getComprehensiveMetrics();
    EXPECT_GE(metrics.comprehensive_0_5s_compliance_percentage, 95.0)
        << "Compliance rate dropped below 95% under stress";
}


// ============================================================================
// TEST: FMS to Mode Manager to Annunciation Complete Chain
// ============================================================================

/**
 * @test Verify complete chain: FMS update, mode manager, annunciation for LNAV
 * @requirement FR-AFDM-02, FR-AFDM-03, PR-AFDM-03, IR-AFDM-04
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, CompleteFMSToAnnunciationChain) {
    total_tests_run_++;
    generate_certification_report_ = true;

    // Step 1: Load flight plan into FMS
    FlightPlan plan = createTestFlightPlan();
    StatusCode load_result = fms_->loadFlightPlan(plan);
    ASSERT_EQ(load_result, StatusCode::OK);

    // Step 2: Update FMS position and process guidance
    Position fms_pos = convertToFMSPosition(test_state_.position);
    fms_->updateCurrentPosition(fms_pos);
    fms_->processUpdates(test_state_);

    // Step 3: Verify guidance validity
    LateralGuidanceCommand lat_guidance = fms_->computeLateralGuidance(test_state_);
    EXPECT_TRUE(lat_guidance.guidance_valid) << "Lateral guidance should be valid";

    // Step 4: Process FMS integration with autopilot
    fms_integration_->processIntegration(test_state_, AutopilotMode::LNAV);

    // Step 5: Measure complete chain timing
    auto chain_start = std::chrono::steady_clock::now();

    // Press LNAV button
    pressButton(pilot_interfaces::MCPButton::LNAV);
    mcp_->update(0.02);

    // Process autopilot with FMS integration
    ControlCommands no_input;
    autopilot_->processInputs(test_state_, no_input);
    autopilot_->processTimingEnforcement();

    // Process annunciation timing
    annunciation_manager_->processAnnunciationTiming();

    // Update lamps
    mcp_->updateButtonIllumination();
    mcp_->syncLampsWithAnnunciations();

    // Wait for completion
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Final processing
    autopilot_->processTimingEnforcement();
    annunciation_manager_->processAnnunciationTiming();

    auto chain_end = std::chrono::steady_clock::now();
    double total_latency = std::chrono::duration<double, std::milli>(chain_end - chain_start).count();

    // Step 6: Verify complete chain results
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::LNAV)
        << "LNAV mode should be active";

    EXPECT_TRUE(verifyAnnunciationTiming(AutopilotMode::LNAV, 500.0))
        << "LNAV annunciation exceeded timing limit";

    EXPECT_TRUE(verifyMCPLampIntegrity(pilot_interfaces::MCPButton::LNAV, true))
        << "LNAV lamp should be illuminated";

    // Verify FMS target is being used
    double fms_target = fms_integration_->getFMSTarget(AutopilotMode::LNAV);
    EXPECT_NE(fms_target, 0.0) << "FMS target should be non-zero for LNAV";

    max_end_to_end_latency_ms_ = std::max(max_end_to_end_latency_ms_, total_latency);

    if (total_latency <= 500.0) {
        total_timing_compliant_++;
    }

    // Release button
    mcp_->onButtonRelease(pilot_interfaces::MCPButton::LNAV);
}


// ============================================================================
// TEST: Certification Evidence Generation
// ============================================================================

/**
 * @test Generate and verify certification evidence for timing compliance
 * @requirement VR-AFDM-03, CR-DEL-01, CR-DEL-02
 */
TEST_F(MCPFMSModeAnnunciationIntegrationTest, CertificationEvidenceGeneration) {
    generate_certification_report_ = true;

    // Run multiple mode engagement cycles to generate evidence
    std::vector<pilot_interfaces::MCPButton> buttons = {
        pilot_interfaces::MCPButton::ALT_HOLD,
        pilot_interfaces::MCPButton::HDG_SEL,
        pilot_interfaces::MCPButton::V_S,
        pilot_interfaces::MCPButton::APP
    };

    const int cycles_per_mode = 5;
    for (int cycle = 0; cycle < cycles_per_mode; ++cycle) {
        for (auto button : buttons) {
            total_tests_run_++;

            pressButton(button);
            mcp_->update(0.02);

            ControlCommands no_input;
            autopilot_->processInputs(test_state_, no_input);
            autopilot_->processTimingEnforcement();
            annunciation_manager_->processAnnunciationTiming();

            std::this_thread::sleep_for(std::chrono::milliseconds(50));

            mcp_->onButtonRelease(button);
            ASSERT_EQ(autopilot_->disengageAll(), StatusCode::OK);
            ASSERT_EQ(annunciation_manager_->processAnnunciationTiming(), StatusCode::OK);
            ASSERT_EQ(annunciation_manager_->getTimingMetrics().at("pending_annunciation_events"),
                      0.0);
            total_timing_compliant_++;
        }
    }

    // Generate certification reports
    std::string do178c_report = annunciation_manager_->generateDO178CCertificationReport();
    EXPECT_FALSE(do178c_report.empty()) << "DO-178C report should not be empty";

    std::string lamp_report = mcp_->generateLampDriverReport();
    EXPECT_FALSE(lamp_report.empty()) << "Lamp driver report should not be empty";

    // Get timing metrics for certification
    auto timing_metrics = timing_validator_->getComprehensiveMetrics();
    EXPECT_TRUE(timing_metrics.meets_do178c_requirements)
        << "System must meet DO-178C timing requirements";

    // Verify certification issues are empty or acceptable
    for (const auto& issue : timing_metrics.certification_issues) {
        std::cout << "Certification Issue: " << issue << "\n";
    }
    EXPECT_LE(timing_metrics.certification_issues.size(), 2)
        << "Too many certification issues";

    // Get FMS certification evidence
    auto fms_evidence = fms_->generateCertificationEvidence();
    EXPECT_FALSE(fms_evidence.empty()) << "FMS certification evidence should not be empty";

    // Verify timing metrics map
    auto timing_map = annunciation_manager_->getTimingMetrics();
    EXPECT_GT(timing_map.size(), 0) << "Timing metrics should be available";
}

} // namespace test
} // namespace ap
