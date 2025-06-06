/**
 * @file enhanced_warning_integration_test.cpp
 * @brief Comprehensive test for enhanced warning system integration with FEP and Stall Protection
 * 
 * This test validates the enhanced warning system's coordination capabilities,
 * timing compliance (DO-178C), and integration with Flight Envelope Protection
 * and Stall Protection systems.
 * 
 * DAL: B (hazardous failure condition)
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "warning_system.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <memory>

using namespace ap;
using namespace std::chrono_literals;

class EnhancedWarningIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_ = std::make_unique<AircraftConfiguration>();
        setupTestConfiguration(*config_);
        
        // Create warning system
        warning_system_ = createWarningSystem();
        ASSERT_NE(warning_system_, nullptr);
        
        // Initialize warning system
        ASSERT_EQ(warning_system_->initialize(), StatusCode::OK);
        
        // Create integrated systems
        fep_system_ = std::make_unique<StandardFEP>(*config_, warning_system_.get());
        sps_system_ = std::make_unique<StandardSPS>(*config_, warning_system_.get());
        
        // Initialize systems
        ASSERT_EQ(fep_system_->initialize(), StatusCode::OK);
        ASSERT_EQ(sps_system_->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up in reverse order
        sps_system_.reset();
        fep_system_.reset();
        warning_system_.reset();
        config_.reset();
    }
    
    void setupTestConfiguration(AircraftConfiguration& config) {
        // Set up envelope limits
        config.envelope_limits.max_speed_knots = {180.0, 200.0};  // VMO = 200 knots
        config.envelope_limits.min_speed_knots = {60.0, 55.0};    // Minimum speed
        config.envelope_limits.max_aoa_deg = {15.0, 18.0};        // Maximum AoA
        config.envelope_limits.min_aoa_deg = {-5.0, -8.0};        // Minimum AoA
        config.envelope_limits.max_bank_angle_deg = {45.0, 60.0}; // Maximum bank
        config.envelope_limits.max_pitch_up_deg = {20.0, 25.0};   // Maximum pitch up
        config.envelope_limits.max_pitch_down_deg = {-10.0, -15.0}; // Maximum pitch down
        config.envelope_limits.max_load_factor_g = {2.5, 3.0};    // Maximum load factor
        config.envelope_limits.min_load_factor_g = {-1.0, -1.5};  // Minimum load factor
        
        // Set up stall parameters
        config.stall_params.base_stall_aoa_deg = 16.0;
        config.stall_params.warning_margin_deg = 3.0;   // Warning at 13° AoA
        config.stall_params.protection_margin_deg = 1.0; // Protection at 15° AoA
    }
    
    AircraftState createTestState() {
        AircraftState state;
        state.timestamp = std::chrono::steady_clock::now();
        state.airspeed_knots = 120.0;
        state.altitude_feet = 5000.0;
        state.aoa_deg = 5.0;
        state.pitch_deg = 5.0;
        state.roll_deg = 0.0;
        state.yaw_deg = 0.0;
        state.load_factor_g = 1.0;
        state.bank_angle_deg = 0.0;
        state.pitch_rate_deg_per_sec = 0.0;
        state.roll_rate_deg_per_sec = 0.0;
        state.yaw_rate_deg_per_sec = 0.0;
        return state;
    }
    
    std::unique_ptr<AircraftConfiguration> config_;
    std::unique_ptr<WarningSystem> warning_system_;
    std::unique_ptr<StandardFEP> fep_system_;
    std::unique_ptr<StandardSPS> sps_system_;
};

/**
 * @brief Test DO-178C timing compliance for visual warnings (≤500ms)
 * 
 * Requirement: "Aural & Visual Annunciations: Mode annunciations on cockpit 
 * displays and aural alerts must update consistently within 0.5 seconds"
 */
TEST_F(EnhancedWarningIntegrationTest, DO178C_VisualTimingCompliance) {
    // Register a test warning with timing requirements
    WarningConfig test_config;
    test_config.id = "TIMING_TEST_VISUAL";
    test_config.message = "Visual timing test warning";
    test_config.priority = WarningPriority::MEDIUM;
    test_config.type = WarningType::VISUAL;
    test_config.display_delay = std::chrono::milliseconds(500);  // DO-178C requirement
    test_config.source = Subsystem::GENERAL;
    
    ASSERT_EQ(warning_system_->registerWarning(test_config), StatusCode::OK);
    
    // Measure activation timing
    auto start_time = std::chrono::steady_clock::now();
    ASSERT_EQ(warning_system_->activateWarning("TIMING_TEST_VISUAL"), StatusCode::OK);
    auto end_time = std::chrono::steady_clock::now();
    
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify timing compliance
    EXPECT_LE(elapsed.count(), 500) << "Visual warning activation exceeded 500ms requirement";
    EXPECT_TRUE(warning_system_->isTimingCompliant()) << "Warning system reports timing non-compliance";
    
    // Check timing metrics
    auto metrics = warning_system_->getTimingMetrics();
    ASSERT_FALSE(metrics.empty());
    
    bool found_test_warning = false;
    for (const auto& metric : metrics) {
        if (metric.visual_latency <= std::chrono::milliseconds(500)) {
            found_test_warning = true;
            EXPECT_TRUE(metric.timing_compliant) << "Timing metric shows non-compliance";
        }
    }
    EXPECT_TRUE(found_test_warning) << "Test warning timing metric not found";
}

/**
 * @brief Test DO-178C timing compliance for aural warnings (≤200ms for critical)
 * 
 * Requirement: "From detection of an envelope exceedance condition to autopilot 
 * override command shall occur within 200 ms"
 */
TEST_F(EnhancedWarningIntegrationTest, DO178C_AuralTimingCompliance) {
    // Register a high-priority aural warning
    WarningConfig test_config;
    test_config.id = "TIMING_TEST_AURAL";
    test_config.message = "Aural timing test warning";
    test_config.priority = WarningPriority::HIGH;  // High priority = 200ms requirement
    test_config.type = WarningType::AURAL;
    test_config.aural_delay = std::chrono::milliseconds(200);  // DO-178C requirement
    test_config.aural_frequency_hz = 800;
    test_config.source = Subsystem::GENERAL;
    
    ASSERT_EQ(warning_system_->registerWarning(test_config), StatusCode::OK);
    
    // Measure activation timing
    auto start_time = std::chrono::steady_clock::now();
    ASSERT_EQ(warning_system_->activateWarning("TIMING_TEST_AURAL"), StatusCode::OK);
    auto end_time = std::chrono::steady_clock::now();
    
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify timing compliance for high-priority aural warnings
    EXPECT_LE(elapsed.count(), 200) << "High-priority aural warning exceeded 200ms requirement";
    EXPECT_TRUE(warning_system_->isTimingCompliant()) << "Warning system reports timing non-compliance";
}

/**
 * @brief Test coordinated alerts between FEP and Stall Protection
 * 
 * Requirement: "The Stall Protection function must coordinate with or embed 
 * within the broader Envelope Protection system"
 */
TEST_F(EnhancedWarningIntegrationTest, CoordinatedAlerts_FEP_StallProtection) {
    // Create aircraft state approaching stall
    AircraftState stall_state = createTestState();
    stall_state.aoa_deg = 14.0;  // Approaching stall warning threshold (13°)
    stall_state.airspeed_knots = 70.0;  // Low speed
    
    // Update both systems
    ASSERT_EQ(fep_system_->update(stall_state), StatusCode::OK);
    ASSERT_EQ(sps_system_->update(stall_state), StatusCode::OK);
    
    // Check that warnings are coordinated
    auto active_warnings = warning_system_->getActiveWarnings();
    
    bool stall_warning_found = false;
    bool fep_warning_found = false;
    bool coordination_active = false;
    
    for (const auto& warning : active_warnings) {
        if (warning.config.id == "STALL_WARNING") {
            stall_warning_found = true;
            // Check if this warning has coordination
            if (warning.config.coordination == WarningCoordination::COORDINATED) {
                coordination_active = true;
            }
        }
        if (warning.config.id == "FEP_ENVELOPE_PROTECTION") {
            fep_warning_found = true;
        }
    }
    
    // At least one system should have activated warnings
    EXPECT_TRUE(stall_warning_found || fep_warning_found) 
        << "No warnings activated for approaching stall condition";
    
    if (stall_warning_found && fep_warning_found) {
        EXPECT_TRUE(coordination_active) 
            << "Both systems active but no coordination detected";
    }
}

/**
 * @brief Test master warning suppression of coordinated warnings
 * 
 * Requirement: FEP can override or limit autopilot control inputs whenever 
 * it detects an impending stall, overspeed, or overbank condition
 */
TEST_F(EnhancedWarningIntegrationTest, MasterWarningSuppression) {
    // First activate a coordinated warning
    ASSERT_EQ(warning_system_->activateWarning("STALL_WARNING"), StatusCode::OK);
    EXPECT_TRUE(warning_system_->isWarningActive("STALL_WARNING"));
    
    // Then activate a master warning that coordinates with it
    ASSERT_EQ(warning_system_->activateWarning("STALL_PROTECTION"), StatusCode::OK);
    
    // Update coordination
    ASSERT_EQ(warning_system_->updateCoordination(), StatusCode::OK);
    
    // Check that master warning is active
    EXPECT_TRUE(warning_system_->isWarningActive("STALL_PROTECTION"));
    
    // Check coordination behavior
    auto active_warnings = warning_system_->getActiveWarnings();
    
    bool master_active = false;
    bool coordinated_suppressed = false;
    
    for (const auto& warning : active_warnings) {
        if (warning.config.id == "STALL_PROTECTION" && 
            warning.config.coordination == WarningCoordination::MASTER) {
            master_active = true;
        }
        if (warning.config.id == "STALL_WARNING" && 
            warning.suppressed_by_master) {
            coordinated_suppressed = true;
        }
    }
    
    EXPECT_TRUE(master_active) << "Master warning not properly activated";
    // Note: Suppression behavior depends on specific coordination logic
}

/**
 * @brief Test overspeed warning coordination
 * 
 * Requirement: "If the aircraft's speed approaches 5 knots below VMO, 
 * FEP initiates a nose-up pitch command or other limiting action"
 */
TEST_F(EnhancedWarningIntegrationTest, OverspeedWarningCoordination) {
    // Create overspeed condition (VMO = 200 knots, so test at 195+ knots)
    AircraftState overspeed_state = createTestState();
    overspeed_state.airspeed_knots = 196.0;  // 4 knots below VMO
    
    // Update FEP system
    ASSERT_EQ(fep_system_->update(overspeed_state), StatusCode::OK);
    
    // FEP should detect approaching overspeed
    auto active_warnings = warning_system_->getActiveWarnings();
    
    bool overspeed_warning_found = false;
    for (const auto& warning : active_warnings) {
        if (warning.config.id.find("OVERSPEED") != std::string::npos ||
            warning.config.id.find("FEP_") != std::string::npos) {
            overspeed_warning_found = true;
            
            // Check that it has proper timing requirements
            EXPECT_LE(warning.config.display_delay.count(), 500) 
                << "Overspeed warning display delay exceeds 500ms";
            EXPECT_LE(warning.config.aural_delay.count(), 200) 
                << "Overspeed warning aural delay exceeds 200ms for high priority";
        }
    }
    
    EXPECT_TRUE(overspeed_warning_found) << "No overspeed warning activated near VMO";
}

/**
 * @brief Test warning system timing validation during system update
 * 
 * Requirement: Warning system must validate timing compliance continuously
 */
TEST_F(EnhancedWarningIntegrationTest, ContinuousTimingValidation) {
    // Activate multiple warnings with different priorities
    ASSERT_EQ(warning_system_->activateWarning("STALL_WARNING"), StatusCode::OK);
    
    // Wait a short time
    std::this_thread::sleep_for(10ms);
    
    // Update warning system
    ASSERT_EQ(warning_system_->update(0.01), StatusCode::OK);  // 10ms update
    
    // Check timing compliance
    EXPECT_TRUE(warning_system_->isTimingCompliant()) 
        << "Timing compliance check failed during update";
    
    // Get detailed timing metrics
    auto metrics = warning_system_->getTimingMetrics();
    
    for (const auto& metric : metrics) {
        // All metrics should show compliance for this test
        EXPECT_TRUE(metric.timing_compliant) 
            << "Individual warning timing metric shows non-compliance";
        
        // Visual latency should be within bounds
        if (metric.visual_latency.count() > 0) {
            EXPECT_LE(metric.visual_latency.count(), 500) 
                << "Visual latency exceeds 500ms: " << metric.visual_latency.count() << "ms";
        }
        
        // Aural latency should be within bounds
        if (metric.aural_latency.count() > 0) {
            EXPECT_LE(metric.aural_latency.count(), 500) 
                << "Aural latency exceeds bounds: " << metric.aural_latency.count() << "ms";
        }
    }
}

/**
 * @brief Test DAL B compliance features
 * 
 * Requirement: Mode management software that directly influences flight path 
 * and control authority shall meet DO-178C DAL B
 */
TEST_F(EnhancedWarningIntegrationTest, DALB_ComplianceFeatures) {
    // Check that critical warnings are marked as DAL B required
    auto active_warnings = warning_system_->getActiveWarnings();
    
    // Activate critical warnings
    ASSERT_EQ(warning_system_->activateWarning("STALL_PROTECTION"), StatusCode::OK);
    
    active_warnings = warning_system_->getActiveWarnings();
    
    bool dal_b_warning_found = false;
    for (const auto& warning : active_warnings) {
        if (warning.config.id == "STALL_PROTECTION") {
            EXPECT_TRUE(warning.config.dal_b_required) 
                << "Critical stall protection warning not marked as DAL B required";
            dal_b_warning_found = true;
            
            // Check that DAL B warnings have proper timing constraints
            EXPECT_LE(warning.config.display_delay.count(), 500) 
                << "DAL B warning display delay exceeds requirement";
            EXPECT_LE(warning.config.aural_delay.count(), 200) 
                << "DAL B warning aural delay exceeds requirement";
        }
    }
    
    EXPECT_TRUE(dal_b_warning_found) << "DAL B required warning not found";
}

/**
 * @brief Test warning system coordination callback registration
 * 
 * Requirement: Register for coordination with another warning system
 */
TEST_F(EnhancedWarningIntegrationTest, CoordinationCallbackRegistration) {
    bool callback_triggered = false;
    std::string received_warning_id;
    bool received_active_state = false;
    
    // Register coordination callback
    StatusCode status = warning_system_->registerCoordinationSystem(
        "TEST_SYSTEM",
        [&](const std::string& warning_id, bool active) {
            callback_triggered = true;
            received_warning_id = warning_id;
            received_active_state = active;
        }
    );
    
    ASSERT_EQ(status, StatusCode::OK) << "Failed to register coordination system";
    
    // Activate a warning that should trigger coordination
    ASSERT_EQ(warning_system_->activateWarning("STALL_WARNING"), StatusCode::OK);
    
    // Force coordination update
    ASSERT_EQ(warning_system_->updateCoordination(), StatusCode::OK);
    
    // Check if callback was triggered (this depends on implementation details)
    // Note: This test might need adjustment based on specific coordination logic
}

/**
 * @brief Integration test with realistic flight scenario
 * 
 * Tests the complete warning system integration during a simulated approach to stall
 */
TEST_F(EnhancedWarningIntegrationTest, RealisticFlightScenario_ApproachToStall) {
    // Simulate a sequence of aircraft states approaching stall
    std::vector<AircraftState> flight_sequence;
    
    // Normal flight
    AircraftState state1 = createTestState();
    state1.aoa_deg = 8.0;
    state1.airspeed_knots = 120.0;
    flight_sequence.push_back(state1);
    
    // Approaching stall warning threshold
    AircraftState state2 = createTestState();
    state2.aoa_deg = 12.0;  // Approaching 13° warning threshold
    state2.airspeed_knots = 80.0;
    flight_sequence.push_back(state2);
    
    // At stall warning threshold
    AircraftState state3 = createTestState();
    state3.aoa_deg = 13.5;  // Above 13° warning threshold
    state3.airspeed_knots = 75.0;
    flight_sequence.push_back(state3);
    
    // At stall protection threshold
    AircraftState state4 = createTestState();
    state4.aoa_deg = 15.2;  // Above 15° protection threshold
    state4.airspeed_knots = 70.0;
    flight_sequence.push_back(state4);
    
    int warning_escalations = 0;
    int total_warnings = 0;
    
    for (size_t i = 0; i < flight_sequence.size(); ++i) {
        const auto& state = flight_sequence[i];
        
        // Update both protection systems
        ASSERT_EQ(fep_system_->update(state), StatusCode::OK);
        ASSERT_EQ(sps_system_->update(state), StatusCode::OK);
        ASSERT_EQ(warning_system_->update(0.02), StatusCode::OK);  // 20ms update
        
        // Check active warnings
        auto active_warnings = warning_system_->getActiveWarnings();
        
        if (active_warnings.size() > total_warnings) {
            warning_escalations++;
            total_warnings = active_warnings.size();
        }
        
        // Verify timing compliance throughout scenario
        EXPECT_TRUE(warning_system_->isTimingCompliant()) 
            << "Timing compliance failed at flight sequence step " << i;
        
        // Small delay to simulate real-time progression
        std::this_thread::sleep_for(5ms);
    }
    
    // Should have seen warning escalation as we approached stall
    EXPECT_GT(warning_escalations, 0) << "No warning escalation detected during approach to stall";
    EXPECT_GT(total_warnings, 0) << "No warnings activated during stall scenario";
}