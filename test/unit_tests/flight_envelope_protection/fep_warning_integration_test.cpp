#include "flight_envelope_protection.h"
#include "enhanced_fep_with_metrics.h"
#include "warning_system.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <optional>
#include <mutex>
#include <algorithm>

namespace ap {
namespace test {

/**
 * @brief Test class for Flight Envelope Protection warning integration
 * 
 * Tests the visual/aural warning integration for envelope violations
 * as required by DO-178C Section 4.1 (alerts via visual or aural warnings).
 */
class FEPWarningIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_.name = "Test Aircraft";
        aircraft_config_.mtow_kg = 50000.0;
        aircraft_config_.wing_area_m2 = 100.0;
        
        // Create warning system
        warning_system_ = createWarningSystem();
        ASSERT_TRUE(warning_system_ != nullptr);
        
        // Initialize warning system
        StatusCode status = warning_system_->initialize();
        ASSERT_EQ(status, StatusCode::OK);
        
        // Create enhanced FEP with warning integration
        enhanced_fep_ = createEnhancedFEPWithMetrics(aircraft_config_, warning_system_.get());
        ASSERT_TRUE(enhanced_fep_ != nullptr);
        
        // Initialize FEP
        status = enhanced_fep_->initialize();
        ASSERT_EQ(status, StatusCode::OK);
        
        // Register warning callback to track warning activations
        warning_callback_id_ = warning_system_->registerWarningCallback(
            [this](const ActiveWarning& warning) {
                std::lock_guard<std::mutex> lock(callback_mutex_);
                activated_warnings_.push_back(warning);
            },
            WarningPriority::LOW  // Capture all warnings
        );
    }
    
    void TearDown() override {
        if (warning_callback_id_ >= 0) {
            warning_system_->unregisterWarningCallback(warning_callback_id_);
        }
        enhanced_fep_.reset();
        warning_system_.reset();
    }
    
    // Helper to create normal aircraft state
    AircraftState createNormalAircraftState() {
        AircraftState state;
        state.airspeed = aircraft_config_.envelope_limits.max_speed_knots.soft_limit - 10.0;
        state.altitude = 10000.0;      // Normal cruise altitude
        state.attitude.pitch = 2.5;    // Slight nose up
        state.attitude.roll = 0.0;     // Wings level
        state.attitude.yaw = 45.0;     // Heading northeast
        state.angle_of_attack = 2.0;   // Normal AoA
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.nx = 0.0;
        state.ny = 0.0;
        state.nz = 1.0;                // 1g normal load
        return state;
    }
    
    // Helper to create neutral control commands
    ControlCommands createNeutralCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }
    
    // Helper to wait for warning system updates and clear callback buffer
    void processWarningSystemUpdates() {
        // Allow warning system to process updates
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        
        std::lock_guard<std::mutex> lock(callback_mutex_);
        activated_warnings_.clear();
    }
    
    // Helper to count warnings of a specific type
    int countWarningsByPrefix(const std::string& prefix) const {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        int count = 0;
        for (const auto& warning : activated_warnings_) {
            if (warning.config.id.find(prefix) == 0) {
                count++;
            }
        }
        return count;
    }
    
    // Helper to check if a specific warning was activated
    bool wasWarningActivated(const std::string& warning_id) const {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        for (const auto& warning : activated_warnings_) {
            if (warning.config.id == warning_id && warning.state == WarningState::ACTIVE) {
                return true;
            }
        }
        return false;
    }
    
    // Helper to get warning with specific ID
    std::optional<ActiveWarning> getWarning(const std::string& warning_id) const {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        for (const auto& warning : activated_warnings_) {
            if (warning.config.id == warning_id) {
                return warning;
            }
        }
        return std::nullopt;
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<WarningSystem> warning_system_;
    std::unique_ptr<EnhancedFEPWithMetrics> enhanced_fep_;
    int warning_callback_id_ = -1;
    mutable std::mutex callback_mutex_;
    std::vector<ActiveWarning> activated_warnings_;
};

// Test warning system initialization and FEP integration
TEST_F(FEPWarningIntegrationTest, InitializationAndRegistration) {
    // Check that the warning system is properly initialized
    EXPECT_TRUE(warning_system_->isTimingCompliant());
    
    // Process any initialization warnings
    processWarningSystemUpdates();
    
    // Check that all expected FEP warnings are registered by testing activation
    auto normal_state = createNormalAircraftState();
    auto neutral_commands = createNeutralCommands();
    
    // Test that no warnings are active initially
    EXPECT_FALSE(enhanced_fep_->isProtectionActive());
    
    auto active_warnings = warning_system_->getActiveWarnings();
    EXPECT_EQ(active_warnings.size(), 0);
}

// Test visual warning integration for maximum airspeed violation
TEST_F(FEPWarningIntegrationTest, MaximumAirspeedVisualWarning) {
    AP_REQUIREMENT_TRACE("FEP-4.1", "Test visual warning for envelope violations");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Create state that exceeds maximum airspeed
    AircraftState state = createNormalAircraftState();
    state.airspeed = aircraft_config_.envelope_limits.max_speed_knots.hard_limit + 10.0;
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Update FEP state - this should trigger warning activation
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Apply protection to confirm envelope violation detection
    ControlCommands commands = createNeutralCommands();
    ControlCommands protected_commands = enhanced_fep_->protectCommands(commands);
    
    auto detection_time = std::chrono::steady_clock::now() - start_time;
    double detectionTimeMs = std::chrono::duration<double, std::milli>(detection_time).count();
    
    // Verify timing requirement: detection and warning activation within 200ms (FEP-2.1)
    EXPECT_LT(detectionTimeMs, 200.0) << "Warning activation exceeded 200ms requirement";
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that maximum speed warning was activated
    EXPECT_TRUE(wasWarningActivated("FEP_MAX_SPEED"));
    
    // Verify warning properties
    auto warning = getWarning("FEP_MAX_SPEED");
    ASSERT_TRUE(warning.has_value());
    
    EXPECT_EQ(warning->config.type, WarningType::COMBINED);  // Both visual and aural
    EXPECT_EQ(warning->config.priority, WarningPriority::HIGH);
    EXPECT_EQ(warning->config.visual_color, "red");
    EXPECT_EQ(warning->config.source, Subsystem::ENVELOPE_PROTECTION);
    EXPECT_TRUE(warning->config.dal_b_required);
    
    // Verify timing compliance for visual warning
    EXPECT_TRUE(warning->timing.timing_compliant);
    EXPECT_LE(warning->timing.visual_latency.count(), 500);  // ≤500ms for visual
    EXPECT_LE(warning->timing.aural_latency.count(), 200);   // ≤200ms for high priority aural
}

// Test aural warning integration for angle of attack violation
TEST_F(FEPWarningIntegrationTest, MaximumAoAAuralWarning) {
    AP_REQUIREMENT_TRACE("FEP-4.1", "Test aural warning for envelope violations");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Create state that exceeds maximum AoA
    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 16.0;  // Above maximum limit (typically 15.0)
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Update FEP state - this should trigger warning activation
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Apply protection to confirm envelope violation detection
    ControlCommands commands = createNeutralCommands();
    commands.elevator = -0.3;  // Nose up command that would worsen AoA
    ControlCommands protected_commands = enhanced_fep_->protectCommands(commands);
    
    auto detection_time = std::chrono::steady_clock::now() - start_time;
    double detectionTimeMs = std::chrono::duration<double, std::milli>(detection_time).count();
    
    // Verify timing requirement: detection and warning activation within 200ms
    EXPECT_LT(detectionTimeMs, 200.0) << "Warning activation exceeded 200ms requirement";
    
    // Verify protection was applied
    EXPECT_GT(protected_commands.elevator, commands.elevator);  // Nose down protection
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that maximum AoA warning was activated
    EXPECT_TRUE(wasWarningActivated("FEP_MAX_AOA"));
    
    // Verify warning properties specific to AoA warnings
    auto warning = getWarning("FEP_MAX_AOA");
    ASSERT_TRUE(warning.has_value());
    
    EXPECT_EQ(warning->config.type, WarningType::COMBINED);  // Both visual and aural
    EXPECT_EQ(warning->config.priority, WarningPriority::HIGH);  // AoA is always high priority
    EXPECT_EQ(warning->config.coordination, WarningCoordination::MASTER);  // AoA warnings take precedence
    EXPECT_EQ(warning->config.aural_frequency_hz, 1200);  // High frequency for urgency
    EXPECT_EQ(warning->config.aural_intensity, 1.0);  // Maximum intensity
    
    // Verify timing compliance for aural warning
    EXPECT_TRUE(warning->timing.timing_compliant);
    EXPECT_LE(warning->timing.aural_latency.count(), 200);  // ≤200ms for high priority aural
}

// Test warning coordination between different envelope violations
TEST_F(FEPWarningIntegrationTest, WarningCoordination) {
    AP_REQUIREMENT_TRACE("FEP-4.1", "Test coordination between multiple envelope warnings");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Create state that violates both AoA and bank angle limits
    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 16.0;     // Above AoA limit (master warning)
    state.attitude.roll = 50.0;       // Above bank angle limit (slave warning)
    
    // Update FEP state
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Both warnings should be activated
    EXPECT_TRUE(wasWarningActivated("FEP_MAX_AOA"));
    EXPECT_TRUE(wasWarningActivated("FEP_MAX_BANK"));
    
    // Verify coordination: AoA warning is master, bank warning is slave
    auto aoa_warning = getWarning("FEP_MAX_AOA");
    auto bank_warning = getWarning("FEP_MAX_BANK");
    
    ASSERT_TRUE(aoa_warning.has_value());
    ASSERT_TRUE(bank_warning.has_value());
    
    EXPECT_EQ(aoa_warning->config.coordination, WarningCoordination::MASTER);
    EXPECT_EQ(bank_warning->config.coordination, WarningCoordination::SLAVE);
    
    // Bank warning should coordinate with AoA warnings
    auto coordinates_with = bank_warning->config.coordinates_with;
    EXPECT_TRUE(std::find(coordinates_with.begin(), coordinates_with.end(), "FEP_MAX_AOA") 
                != coordinates_with.end());
}

// Test warning deactivation when envelope violation clears
TEST_F(FEPWarningIntegrationTest, WarningDeactivation) {
    AP_REQUIREMENT_TRACE("FEP-4.1", "Test warning deactivation when envelope violation clears");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Create state that exceeds minimum airspeed
    AircraftState state = createNormalAircraftState();
    state.airspeed = 75.0;  // Below minimum limit
    
    // Update FEP state - should activate warning
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Verify warning was activated
    EXPECT_TRUE(wasWarningActivated("FEP_MIN_SPEED"));
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_MIN_SPEED"));
    
    // Clear the callback buffer
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        activated_warnings_.clear();
    }
    
    // Now fix the airspeed violation
    state.airspeed = createNormalAircraftState().airspeed;
    
    // Update FEP state - should deactivate warning
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Verify warning was deactivated
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_MIN_SPEED"));
}

// Test warning timing compliance under various envelope violations
TEST_F(FEPWarningIntegrationTest, WarningTimingCompliance) {
    AP_REQUIREMENT_TRACE("FEP-2.1", "Test that all warnings meet DO-178C timing requirements");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Test multiple envelope violations for timing compliance
    std::vector<std::pair<std::string, std::function<AircraftState()>>> test_cases = {
        {"FEP_MAX_SPEED", [this]() {
            auto state = createNormalAircraftState();
            state.airspeed = aircraft_config_.envelope_limits.max_speed_knots.hard_limit + 10.0;
            return state;
        }},
        {"FEP_MIN_SPEED", [this]() {
            auto state = createNormalAircraftState();
            state.airspeed = 70.0;   // Underspeed
            return state;
        }},
        {"FEP_MAX_AOA", [this]() {
            auto state = createNormalAircraftState();
            state.angle_of_attack = 18.0;  // High AoA
            return state;
        }},
        {"FEP_MAX_BANK", [this]() {
            auto state = createNormalAircraftState();
            state.attitude.roll = 55.0;  // Excessive bank
            return state;
        }},
        {"FEP_MAX_G", [this]() {
            auto state = createNormalAircraftState();
            state.nz = 4.0;  // High G
            return state;
        }}
    };
    
    for (const auto& [warning_id, state_generator] : test_cases) {
        // Reset FEP to normal state first
        auto normal_state = createNormalAircraftState();
        enhanced_fep_->update(normal_state);
        processWarningSystemUpdates();
        
        // Create violation state and measure timing
        auto violation_state = state_generator();
        
        auto start_time = std::chrono::steady_clock::now();
        
        // Update FEP and apply protection
        EXPECT_EQ(enhanced_fep_->update(violation_state), StatusCode::OK);
        ControlCommands commands = createNeutralCommands();
        enhanced_fep_->protectCommands(commands);
        
        auto total_time = std::chrono::steady_clock::now() - start_time;
        double totalTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
        
        // Verify total response time is within 200ms requirement
        EXPECT_LT(totalTimeMs, 200.0) << "Warning " << warning_id 
                                      << " exceeded 200ms timing requirement: " 
                                      << totalTimeMs << "ms";
        
        // Process warning system updates
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Verify warning was activated and timing is compliant
        EXPECT_TRUE(wasWarningActivated(warning_id)) << "Warning " << warning_id << " was not activated";
        
        auto warning = getWarning(warning_id);
        if (warning.has_value()) {
            EXPECT_TRUE(warning->timing.timing_compliant) 
                << "Warning " << warning_id << " timing not compliant";
        }
    }
    
    // Verify overall warning system timing compliance
    EXPECT_TRUE(warning_system_->isTimingCompliant());
}

// Test warning system self-test integration
TEST_F(FEPWarningIntegrationTest, WarningSelfTest) {
    AP_REQUIREMENT_TRACE("FEP-3.1", "Test warning system self-test for DAL compliance");
    
    // Perform warning system self-test
    StatusCode status = warning_system_->selfTest();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify timing compliance after self-test
    EXPECT_TRUE(warning_system_->isTimingCompliant());
    
    // Verify no spurious warnings were generated during self-test
    auto active_warnings = warning_system_->getActiveWarnings();
    bool has_envelope_warnings = false;
    for (const auto& warning : active_warnings) {
        if (warning.config.id.find("FEP_") == 0) {
            has_envelope_warnings = true;
            break;
        }
    }
    EXPECT_FALSE(has_envelope_warnings) << "Self-test generated spurious envelope warnings";
}

// Test warning integration with multiple simultaneous violations
TEST_F(FEPWarningIntegrationTest, MultipleSimultaneousViolations) {
    AP_REQUIREMENT_TRACE("FEP-4.1", "Test handling of multiple simultaneous envelope violations");
    
    processWarningSystemUpdates();  // Clear any initial warnings
    
    // Create state that violates multiple limits simultaneously
    AircraftState state = createNormalAircraftState();
    state.airspeed = aircraft_config_.envelope_limits.max_speed_knots.hard_limit + 10.0;
    state.angle_of_attack = 17.0;    // High AoA
    state.attitude.roll = 60.0;      // Excessive bank
    state.nz = 3.5;                  // High G
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Update FEP state
    EXPECT_EQ(enhanced_fep_->update(state), StatusCode::OK);
    
    // Apply protection
    ControlCommands commands = createNeutralCommands();
    commands.elevator = -0.2;  // Nose up command
    commands.aileron = 0.3;    // More bank
    ControlCommands protected_commands = enhanced_fep_->protectCommands(commands);
    
    auto total_time = std::chrono::steady_clock::now() - start_time;
    double totalTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
    
    // Verify timing still meets requirement with multiple violations
    EXPECT_LT(totalTimeMs, 200.0) << "Multiple violations exceeded 200ms timing requirement";
    
    // Process warning system updates
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Verify all expected warnings were activated
    std::vector<std::string> expected_warnings = {
        "FEP_MAX_SPEED", "FEP_MAX_AOA", "FEP_MAX_BANK", "FEP_MAX_G"
    };
    
    for (const auto& warning_id : expected_warnings) {
        EXPECT_TRUE(wasWarningActivated(warning_id)) << "Warning " << warning_id << " not activated";
    }
    
    // Verify protection was applied appropriately
    EXPECT_GT(protected_commands.elevator, 0.0);  // AoA recovery must survive overspeed protection.
    const auto applied = enhanced_fep_->getLastAppliedProtectionLimitMask();
    EXPECT_NE(applied & interventionLimitBit(LimitType::MAX_AOA), 0U);
    EXPECT_EQ(applied & interventionLimitBit(LimitType::MAX_SPEED), 0U);
    EXPECT_NE(protected_commands.aileron, commands.aileron);    // Bank protection
    
    // Verify master warning coordination (AoA should take precedence)
    auto aoa_warning = getWarning("FEP_MAX_AOA");
    ASSERT_TRUE(aoa_warning.has_value());
    EXPECT_EQ(aoa_warning->config.coordination, WarningCoordination::MASTER);
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
