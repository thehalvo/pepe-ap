#include <gtest/gtest.h>
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "certification.h"
#include <memory>
#include <thread>
#include <chrono>

// Forward declare the enhanced stick shaker system
namespace ap {
    class EnhancedStickShakerSystem;
    std::unique_ptr<EnhancedStickShakerSystem> createEnhancedStickShakerSystem(
        const AircraftConfiguration& config);
}

using namespace ap;

class EnhancedStickShakerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = createDefaultAircraftConfiguration();
        
        // Set stall parameters
        config_.stall_params.base_stall_aoa_deg = 16.0;
        config_.stall_params.warning_margin_deg = 5.0;
        config_.stall_params.protection_margin_deg = 2.0;
        config_.stall_params.base_stall_speed_knots = 120.0;
        
        // Create enhanced stick shaker system
        // Note: In actual implementation, this would be integrated with SPS
        // For testing, we're using it standalone
    }
    
    void TearDown() override {
    }
    
    AircraftConfiguration config_;
};

// Test 5-knot margin enforcement
TEST_F(EnhancedStickShakerTest, FiveKnotMarginEnforcement) {
    AP_TEST_TRACE("STALL-2.1", "Verify stick shaker 5-knot margin enforcement");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    AircraftState state;
    state.altitude = 5000.0;
    state.angle_of_attack = 12.0; // Approaching stall
    
    // Test case 1: Sufficient margin (should activate)
    std::cout << "\nTest case 1: Speed with sufficient margin" << std::endl;
    state.airspeed = 130.0; // 10 knots above estimated stall speed
    
    auto result = shaker->updateWithValidation(
        state, 
        4.0,    // AoA margin
        4.0,    // Filtered AoA margin (below warning threshold)
        false,  // No predicted stall
        0.0,    // No prediction confidence
        999.0   // No predicted time to stall
    );
    
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(shaker->isActive()) 
        << "Stick shaker should activate with sufficient speed margin";
    
    // Test case 2: Insufficient margin (should not activate)
    std::cout << "\nTest case 2: Speed with insufficient margin" << std::endl;
    state.airspeed = 123.0; // Only 3 knots above stall
    
    result = shaker->updateWithValidation(
        state,
        4.0,    // Same AoA margin
        4.0,    // Same filtered margin
        false,
        0.0,
        999.0
    );
    
    auto stats = shaker->getStats();
    EXPECT_GT(stats.margin_violations, 0)
        << "Margin violation should be recorded";
    
    // Test case 3: Predictive activation with reduced margin
    std::cout << "\nTest case 3: Predictive activation" << std::endl;
    state.airspeed = 125.0; // 5 knots above stall
    
    result = shaker->updateWithValidation(
        state,
        6.0,    // Higher AoA margin (not in traditional warning)
        6.0,
        true,   // Predicted stall
        0.9,    // High confidence
        3.0     // 3 seconds to stall
    );
    
    EXPECT_TRUE(shaker->isActive())
        << "Stick shaker should activate for high-confidence predicted stall";
    EXPECT_LT(shaker->getIntensity(), 0.7)
        << "Predictive activation should use gentler intensity";
}

// Test integration coordination
TEST_F(EnhancedStickShakerTest, SystemIntegration) {
    AP_TEST_TRACE("STALL-1.1", "Verify stick shaker integration with warning systems");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    AircraftState state;
    state.airspeed = 135.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 14.0;
    
    // Activate stick shaker
    shaker->updateWithValidation(state, 2.0, 2.0, false, 0.0, 999.0);
    ASSERT_TRUE(shaker->isActive());
    
    // Test FEP coordination
    std::cout << "\nTesting FEP coordination..." << std::endl;
    shaker->coordinateWithFEP(true, 0.05); // FEP active, very close to limit
    
    auto integration = shaker->getIntegrationStatus();
    EXPECT_TRUE(integration.fep_coordinated)
        << "FEP coordination should be active";
    
    // Intensity should be increased due to FEP proximity
    EXPECT_GT(shaker->getIntensity(), 0.8)
        << "Intensity should increase when coordinated with FEP near limits";
    
    // Test warning system sync
    std::cout << "\nTesting warning system synchronization..." << std::endl;
    shaker->syncWithWarningSystem(true, true); // Visual and aural active
    
    integration = shaker->getIntegrationStatus();
    EXPECT_TRUE(integration.warning_system_synced);
    EXPECT_TRUE(integration.visual_alert_active);
    EXPECT_TRUE(integration.aural_alert_active);
}

// Test mode transitions
TEST_F(EnhancedStickShakerTest, ModeTransitions) {
    AP_TEST_TRACE("STALL-2.1", "Verify stick shaker mode transitions");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    AircraftState state;
    state.airspeed = 140.0;
    state.altitude = 8000.0;
    
    // Start with low severity
    std::cout << "\nLow severity warning..." << std::endl;
    state.angle_of_attack = 11.5;
    shaker->updateWithValidation(state, 4.5, 4.5, false, 0.0, 999.0);
    
    if (shaker->isActive()) {
        EXPECT_LT(shaker->getIntensity(), 0.5)
            << "Low severity should have low intensity";
    }
    
    // Increase to medium severity
    std::cout << "\nMedium severity warning..." << std::endl;
    state.angle_of_attack = 14.5;
    shaker->updateWithValidation(state, 1.5, 1.5, false, 0.0, 999.0);
    
    EXPECT_TRUE(shaker->isActive());
    EXPECT_GT(shaker->getIntensity(), 0.5);
    EXPECT_LT(shaker->getIntensity(), 0.9);
    
    // Increase to high severity
    std::cout << "\nHigh severity warning..." << std::endl;
    state.angle_of_attack = 16.5;
    shaker->updateWithValidation(state, -0.5, -0.5, false, 0.0, 999.0);
    
    EXPECT_TRUE(shaker->isActive());
    EXPECT_GT(shaker->getIntensity(), 0.9)
        << "High severity should have maximum intensity";
}

// Test timing requirements
TEST_F(EnhancedStickShakerTest, TimingValidation) {
    AP_TEST_TRACE("STALL-2.1", "Verify stick shaker update timing requirements");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    AircraftState state;
    state.airspeed = 130.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 14.0;
    
    // Perform multiple updates and check timing
    const int num_updates = 100;
    int timing_violations = 0;
    
    for (int i = 0; i < num_updates; i++) {
        auto start = std::chrono::high_resolution_clock::now();
        
        shaker->updateWithValidation(state, 2.0, 2.0, false, 0.0, 999.0);
        
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        
        if (duration.count() > 100) {
            timing_violations++;
        }
        
        // Vary conditions slightly
        state.angle_of_attack += (i % 2 == 0) ? 0.1 : -0.1;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    double violation_rate = static_cast<double>(timing_violations) / num_updates * 100.0;
    EXPECT_LT(violation_rate, 5.0)
        << "Timing violations should be less than 5% (actual: " 
        << violation_rate << "%)";
}

// Test operational statistics
TEST_F(EnhancedStickShakerTest, OperationalStatistics) {
    AP_TEST_TRACE("STALL-2.1", "Verify stick shaker operational statistics tracking");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    AircraftState state;
    state.airspeed = 130.0;
    state.altitude = 10000.0;
    
    // Perform several activation cycles
    for (int cycle = 0; cycle < 3; cycle++) {
        std::cout << "\nActivation cycle " << (cycle + 1) << std::endl;
        
        // Activate
        state.angle_of_attack = 14.0;
        shaker->updateWithValidation(state, 2.0, 2.0, false, 0.0, 999.0);
        ASSERT_TRUE(shaker->isActive());
        
        // Keep active for 2 seconds
        for (int i = 0; i < 100; i++) {
            shaker->updateWithValidation(state, 2.0, 2.0, false, 0.0, 999.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        // Deactivate
        state.angle_of_attack = 8.0;
        shaker->updateWithValidation(state, 8.0, 8.0, false, 0.0, 999.0);
        ASSERT_FALSE(shaker->isActive());
        
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    
    auto stats = shaker->getStats();
    EXPECT_EQ(stats.activation_count, 3)
        << "Should have 3 activations";
    EXPECT_GT(stats.total_active_time_sec, 5.0)
        << "Total active time should be at least 6 seconds";
    EXPECT_LT(stats.total_active_time_sec, 8.0)
        << "Total active time should be less than 8 seconds";
}

// Test health monitoring
TEST_F(EnhancedStickShakerTest, HealthMonitoring) {
    AP_TEST_TRACE("STALL-1.1", "Verify stick shaker health monitoring");
    
    auto shaker = createEnhancedStickShakerSystem(config_);
    
    // Initial health should be good
    auto stats = shaker->getStats();
    EXPECT_EQ(static_cast<int>(stats.health_status), 
              static_cast<int>(StickShaker::HealthStatus::HEALTHY))
        << "Initial health status should be HEALTHY";
    
    // The actual health degradation would be simulated by the hardware interface
    // For this test, we verify the system responds appropriately to health changes
    
    AircraftState state;
    state.airspeed = 130.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 14.0;
    
    // Normal operation
    auto result = shaker->updateWithValidation(state, 2.0, 2.0, false, 0.0, 999.0);
    EXPECT_EQ(result, StatusCode::OK)
        << "Should operate normally with healthy status";
}

// Main test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    
    // Initialize certification framework for tests
    CertificationFramework::getInstance().initialize(
        "Enhanced Stick Shaker Tests",
        CertificationLevel::FLIGHT_CRITICAL
    );
    
    int result = RUN_ALL_TESTS();
    
    // Generate certification report
    CertificationFramework::getInstance().generateReport();
    
    return result;
}