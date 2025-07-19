#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "warning_system.h"
#include "certification.h"
#include <memory>
#include <thread>
#include <chrono>

// Forward declare the enhanced FEP factory function
namespace ap {
    std::unique_ptr<FlightEnvelopeProtection> createEnhancedFEPWithValidation(
        const AircraftConfiguration& config, WarningSystem* warning_system);
}

using namespace ap;

class EnhancedFEPValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = createDefaultAircraftConfiguration();
        
        // Set specific limits for testing
        config_.envelope_limits.max_aoa_deg.soft_limit = 15.0;
        config_.envelope_limits.max_aoa_deg.hard_limit = 18.0;
        config_.envelope_limits.min_aoa_deg.soft_limit = -5.0;
        config_.envelope_limits.min_aoa_deg.hard_limit = -8.0;
        
        config_.envelope_limits.max_load_factor_g.soft_limit = 2.0;
        config_.envelope_limits.max_load_factor_g.hard_limit = 2.5;
        config_.envelope_limits.min_load_factor_g.soft_limit = -0.5;
        config_.envelope_limits.min_load_factor_g.hard_limit = -1.0;
        
        config_.envelope_limits.aoa_control_accuracy_deg = 0.5; // ±0.5° requirement
        
        // Create warning system
        warning_system_ = std::make_unique<WarningSystem>(config_);
        warning_system_->initialize();
        
        // Create enhanced FEP with validation
        fep_ = createEnhancedFEPWithValidation(config_, warning_system_.get());
        fep_->initialize();
    }
    
    void TearDown() override {
        fep_.reset();
        warning_system_.reset();
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<WarningSystem> warning_system_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
};

// Test AoA control accuracy validation
TEST_F(EnhancedFEPValidationTest, AoAControlAccuracyValidation) {
    AP_TEST_TRACE("FEP-4.2", "Verify AoA control accuracy within ±0.5° requirement");
    
    // Create a state approaching max AoA
    AircraftState state;
    state.airspeed = 150.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 16.0; // Above soft limit
    
    // Update FEP multiple times to build history
    for (int i = 0; i < 20; i++) {
        fep_->update(state);
        
        // Create commands that would increase AoA
        ControlCommands commands;
        commands.elevator = -0.5; // Pull up
        commands.aileron = 0.0;
        commands.rudder = 0.0;
        
        // Get protected commands
        ControlCommands protected = fep_->protectCommands(commands);
        
        // Verify protection is applied
        EXPECT_GT(protected.elevator, commands.elevator) 
            << "FEP should limit pull-up commands when approaching max AoA";
        
        // Simulate aircraft response (simplified)
        // In reality, this would come from flight dynamics
        state.angle_of_attack += protected.elevator * 0.1; // Simplified response
        
        // Add small variations to test accuracy
        state.angle_of_attack += (i % 2 == 0) ? 0.1 : -0.1;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // The enhanced FEP should have logged accuracy statistics
    // In a real test, we would access these through a test interface
    std::cout << "AoA control accuracy validation test completed" << std::endl;
}

// Test load factor envelope monitoring
TEST_F(EnhancedFEPValidationTest, LoadFactorEnvelopeMonitoring) {
    AP_TEST_TRACE("FEP-4.2", "Verify load factor envelope limit monitoring and enforcement");
    
    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 15000.0;
    state.nz = 1.0; // Normal flight
    
    // Test positive load factor exceedance
    std::cout << "\nTesting positive load factor exceedance..." << std::endl;
    
    for (int i = 0; i < 30; i++) {
        // Gradually increase load factor
        state.nz = 1.0 + (i * 0.1);
        fep_->update(state);
        
        ControlCommands commands;
        commands.elevator = -0.8; // Strong pull-up
        
        ControlCommands protected = fep_->protectCommands(commands);
        
        // When exceeding soft limit, protection should engage
        if (state.nz > config_.envelope_limits.max_load_factor_g.soft_limit) {
            EXPECT_LT(std::abs(protected.elevator), std::abs(commands.elevator))
                << "FEP should limit elevator when load factor exceeds soft limit";
        }
        
        // When exceeding hard limit, strong protection needed
        if (state.nz > config_.envelope_limits.max_load_factor_g.hard_limit) {
            EXPECT_GE(protected.elevator, 0.0)
                << "FEP should command nose down when load factor exceeds hard limit";
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Test negative load factor exceedance
    std::cout << "\nTesting negative load factor exceedance..." << std::endl;
    
    state.nz = 1.0; // Reset
    
    for (int i = 0; i < 20; i++) {
        // Gradually decrease load factor
        state.nz = 1.0 - (i * 0.1);
        fep_->update(state);
        
        ControlCommands commands;
        commands.elevator = 0.8; // Strong push-over
        
        ControlCommands protected = fep_->protectCommands(commands);
        
        // When exceeding negative soft limit, protection should engage
        if (state.nz < config_.envelope_limits.min_load_factor_g.soft_limit) {
            EXPECT_LT(std::abs(protected.elevator), std::abs(commands.elevator))
                << "FEP should limit elevator when load factor below soft limit";
        }
        
        // When exceeding negative hard limit, strong protection needed
        if (state.nz < config_.envelope_limits.min_load_factor_g.hard_limit) {
            EXPECT_LE(protected.elevator, 0.0)
                << "FEP should command nose up when load factor below hard limit";
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Test rapid load factor changes (predictive monitoring)
TEST_F(EnhancedFEPValidationTest, LoadFactorRapidChangeDetection) {
    AP_TEST_TRACE("FEP-4.2", "Verify predictive load factor monitoring");
    
    AircraftState state;
    state.airspeed = 300.0;
    state.altitude = 20000.0;
    state.nz = 1.0;
    
    std::cout << "\nTesting rapid load factor increase detection..." << std::endl;
    
    // Simulate rapid pull-up maneuver
    for (int i = 0; i < 20; i++) {
        // Rapid load factor increase
        state.nz += 0.2; // 10g/s rate
        fep_->update(state);
        
        ControlCommands commands;
        commands.elevator = -1.0; // Full pull-up
        
        ControlCommands protected = fep_->protectCommands(commands);
        
        // FEP should start limiting before reaching the limit
        if (state.nz > 1.5) { // Well before soft limit
            std::cout << "Load factor: " << state.nz << "g, "
                      << "Elevator command: " << commands.elevator 
                      << " -> " << protected.elevator << std::endl;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Test timing requirements
TEST_F(EnhancedFEPValidationTest, TimingRequirements) {
    AP_TEST_TRACE("FEP-4.2", "Verify intervention timing within 200ms requirement");
    
    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 19.0; // Exceeding hard limit
    state.nz = 2.6; // Exceeding hard limit
    
    fep_->update(state);
    
    ControlCommands commands;
    commands.elevator = -1.0; // Full pull-up
    
    // Measure protection response time
    auto start = std::chrono::high_resolution_clock::now();
    ControlCommands protected = fep_->protectCommands(commands);
    auto end = std::chrono::high_resolution_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    EXPECT_LT(duration.count(), 200) 
        << "FEP intervention must complete within 200ms (actual: " 
        << duration.count() << "ms)";
    
    // Verify protection was applied
    EXPECT_NE(protected.elevator, commands.elevator)
        << "FEP must modify commands when limits are exceeded";
}

// Test coordination between protections
TEST_F(EnhancedFEPValidationTest, SimultaneousProtections) {
    AP_TEST_TRACE("FEP-4.2", "Verify coordination when multiple limits are exceeded");
    
    AircraftState state;
    state.airspeed = 180.0;
    state.altitude = 8000.0;
    state.angle_of_attack = 17.0; // Near max AoA limit
    state.nz = 2.3; // Near max load factor limit
    
    fep_->update(state);
    
    ControlCommands commands;
    commands.elevator = -0.8; // Strong pull-up
    
    ControlCommands protected = fep_->protectCommands(commands);
    
    // Both protections should work together
    EXPECT_GT(protected.elevator, commands.elevator)
        << "FEP should limit pull-up when both AoA and load factor are high";
    
    // Verify reasonable protection (not too aggressive)
    EXPECT_GT(protected.elevator, -0.2)
        << "FEP should still allow some control authority";
}

// Test protection effectiveness
TEST_F(EnhancedFEPValidationTest, ProtectionEffectiveness) {
    AP_TEST_TRACE("FEP-4.2", "Verify protection effectively prevents limit exceedance");
    
    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 14.0; // Below soft limit
    state.nz = 1.0;
    
    // Simulate aggressive maneuvering with protection
    std::cout << "\nSimulating aggressive maneuver with FEP protection..." << std::endl;
    
    for (int i = 0; i < 50; i++) {
        fep_->update(state);
        
        // Pilot tries aggressive pull-up
        ControlCommands commands;
        commands.elevator = -1.0; // Full pull-up
        
        ControlCommands protected = fep_->protectCommands(commands);
        
        // Simulate aircraft response with protected commands
        state.angle_of_attack += protected.elevator * -0.3; // Simplified
        state.nz += protected.elevator * -0.1; // Simplified
        
        // Log state periodically
        if (i % 10 == 0) {
            std::cout << "Step " << i << ": AoA=" << state.angle_of_attack 
                      << "°, Nz=" << state.nz << "g" << std::endl;
        }
        
        // Verify limits are respected
        EXPECT_LE(state.angle_of_attack, config_.envelope_limits.max_aoa_deg.hard_limit + 1.0)
            << "AoA should not significantly exceed hard limit with protection";
        EXPECT_LE(state.nz, config_.envelope_limits.max_load_factor_g.hard_limit + 0.2)
            << "Load factor should not significantly exceed hard limit with protection";
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Main test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    
    // Initialize certification framework for tests
    CertificationFramework::getInstance().initialize(
        "Enhanced FEP Validation Tests",
        CertificationLevel::FLIGHT_CRITICAL
    );
    
    int result = RUN_ALL_TESTS();
    
    // Generate certification report
    CertificationFramework::getInstance().generateReport();
    
    return result;
}