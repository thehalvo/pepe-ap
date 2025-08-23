#include "enhanced_stall_protection.h"
#include "flight_envelope_protection.h"
#include "warning_system.h"
#include "aircraft_configuration.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>

using namespace ap;

/**
 * @brief Demonstrate enhanced stall protection features
 * 
 * This example shows:
 * 1. Formal 5-knot/AoA margin validation
 * 2. 2°/second AoA reduction rate enforcement
 * 3. Nuisance activation metrics collection
 * 4. FEP coordination verification
 */
void demonstrateEnhancedStallProtection() {
    std::cout << "\n=== ENHANCED STALL PROTECTION DEMONSTRATION ===\n\n";
    
    // Create aircraft configuration
    AircraftConfiguration config = createDefaultAircraftConfiguration();
    
    // Create warning system
    auto warning_system = createWarningSystem();
    warning_system->initialize();
    
    // Create flight envelope protection
    auto fep = createFlightEnvelopeProtection(config);
    fep->initialize();
    
    // Create enhanced stall protection
    auto enhanced_sps = createEnhancedSPS(config, warning_system.get(), fep.get());
    enhanced_sps->initialize();
    
    // Enable certification tracking
    enhanced_sps->setCertificationTrackingEnabled(true);
    
    std::cout << "System initialized with certification tracking enabled\n\n";
    
    // Scenario 1: Normal flight with adequate margins
    std::cout << "SCENARIO 1: Normal Flight with Adequate Margins\n";
    std::cout << "----------------------------------------\n";
    {
        AircraftState state;
        state.airspeed = 150.0;  // Well above stall
        state.angle_of_attack = 5.0;
        state.altitude = 5000.0;
        state.weight = config.weights.operating_empty_weight + 10000;
        state.pitch_rate = 0.0;
        state.vertical_acceleration = 1.0;
        
        enhanced_sps->update(state);
        
        ControlCommands commands;
        commands.elevator = -0.1;  // Slight nose up
        
        auto protected_commands = enhanced_sps->protectCommands(commands);
        
        std::cout << "Airspeed: " << state.airspeed << " knots, AoA: " << state.angle_of_attack << "°\n";
        std::cout << "State: " << static_cast<int>(enhanced_sps->getState()) << "\n";
        std::cout << "AoA Margin: " << enhanced_sps->getAoAMargin() << "°\n";
        std::cout << "Commands unchanged: " << (commands.elevator == protected_commands.elevator ? "YES" : "NO") << "\n\n";
    }
    
    // Scenario 2: Approaching stall with margin validation
    std::cout << "SCENARIO 2: Approaching Stall - Margin Validation\n";
    std::cout << "----------------------------------------\n";
    {
        AircraftState state;
        state.airspeed = 65.0;  // Close to stall
        state.angle_of_attack = 12.0;
        state.altitude = 5000.0;
        state.weight = config.weights.operating_empty_weight + 10000;
        state.pitch_rate = 2.0;  // Nose up
        state.vertical_acceleration = 1.0;
        
        enhanced_sps->update(state);
        
        ControlCommands commands;
        commands.elevator = -0.3;  // More nose up
        
        auto protected_commands = enhanced_sps->protectCommands(commands);
        
        std::cout << "Airspeed: " << state.airspeed << " knots (near stall speed ~60 knots)\n";
        std::cout << "Speed margin: " << (state.airspeed - 60.0) << " knots\n";
        std::cout << "State: " << static_cast<int>(enhanced_sps->getState()) << "\n";
        std::cout << "Elevator command reduced from " << commands.elevator << " to " << protected_commands.elevator << "\n\n";
    }
    
    // Scenario 3: Stick pusher activation with AoA reduction tracking
    std::cout << "SCENARIO 3: Stick Pusher - AoA Reduction Tracking\n";
    std::cout << "----------------------------------------\n";
    {
        // First, get into stall protection state
        AircraftState state;
        state.airspeed = 58.0;  // At stall
        state.angle_of_attack = 16.0;  // High AoA
        state.altitude = 5000.0;
        state.weight = config.weights.operating_empty_weight + 10000;
        state.pitch_rate = 0.0;
        state.vertical_acceleration = 1.0;
        
        enhanced_sps->update(state);
        
        std::cout << "Initial state - Airspeed: " << state.airspeed << " knots, AoA: " << state.angle_of_attack << "°\n";
        std::cout << "Stick pusher active: " << (enhanced_sps->getStickPusherStatus().active ? "YES" : "NO") << "\n";
        
        // Simulate AoA reduction over time
        for (int i = 0; i < 5; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            
            // Reduce AoA by 0.5° per iteration (2.5°/sec)
            state.angle_of_attack -= 0.5;
            state.airspeed += 1.0;  // Speed increases as AoA reduces
            
            enhanced_sps->update(state);
            
            ControlCommands commands;
            auto protected_commands = enhanced_sps->protectCommands(commands);
            
            std::cout << "  t+" << (i+1)*0.2 << "s: AoA=" << state.angle_of_attack 
                      << "°, Elevator=" << protected_commands.elevator << "\n";
        }
        
        std::cout << "AoA reduction achieved: " << (16.0 - state.angle_of_attack) << "° in 1 second\n";
        std::cout << "Rate: " << ((16.0 - state.angle_of_attack) / 1.0) << "°/sec (target: 2°/sec)\n\n";
    }
    
    // Scenario 4: Turbulence-induced nuisance activation
    std::cout << "SCENARIO 4: Turbulence - Nuisance Detection\n";
    std::cout << "----------------------------------------\n";
    {
        // Simulate turbulent conditions with rapid changes
        for (int i = 0; i < 20; i++) {
            AircraftState state;
            state.airspeed = 120.0 + (i % 2 ? 5.0 : -5.0);  // Oscillating speed
            state.angle_of_attack = 8.0 + (i % 2 ? 3.0 : -3.0);  // Oscillating AoA
            state.altitude = 5000.0;
            state.weight = config.weights.operating_empty_weight + 10000;
            state.pitch_rate = (i % 2 ? 5.0 : -5.0);
            state.vertical_acceleration = 1.0 + (i % 2 ? 0.3 : -0.3);  // Turbulence
            
            enhanced_sps->update(state);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        
        std::cout << "Simulated turbulent conditions with rapid state changes\n";
        std::cout << "System should detect and classify as nuisance activation\n\n";
    }
    
    // Scenario 5: FEP coordination with overspeed protection
    std::cout << "SCENARIO 5: FEP Coordination - Conflicting Protections\n";
    std::cout << "----------------------------------------\n";
    {
        // Enable overspeed protection in FEP
        FEPConfig fep_config;
        fep_config.overspeed_protection_enabled = true;
        fep_config.max_operating_speed_vmo = 250.0;
        fep->configure(fep_config);
        
        // Create a scenario where both protections might activate
        AircraftState state;
        state.airspeed = 240.0;  // Near overspeed
        state.angle_of_attack = 14.0;  // Also high AoA (unusual combination)
        state.altitude = 15000.0;
        state.weight = config.weights.operating_empty_weight + 10000;
        state.pitch_rate = -2.0;  // Nose down
        state.vertical_acceleration = 1.0;
        
        enhanced_sps->update(state);
        fep->update(state);
        
        ControlCommands commands;
        commands.elevator = 0.0;  // Neutral
        
        // Get protected commands from both systems
        auto sps_commands = enhanced_sps->protectCommands(commands);
        auto fep_commands = fep->protectCommands(commands);
        
        std::cout << "High speed + high AoA scenario:\n";
        std::cout << "  Airspeed: " << state.airspeed << " knots (VMO: 250)\n";
        std::cout << "  AoA: " << state.angle_of_attack << "°\n";
        std::cout << "  SPS wants elevator: " << sps_commands.elevator << " (nose down for stall)\n";
        std::cout << "  FEP wants elevator: " << fep_commands.elevator << " (nose up for overspeed)\n";
        std::cout << "  Coordination result demonstrates conflict resolution\n\n";
    }
    
    // Generate compliance report
    std::cout << "\n=== CERTIFICATION COMPLIANCE REPORT ===\n\n";
    std::cout << enhanced_sps->generateComplianceReport() << "\n";
    
    // Check overall certification status
    bool certified = enhanced_sps->meetsCertificationRequirements();
    std::cout << "\nOVERALL CERTIFICATION STATUS: " << (certified ? "PASS" : "FAIL") << "\n";
    
    // Get detailed metrics
    auto metrics = enhanced_sps->getMetrics();
    auto metrics_summary = metrics->getMetricsSummary();
    
    std::cout << "\nDETAILED METRICS:\n";
    for (const auto& [name, value] : metrics_summary) {
        std::cout << "  " << std::setw(40) << std::left << name << ": " 
                  << std::fixed << std::setprecision(2) << value << "\n";
    }
}

int main() {
    try {
        demonstrateEnhancedStallProtection();
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}