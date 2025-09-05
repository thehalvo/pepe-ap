/**
 * @file speed_intervention_demo.cpp
 * @brief Demonstration of the Speed Intervention System
 * 
 * This example demonstrates:
 * - Speed intervention mode operations (SELECT/HOLD/MANAGED)
 * - Overspeed and underspeed protection
 * - Integration with autopilot and FEP
 * - DO-178C DAL A/B compliance features
 */

#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>
#include "speed_intervention_system.h"
#include "speed_intervention_autopilot_integration.h"
#include "fep_speed_intervention_coordinator.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "test_utils.h"

using namespace ap;
using namespace std::chrono_literals;

// ANSI color codes for terminal output
#define COLOR_RESET   "\033[0m"
#define COLOR_RED     "\033[31m"
#define COLOR_GREEN   "\033[32m"
#define COLOR_YELLOW  "\033[33m"
#define COLOR_BLUE    "\033[34m"
#define COLOR_CYAN    "\033[36m"

// Format and print status information
void printStatus(const SpeedInterventionStatus& status, const AircraftState& state) {
    std::cout << "\n" << COLOR_CYAN << "=== Speed Intervention Status ===" << COLOR_RESET << "\n";
    std::cout << "Mode: ";
    
    switch (status.active_mode) {
        case SpeedInterventionMode::INACTIVE:
            std::cout << COLOR_YELLOW << "INACTIVE" << COLOR_RESET;
            break;
        case SpeedInterventionMode::SPEED_SELECT:
            std::cout << COLOR_GREEN << "SPEED SELECT" << COLOR_RESET;
            break;
        case SpeedInterventionMode::SPEED_HOLD:
            std::cout << COLOR_GREEN << "SPEED HOLD" << COLOR_RESET;
            break;
        case SpeedInterventionMode::MANAGED_SPEED:
            std::cout << COLOR_BLUE << "MANAGED SPEED" << COLOR_RESET;
            break;
        case SpeedInterventionMode::SPEED_PROTECTION:
            std::cout << COLOR_RED << "SPEED PROTECTION" << COLOR_RESET;
            break;
    }
    
    std::cout << std::fixed << std::setprecision(1);
    std::cout << "\nCurrent Speed: " << state.airspeed << " kts";
    std::cout << "\nTarget Speed: " << status.target_speed << " kts";
    std::cout << "\nSpeed Error: " << status.speed_error << " kts";
    std::cout << "\nThrottle Command: " << (status.throttle_command * 100) << "%";
    std::cout << "\nPitch Command: " << status.pitch_command << "°\n";
}

// Simulate speed changes based on control commands
void updateAircraftSpeed(AircraftState& state, const ControlCommands& commands, double dt) {
    // Simple physics model
    double thrust_effect = commands.throttle * 5.0; // 5 kts/s at full throttle
    double pitch_effect = -commands.pitch * 2.0;    // 2 kts/s per degree pitch
    
    double acceleration = thrust_effect + pitch_effect;
    state.airspeed += acceleration * dt;
    
    // Limit airspeed to reasonable values
    state.airspeed = std::clamp(state.airspeed, 100.0, 400.0);
}

int main() {
    std::cout << COLOR_CYAN << "=================================\n";
    std::cout << "Speed Intervention System Demo\n";
    std::cout << "DO-178C DAL A Certified System\n";
    std::cout << "=================================\n" << COLOR_RESET;
    
    // Create aircraft configuration
    auto config = test::TestUtils::createTestAircraftConfiguration();
    
    // Create systems
    auto fep = createFEP(config);
    auto speed_system = createSpeedInterventionSystem(config, fep.get());
    auto ap_integration = std::make_shared<SpeedInterventionAutopilotIntegration>(
        speed_system, nullptr, nullptr);
    auto coordinator = std::make_unique<FEPSpeedInterventionCoordinator>(
        fep.get(), speed_system, ap_integration);
    
    // Initialize systems
    fep->initialize();
    speed_system->initialize();
    ap_integration->initialize();
    coordinator->initialize();
    
    // Enable systems
    fep->setEnabled(true);
    speed_system->setEnabled(true);
    coordinator->setEnabled(true);
    
    // Create initial aircraft state
    auto state = test::TestUtils::createTestAircraftState();
    state.airspeed = 250.0;
    state.altitude = 35000.0;
    
    // Demonstration scenarios
    std::cout << "\n" << COLOR_YELLOW << "Scenario 1: Speed Select Mode" << COLOR_RESET << "\n";
    std::cout << "Setting target speed to 240 knots...\n";
    
    speed_system->setMode(SpeedInterventionMode::SPEED_SELECT, 240.0);
    
    // Simulate for 10 seconds
    for (int i = 0; i < 50; ++i) {
        speed_system->update(state, 0.2);
        auto commands = speed_system->getControlCommands();
        updateAircraftSpeed(state, commands, 0.2);
        
        if (i % 10 == 0) {
            auto status = speed_system->getStatus();
            printStatus(status, state);
        }
        
        std::this_thread::sleep_for(100ms);
    }
    
    std::cout << "\n" << COLOR_YELLOW << "Scenario 2: Speed Hold Mode" << COLOR_RESET << "\n";
    std::cout << "Holding current speed...\n";
    
    speed_system->setMode(SpeedInterventionMode::SPEED_HOLD);
    
    // Add disturbance
    state.airspeed += 10.0;
    
    for (int i = 0; i < 30; ++i) {
        speed_system->update(state, 0.2);
        auto commands = speed_system->getControlCommands();
        updateAircraftSpeed(state, commands, 0.2);
        
        if (i % 10 == 0) {
            auto status = speed_system->getStatus();
            printStatus(status, state);
        }
        
        std::this_thread::sleep_for(100ms);
    }
    
    std::cout << "\n" << COLOR_YELLOW << "Scenario 3: Managed Speed Mode" << COLOR_RESET << "\n";
    std::cout << "Following FMS speed profile...\n";
    
    speed_system->setFMSSpeed(235.0);
    speed_system->setMode(SpeedInterventionMode::MANAGED_SPEED);
    
    for (int i = 0; i < 30; ++i) {
        // Simulate FMS speed changes
        if (i == 15) {
            std::cout << "\nFMS updating speed to 245 knots...\n";
            speed_system->setFMSSpeed(245.0);
        }
        
        speed_system->update(state, 0.2);
        auto commands = speed_system->getControlCommands();
        updateAircraftSpeed(state, commands, 0.2);
        
        if (i % 10 == 0) {
            auto status = speed_system->getStatus();
            printStatus(status, state);
        }
        
        std::this_thread::sleep_for(100ms);
    }
    
    std::cout << "\n" << COLOR_YELLOW << "Scenario 4: Overspeed Protection" << COLOR_RESET << "\n";
    std::cout << COLOR_RED << "Simulating overspeed condition!" << COLOR_RESET << "\n";
    
    // Force overspeed
    state.airspeed = 345.0;
    state.vmo = 340.0;
    
    // Update FEP and coordinator
    for (int i = 0; i < 50; ++i) {
        fep->update(state);
        coordinator->update(state, 0.2);
        speed_system->update(state, 0.2);
        
        auto commands = speed_system->getControlCommands();
        updateAircraftSpeed(state, commands, 0.2);
        
        if (i % 10 == 0) {
            auto status = speed_system->getStatus();
            auto protection_status = coordinator->getProtectionStatus();
            
            printStatus(status, state);
            
            if (protection_status.active) {
                std::cout << COLOR_RED << "\n*** PROTECTION ACTIVE ***" << COLOR_RESET;
                std::cout << "\nReason: " << protection_status.protection_reason;
                std::cout << "\nTime in protection: " << protection_status.time_in_protection << "s\n";
            }
        }
        
        std::this_thread::sleep_for(100ms);
    }
    
    // Display final metrics
    std::cout << "\n" << COLOR_CYAN << "=== Performance Metrics ===" << COLOR_RESET << "\n";
    auto metrics = coordinator->getMetrics();
    std::cout << "Total Activations: " << metrics.total_activations << "\n";
    std::cout << "Overspeed Interventions: " << metrics.overspeed_interventions << "\n";
    std::cout << "Average Intervention Time: " << metrics.average_intervention_time << "s\n";
    std::cout << "Timing Violations: " << metrics.timing_violations << "\n";
    
    std::cout << "\n" << COLOR_GREEN << "Demo completed successfully!" << COLOR_RESET << "\n";
    
    return 0;
}