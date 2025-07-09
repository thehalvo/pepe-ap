/*
 * GPWS Autopilot Integration Example
 * 
 * This example demonstrates how to integrate the Ground Proximity Warning System
 * with existing autopilot and Flight Control Computer (FCC) systems.
 * 
 * The integration shows:
 * - GPWS system initialization with autopilot components
 * - Real-time data flow between systems
 * - Alert coordination and crew notification
 * - Fault handling and system monitoring
 * - DO-178C compliance integration
 * 
 * @file gpws_autopilot_integration.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>
#include <atomic>

#include "gpws_system.h"
#include "taws_integration.h"
#include "sensor_interface.h"
#include "navigation_database.h"
#include "warning_system.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "stall_protection.h"
#include "flight_envelope_protection.h"

using namespace autopilot;
using namespace autopilot::gpws;

/**
 * @brief Integrated Autopilot System with GPWS
 * 
 * Complete autopilot system integration showing how GPWS
 * integrates with existing flight control systems.
 */
class IntegratedAutopilotSystem {
public:
    IntegratedAutopilotSystem() : system_running_(false) {}
    
    /**
     * @brief Initialize all autopilot systems including GPWS
     * 
     * @return true if initialization successful
     */
    bool initialize() {
        std::cout << "Initializing Integrated Autopilot System..." << std::endl;
        
        // Initialize core autopilot components
        if (!initializeAutopilotComponents()) {
            std::cerr << "Failed to initialize autopilot components" << std::endl;
            return false;
        }
        
        // Initialize GPWS system
        if (!initializeGPWSSystem()) {
            std::cerr << "Failed to initialize GPWS system" << std::endl;
            return false;
        }
        
        // Initialize TAWS integration
        if (!initializeTAWSIntegration()) {
            std::cerr << "Failed to initialize TAWS integration" << std::endl;
            return false;
        }
        
        // Setup system integration
        if (!setupSystemIntegration()) {
            std::cerr << "Failed to setup system integration" << std::endl;
            return false;
        }
        
        std::cout << "Integrated Autopilot System initialized successfully!" << std::endl;
        return true;
    }
    
    /**
     * @brief Start system operation
     */
    void start() {
        if (!system_running_) {
            system_running_ = true;
            
            // Start main control loop
            control_thread_ = std::thread(&IntegratedAutopilotSystem::controlLoop, this);
            
            // Start GPWS monitoring
            gpws_thread_ = std::thread(&IntegratedAutopilotSystem::gpwsMonitoringLoop, this);
            
            std::cout << "Integrated Autopilot System started" << std::endl;
        }
    }
    
    /**
     * @brief Stop system operation
     */
    void stop() {
        if (system_running_) {
            system_running_ = false;
            
            if (control_thread_.joinable()) {
                control_thread_.join();
            }
            
            if (gpws_thread_.joinable()) {
                gpws_thread_.join();
            }
            
            std::cout << "Integrated Autopilot System stopped" << std::endl;
        }
    }
    
    /**
     * @brief Simulate flight scenario
     * 
     * @param scenario_name Name of the flight scenario
     */
    void simulateFlightScenario(const std::string& scenario_name) {
        std::cout << "\n=== Simulating Flight Scenario: " << scenario_name << " ===" << std::endl;
        
        if (scenario_name == "normal_approach") {
            simulateNormalApproach();
        } else if (scenario_name == "excessive_descent") {
            simulateExcessiveDescentScenario();
        } else if (scenario_name == "terrain_avoidance") {
            simulateTerrainAvoidanceScenario();
        } else if (scenario_name == "system_fault") {
            simulateSystemFaultScenario();
        } else {
            std::cout << "Unknown scenario: " << scenario_name << std::endl;
        }
    }
    
    /**
     * @brief Get system status report
     * 
     * @return Comprehensive system status
     */
    std::string getSystemStatus() const {
        std::ostringstream oss;
        oss << "=== Integrated Autopilot System Status ===" << std::endl;
        oss << "System Running: " << (system_running_ ? "Yes" : "No") << std::endl;
        oss << std::endl;
        
        if (fcc_) {
            oss << "Flight Control Computer:" << std::endl;
            oss << "  Status: " << (fcc_->isOperational() ? "Operational" : "Not Operational") << std::endl;
            oss << "  Mode: " << fcc_->getCurrentMode() << std::endl;
            oss << std::endl;
        }
        
        if (flight_director_) {
            oss << "Flight Director:" << std::endl;
            oss << "  Status: " << (flight_director_->isEngaged() ? "Engaged" : "Disengaged") << std::endl;
            oss << "  Active Mode: " << flight_director_->getActiveMode() << std::endl;
            oss << std::endl;
        }
        
        if (gpws_system_) {
            oss << "GPWS System:" << std::endl;
            oss << gpws_system_->getSystemStatus() << std::endl;
        }
        
        if (taws_integration_) {
            oss << "TAWS Integration:" << std::endl;
            oss << taws_integration_->getIntegrationStatus() << std::endl;
        }
        
        return oss.str();
    }
    
private:
    // Core autopilot components
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> flight_director_;
    std::shared_ptr<StallProtectionSystem> stall_protection_;
    std::shared_ptr<FlightEnvelopeProtection> envelope_protection_;
    
    // GPWS components
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<WarningSystem> warning_system_;
    std::unique_ptr<GPWSSystem> gpws_system_;
    std::unique_ptr<TAWSIntegrationManager> taws_integration_;
    
    // System control
    std::atomic<bool> system_running_;
    std::thread control_thread_;
    std::thread gpws_thread_;
    
    // Current aircraft state
    AircraftState current_state_;
    
    /**
     * @brief Initialize autopilot components
     */
    bool initializeAutopilotComponents() {
        std::cout << "Initializing autopilot components..." << std::endl;
        
        // Initialize Flight Control Computer
        fcc_ = std::make_shared<FlightControlComputer>();
        if (!fcc_->initialize()) {
            return false;
        }
        
        // Initialize Flight Director
        flight_director_ = std::make_shared<AutopilotFlightDirector>();
        if (!flight_director_->initialize()) {
            return false;
        }
        
        // Initialize Stall Protection
        stall_protection_ = std::make_shared<StallProtectionSystem>();
        if (!stall_protection_->initialize()) {
            return false;
        }
        
        // Initialize Flight Envelope Protection
        envelope_protection_ = std::make_shared<FlightEnvelopeProtection>();
        if (!envelope_protection_->initialize()) {
            return false;
        }
        
        std::cout << "Autopilot components initialized successfully" << std::endl;
        return true;
    }
    
    /**
     * @brief Initialize GPWS system
     */
    bool initializeGPWSSystem() {
        std::cout << "Initializing GPWS system..." << std::endl;
        
        // Initialize sensor interface
        sensor_interface_ = std::make_shared<SensorInterface>();
        if (sensor_interface_->initialize() != StatusCode::SUCCESS) {
            return false;
        }
        
        // Initialize navigation database
        nav_database_ = std::make_shared<NavigationDatabaseManager>();
        if (!nav_database_->initialize()) {
            return false;
        }
        
        // Initialize warning system
        warning_system_ = std::make_shared<WarningSystem>();
        if (warning_system_->initialize() != StatusCode::SUCCESS) {
            return false;
        }
        
        // Create GPWS system
        GPWSConfiguration config;
        config.system_enabled = true;
        config.update_rate_hz = 50;
        config.processing_cycle_time = std::chrono::milliseconds(20);
        config.maximum_alert_latency = std::chrono::milliseconds(200);
        
        gpws_system_ = GPWSSystemFactory::create(
            config,
            sensor_interface_,
            nav_database_,
            warning_system_
        );
        
        if (!gpws_system_) {
            return false;
        }
        
        // Setup GPWS alert callback
        gpws_system_->setAlertCallback([this](const GPWSAlert& alert) {
            handleGPWSAlert(alert);
        });
        
        std::cout << "GPWS system initialized successfully" << std::endl;
        return true;
    }
    
    /**
     * @brief Initialize TAWS integration
     */
    bool initializeTAWSIntegration() {
        std::cout << "Initializing TAWS integration..." << std::endl;
        
        // Create TAWS system placeholder
        auto taws_system = TAWSFactory::createPlaceholder();
        if (!taws_system) {
            return false;
        }
        
        // Create TAWS integration manager
        taws_integration_ = TAWSFactory::createIntegrationManager(
            gpws_system_,
            std::move(taws_system)
        );
        
        if (!taws_integration_) {
            return false;
        }
        
        // Enable TAWS integration
        taws_integration_->setTAWSEnabled(true);
        
        std::cout << "TAWS integration initialized successfully" << std::endl;
        return true;
    }
    
    /**
     * @brief Setup system integration
     */
    bool setupSystemIntegration() {
        std::cout << "Setting up system integration..." << std::endl;
        
        // Register requirement traces for integration
        gpws_system_->registerRequirementTrace("GPWS-INT-001", "FCC integration");
        gpws_system_->registerRequirementTrace("GPWS-INT-002", "Flight Director integration");
        gpws_system_->registerRequirementTrace("GPWS-INT-003", "Stall Protection coordination");
        gpws_system_->registerRequirementTrace("GPWS-INT-004", "Envelope Protection coordination");
        
        // Setup initial aircraft state
        setupInitialAircraftState();
        
        std::cout << "System integration setup completed" << std::endl;
        return true;
    }
    
    /**
     * @brief Setup initial aircraft state
     */
    void setupInitialAircraftState() {
        current_state_.position = Position(37.7749, -122.4194);  // San Francisco
        current_state_.pressure_altitude = 5000;
        current_state_.radio_altitude = 4000;
        current_state_.track_angle = 270;  // West
        current_state_.ground_speed = 200;
        current_state_.indicated_airspeed = 180;
        current_state_.pitch_angle = 0;
        current_state_.roll_angle = 0;
        current_state_.heading = 270;
        current_state_.vertical_speed = 0;
        current_state_.radio_altitude_rate = 0;
        current_state_.flight_phase = FlightPhase::CRUISE;
        current_state_.gear_down = false;
        current_state_.flaps_extended = false;
        current_state_.glideslope_deviation = 0;
        current_state_.loc_deviation_valid = false;
        current_state_.glideslope_valid = false;
        current_state_.autopilot_engaged = true;
        current_state_.flight_director_engaged = true;
        current_state_.timestamp = std::chrono::steady_clock::now();
    }
    
    /**
     * @brief Main control loop
     */
    void controlLoop() {
        std::cout << "Starting main control loop..." << std::endl;
        
        while (system_running_) {
            auto start_time = std::chrono::steady_clock::now();
            
            // Update aircraft state from sensors
            updateAircraftStateFromSensors();
            
            // Process Flight Control Computer
            if (fcc_->isOperational()) {
                fcc_->processControlLaws(current_state_);
            }
            
            // Process Flight Director
            if (flight_director_->isEngaged()) {
                flight_director_->processFlightDirector(current_state_);
            }
            
            // Process Stall Protection
            if (stall_protection_->isEnabled()) {
                stall_protection_->processStallProtection(current_state_);
            }
            
            // Process Flight Envelope Protection
            if (envelope_protection_->isEnabled()) {
                envelope_protection_->processEnvelopeProtection(current_state_);
            }
            
            // Calculate timing
            auto end_time = std::chrono::steady_clock::now();
            auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            
            // Maintain 50Hz update rate
            auto sleep_time = std::chrono::milliseconds(20) - processing_time;
            if (sleep_time > std::chrono::milliseconds(0)) {
                std::this_thread::sleep_for(sleep_time);
            }
        }
        
        std::cout << "Main control loop stopped" << std::endl;
    }
    
    /**
     * @brief GPWS monitoring loop
     */
    void gpwsMonitoringLoop() {
        std::cout << "Starting GPWS monitoring loop..." << std::endl;
        
        while (system_running_) {
            auto start_time = std::chrono::steady_clock::now();
            
            // Update GPWS system
            if (gpws_system_->isSystemOperational()) {
                GPWSStatusCode status = gpws_system_->update(current_state_);
                if (status != GPWSStatusCode::SUCCESS) {
                    std::cerr << "GPWS update failed with status: " << static_cast<int>(status) << std::endl;
                }
            }
            
            // Update TAWS integration
            if (taws_integration_->isTAWSEnabled()) {
                GPWSStatusCode status = taws_integration_->update(current_state_);
                if (status != GPWSStatusCode::SUCCESS) {
                    std::cerr << "TAWS integration update failed with status: " << static_cast<int>(status) << std::endl;
                }
            }
            
            // Calculate timing
            auto end_time = std::chrono::steady_clock::now();
            auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            
            // Maintain 50Hz update rate
            auto sleep_time = std::chrono::milliseconds(20) - processing_time;
            if (sleep_time > std::chrono::milliseconds(0)) {
                std::this_thread::sleep_for(sleep_time);
            }
        }
        
        std::cout << "GPWS monitoring loop stopped" << std::endl;
    }
    
    /**
     * @brief Update aircraft state from sensors
     */
    void updateAircraftStateFromSensors() {
        // Get sensor data
        SensorData sensor_data = sensor_interface_->getSensorData();
        
        // Update aircraft state
        current_state_.radio_altitude = sensor_data.radio_altitude;
        current_state_.pressure_altitude = sensor_data.pressure_altitude;
        current_state_.indicated_airspeed = sensor_data.indicated_airspeed;
        current_state_.vertical_speed = sensor_data.vertical_speed;
        current_state_.pitch_angle = sensor_data.pitch_angle;
        current_state_.roll_angle = sensor_data.roll_angle;
        current_state_.heading = sensor_data.heading;
        current_state_.timestamp = std::chrono::steady_clock::now();
        
        // Update position (simplified - would use GPS/INS in real system)
        // current_state_.position = sensor_data.position;
    }
    
    /**
     * @brief Handle GPWS alert
     * 
     * @param alert GPWS alert to handle
     */
    void handleGPWSAlert(const GPWSAlert& alert) {
        std::cout << "\n*** GPWS ALERT ***" << std::endl;
        std::cout << "Mode: " << static_cast<int>(alert.mode) << std::endl;
        std::cout << "Severity: " << static_cast<int>(alert.severity) << std::endl;
        std::cout << "Message: " << alert.message << std::endl;
        std::cout << "Aural: " << alert.aural_message << std::endl;
        std::cout << "******************" << std::endl;
        
        // Coordinate with other systems based on alert
        switch (alert.mode) {
            case GPWSMode::MODE_1:
            case GPWSMode::MODE_2:
                // High priority terrain alerts - may need flight director intervention
                if (flight_director_->isEngaged()) {
                    flight_director_->handleGroundProximityAlert(alert);
                }
                break;
                
            case GPWSMode::MODE_3:
                // Altitude loss after takeoff - coordinate with envelope protection
                if (envelope_protection_->isEnabled()) {
                    envelope_protection_->handleAltitudeLossAlert(alert);
                }
                break;
                
            case GPWSMode::MODE_4:
                // Terrain clearance - may need FCC intervention
                if (fcc_->isOperational()) {
                    fcc_->handleTerrainClearanceAlert(alert);
                }
                break;
                
            case GPWSMode::MODE_5:
                // Glideslope deviation - flight director coordination
                if (flight_director_->isEngaged()) {
                    flight_director_->handleGlideslopeAlert(alert);
                }
                break;
                
            case GPWSMode::MODE_6:
                // Callouts - informational only
                break;
        }
    }
    
    /**
     * @brief Simulate normal approach scenario
     */
    void simulateNormalApproach() {
        std::cout << "Simulating normal approach..." << std::endl;
        
        current_state_.flight_phase = FlightPhase::APPROACH;
        current_state_.gear_down = true;
        current_state_.flaps_extended = true;
        current_state_.glideslope_valid = true;
        current_state_.glideslope_deviation = 0;
        
        // Simulate descent
        for (int i = 0; i < 50; ++i) {
            current_state_.radio_altitude = 2000 - (i * 30);  // Descending
            current_state_.vertical_speed = -600;  // Normal descent rate
            current_state_.timestamp = std::chrono::steady_clock::now();
            
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
        std::cout << "Normal approach simulation completed" << std::endl;
    }
    
    /**
     * @brief Simulate excessive descent scenario
     */
    void simulateExcessiveDescentScenario() {
        std::cout << "Simulating excessive descent scenario..." << std::endl;
        
        current_state_.flight_phase = FlightPhase::APPROACH;
        current_state_.radio_altitude = 1000;
        current_state_.vertical_speed = -3000;  // Excessive descent rate
        current_state_.timestamp = std::chrono::steady_clock::now();
        
        // Let GPWS detect and alert
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        std::cout << "Excessive descent scenario completed" << std::endl;
    }
    
    /**
     * @brief Simulate terrain avoidance scenario
     */
    void simulateTerrainAvoidanceScenario() {
        std::cout << "Simulating terrain avoidance scenario..." << std::endl;
        
        current_state_.flight_phase = FlightPhase::CRUISE;
        current_state_.radio_altitude = 400;  // Low altitude
        current_state_.vertical_speed = -1000;  // Descending toward terrain
        current_state_.timestamp = std::chrono::steady_clock::now();
        
        // Let GPWS detect terrain threat
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        std::cout << "Terrain avoidance scenario completed" << std::endl;
    }
    
    /**
     * @brief Simulate system fault scenario
     */
    void simulateSystemFaultScenario() {
        std::cout << "Simulating system fault scenario..." << std::endl;
        
        // Simulate sensor fault
        current_state_.radio_altitude = -100;  // Invalid altitude
        current_state_.timestamp = std::chrono::steady_clock::now();
        
        // Let system handle fault
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // Recover with valid data
        current_state_.radio_altitude = 1000;
        current_state_.timestamp = std::chrono::steady_clock::now();
        
        std::cout << "System fault scenario completed" << std::endl;
    }
};

/**
 * @brief Main function demonstrating GPWS autopilot integration
 */
int main() {
    std::cout << "GPWS Autopilot Integration Example" << std::endl;
    std::cout << "===================================" << std::endl;
    
    // Create integrated autopilot system
    IntegratedAutopilotSystem autopilot_system;
    
    // Initialize system
    if (!autopilot_system.initialize()) {
        std::cerr << "Failed to initialize autopilot system" << std::endl;
        return 1;
    }
    
    // Start system
    autopilot_system.start();
    
    // Display initial status
    std::cout << "\n" << autopilot_system.getSystemStatus() << std::endl;
    
    // Wait for system to stabilize
    std::this_thread::sleep_for(std::chrono::seconds(2));
    
    // Run flight scenarios
    std::vector<std::string> scenarios = {
        "normal_approach",
        "excessive_descent",
        "terrain_avoidance",
        "system_fault"
    };
    
    for (const auto& scenario : scenarios) {
        autopilot_system.simulateFlightScenario(scenario);
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    
    // Display final status
    std::cout << "\n" << autopilot_system.getSystemStatus() << std::endl;
    
    // Stop system
    autopilot_system.stop();
    
    std::cout << "\nGPWS Autopilot Integration Example completed successfully!" << std::endl;
    
    return 0;
}