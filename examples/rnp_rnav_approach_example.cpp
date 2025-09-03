#include "rnp_rnav_approach_system.h"
#include "rnp_rnav_autopilot_integration.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "fms_autopilot_integration.h"
#include "navigation_database.h"
#include "fms_interface.h"
#include "sensors/gps_ins_integration.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>

using namespace ap;

/**
 * @brief Example demonstrating RNP/RNAV approach system usage
 * 
 * This example shows how to:
 * 1. Initialize the RNP/RNAV approach system
 * 2. Load an approach procedure
 * 3. Arm and activate the approach
 * 4. Monitor approach progress and performance
 * 5. Handle approach phases and transitions
 * 6. Integrate with autopilot for coupled approaches
 */

void printApproachStatus(const RNPRNAVApproachSystem& rnp_system) {
    auto guidance = rnp_system.getGuidance();
    auto performance = rnp_system.getPerformanceMetrics();
    
    std::cout << "\n=== RNP/RNAV Approach Status ===" << std::endl;
    std::cout << "Phase: ";
    switch (guidance.current_phase) {
        case RNPApproachPhase::INACTIVE: std::cout << "INACTIVE"; break;
        case RNPApproachPhase::ARMED: std::cout << "ARMED"; break;
        case RNPApproachPhase::INITIAL_APPROACH: std::cout << "INITIAL APPROACH"; break;
        case RNPApproachPhase::INTERMEDIATE_APPROACH: std::cout << "INTERMEDIATE"; break;
        case RNPApproachPhase::FINAL_APPROACH: std::cout << "FINAL APPROACH"; break;
        case RNPApproachPhase::MISSED_APPROACH: std::cout << "MISSED APPROACH"; break;
        case RNPApproachPhase::COMPLETE: std::cout << "COMPLETE"; break;
    }
    std::cout << std::endl;
    
    if (guidance.lateral_guidance_valid) {
        std::cout << "Active Waypoint: " << guidance.active_waypoint_id << std::endl;
        std::cout << "Cross Track Error: " << std::fixed << std::setprecision(2) 
                  << guidance.cross_track_error_nm << " nm" << std::endl;
        std::cout << "Distance to WPT: " << guidance.distance_to_waypoint_nm << " nm" << std::endl;
        std::cout << "Desired Track: " << guidance.desired_track << "°" << std::endl;
        std::cout << "Command Heading: " << guidance.command_heading << "°" << std::endl;
    }
    
    if (guidance.vertical_guidance_available) {
        std::cout << "Vertical Deviation: " << guidance.vertical_deviation_ft << " ft" << std::endl;
        std::cout << "Sink Rate: " << guidance.sink_rate_fpm << " fpm" << std::endl;
        std::cout << "Target Altitude: " << guidance.target_altitude << " ft" << std::endl;
    }
    
    std::cout << "\n--- Performance Monitoring ---" << std::endl;
    std::cout << "ANP: " << std::fixed << std::setprecision(3) 
              << performance.horizontal_anp_nm << " nm" << std::endl;
    std::cout << "RNP: " << performance.required_rnp_nm << " nm" << std::endl;
    std::cout << "ANP/RNP Ratio: " << performance.containment_ratio << std::endl;
    std::cout << "Containment Status: ";
    switch (performance.containment_status) {
        case RNPContainmentStatus::NORMAL: std::cout << "NORMAL"; break;
        case RNPContainmentStatus::CAUTION: std::cout << "CAUTION"; break;
        case RNPContainmentStatus::WARNING: std::cout << "WARNING"; break;
        case RNPContainmentStatus::EXCEEDED: std::cout << "EXCEEDED!"; break;
        case RNPContainmentStatus::NOT_MONITORED: std::cout << "NOT MONITORED"; break;
    }
    std::cout << std::endl;
}

void printIntegrationStatus(const RNPRNAVAutopilotIntegration& integration) {
    auto guidance = integration.getIntegratedGuidance();
    auto status = integration.getIntegrationStatus();
    
    std::cout << "\n=== Autopilot Integration ===" << std::endl;
    std::cout << "Integration Status: ";
    switch (status) {
        case RNPIntegrationStatus::DISCONNECTED: std::cout << "DISCONNECTED"; break;
        case RNPIntegrationStatus::STANDBY: std::cout << "STANDBY"; break;
        case RNPIntegrationStatus::ARMED: std::cout << "ARMED"; break;
        case RNPIntegrationStatus::ACTIVE: std::cout << "ACTIVE"; break;
        case RNPIntegrationStatus::DEGRADED: std::cout << "DEGRADED"; break;
        case RNPIntegrationStatus::FAILED: std::cout << "FAILED"; break;
    }
    std::cout << std::endl;
    
    if (guidance.lateral_valid) {
        std::cout << "Heading Command: " << guidance.heading_command << "°" << std::endl;
        std::cout << "Bank Command: " << guidance.bank_angle_command << "°" << std::endl;
        std::cout << "Lateral Deviation: " << std::fixed << std::setprecision(1)
                  << guidance.lateral_deviation_dots << " dots" << std::endl;
    }
    
    if (guidance.vertical_valid) {
        std::cout << "Altitude Command: " << guidance.altitude_command << " ft" << std::endl;
        std::cout << "V/S Command: " << guidance.vertical_speed_command << " fpm" << std::endl;
        std::cout << "Vertical Deviation: " << guidance.vertical_deviation_dots << " dots" << std::endl;
    }
    
    std::cout << "Status: " << guidance.status_message << std::endl;
}

RNPApproachProcedure createExampleProcedure() {
    RNPApproachProcedure procedure;
    
    // Basic procedure information
    procedure.procedure_id = "RNAV16R";
    procedure.airport_icao = "KSEA";
    procedure.runway_id = "16R";
    procedure.approach_type = RNAVApproachType::LNAV_VNAV;
    procedure.authorization_required = false;
    
    // Initial approach segment
    RNPApproachProcedure::ApproachSegment initial;
    initial.segment_name = "INITIAL";
    initial.required_rnp = RNPValue::RNP_1;
    initial.minimum_altitude = 4000.0;
    
    Waypoint raddy;
    raddy.identifier = "RADDY";
    raddy.position = Position{47.6, -122.4, 4000.0, true};
    raddy.leg_type = LegType::INITIAL_FIX;
    initial.waypoints.push_back(raddy);
    
    Waypoint arrie;
    arrie.identifier = "ARRIE";
    arrie.position = Position{47.55, -122.35, 3500.0, true};
    arrie.leg_type = LegType::TRACK_TO_FIX;
    initial.waypoints.push_back(arrie);
    
    procedure.segments.push_back(initial);
    
    // Intermediate approach segment
    RNPApproachProcedure::ApproachSegment intermediate;
    intermediate.segment_name = "INTERMEDIATE";
    intermediate.required_rnp = RNPValue::RNP_1;
    intermediate.minimum_altitude = 2500.0;
    
    Waypoint zetak;
    zetak.identifier = "ZETAK";
    zetak.position = Position{47.5, -122.32, 3000.0, true};
    zetak.leg_type = LegType::TRACK_TO_FIX;
    intermediate.waypoints.push_back(zetak);
    
    procedure.segments.push_back(intermediate);
    
    // Final approach segment
    RNPApproachProcedure::ApproachSegment final;
    final.segment_name = "FINAL";
    final.required_rnp = RNPValue::RNP_0_3;
    final.minimum_altitude = 1000.0;
    
    Waypoint newps;
    newps.identifier = "NEWPS";
    newps.position = Position{47.45, -122.3, 2500.0, true};
    newps.leg_type = LegType::TRACK_TO_FIX;
    final.waypoints.push_back(newps);
    
    Waypoint rw16r;
    rw16r.identifier = "RW16R";
    rw16r.position = Position{47.4, -122.28, 433.0, true};
    rw16r.leg_type = LegType::TRACK_TO_FIX;
    final.waypoints.push_back(rw16r);
    
    procedure.segments.push_back(final);
    
    // Approach parameters
    procedure.final_approach_point = newps.position;
    procedure.missed_approach_point = rw16r.position;
    procedure.vertical_path_angle = 3.0;
    procedure.threshold_crossing_height = 50.0;
    procedure.decision_altitude = 433.0 + 200.0; // 200 ft above runway
    procedure.minimum_descent_altitude = 633.0;
    procedure.required_visibility_nm = 0.5;
    
    // Database validity
    procedure.effective_date = std::chrono::steady_clock::now() - std::chrono::hours(24);
    procedure.expiry_date = std::chrono::steady_clock::now() + std::chrono::hours(24*28);
    procedure.database_cycle = 2401;
    
    return procedure;
}

void simulateApproach() {
    std::cout << "=== RNP/RNAV Approach System Example ===" << std::endl;
    std::cout << "Demonstrating RNAV (LNAV/VNAV) approach to KSEA 16R" << std::endl;
    
    // Create aircraft configuration
    AircraftConfiguration aircraft_config;
    aircraft_config.has_rnp_capability = true;
    aircraft_config.has_vnav = true;
    aircraft_config.has_fms = true;
    aircraft_config.has_gps = true;
    
    // Create RNP system configuration
    RNPApproachConfig rnp_config;
    rnp_config.rnp_alert_threshold = 0.9;
    rnp_config.rnp_caution_threshold = 0.75;
    rnp_config.rf_leg_capable = false;
    rnp_config.vnav_capable = true;
    
    // Initialize system components
    auto nav_database = std::make_shared<NavigationDatabaseManager>(aircraft_config);
    auto fms_interface = std::make_shared<FMSInterface>(aircraft_config);
    autopilot::sensors::GPSINSConfig gps_config;
    auto gps_ins = std::make_shared<autopilot::sensors::GPSINSTightlyCoupledIntegration>(gps_config);
    
    nav_database->initialize();
    fms_interface->initialize();
    
    // Create RNP/RNAV approach system
    auto rnp_system = std::make_shared<RNPRNAVApproachSystem>(rnp_config);
    auto init_result = rnp_system->initialize(nav_database, fms_interface, gps_ins);
    
    if (init_result != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize RNP system" << std::endl;
        return;
    }
    
    std::cout << "\n1. RNP/RNAV system initialized successfully" << std::endl;
    
    // Create and load approach procedure
    auto procedure = createExampleProcedure();
    auto load_result = rnp_system->loadApproachProcedure(procedure);
    
    if (load_result != StatusCode::SUCCESS) {
        std::cerr << "Failed to load approach procedure" << std::endl;
        return;
    }
    
    std::cout << "2. Loaded RNAV approach: " << procedure.procedure_id 
              << " for runway " << procedure.runway_id << std::endl;
    
    // Initialize autopilot integration
    auto autopilot = std::make_shared<AutopilotFlightDirector>(aircraft_config);
    auto fms_integration = std::make_shared<FMSAutopilotIntegration>(
        fms_interface, nav_database);
    auto fcc = std::make_shared<FlightControlComputer>(DAL::A, aircraft_config);
    
    autopilot->initialize();
    fcc->initialize();
    
    RNPRNAVAutopilotIntegration integration;
    integration.initialize(rnp_system, autopilot, fms_integration, fcc);
    
    std::cout << "3. Autopilot integration initialized" << std::endl;
    
    // Arm the approach
    RNPModeSelection mode_selection;
    mode_selection.rnp_approach_armed = true;
    mode_selection.vnav_enabled = true;
    mode_selection.selected_approach_type = RNAVApproachType::LNAV_VNAV;
    mode_selection.auto_sequencing_enabled = true;
    
    integration.armRNPApproach(mode_selection);
    std::cout << "4. RNP approach armed" << std::endl;
    
    // Activate the approach
    integration.activateRNPApproach();
    std::cout << "5. RNP approach activated - beginning simulation" << std::endl;
    
    // Simulate aircraft flying the approach
    struct SimPosition {
        double lat, lon, alt;
        double track, speed;
    };
    
    std::vector<SimPosition> approach_path = {
        {47.6, -122.4, 4000.0, 160.0, 180.0},    // At RADDY
        {47.58, -122.38, 3800.0, 160.0, 175.0},  // After RADDY
        {47.56, -122.36, 3600.0, 160.0, 170.0},  // Approaching ARRIE
        {47.54, -122.34, 3400.0, 160.0, 165.0},  // After ARRIE
        {47.52, -122.33, 3200.0, 160.0, 160.0},  // Approaching ZETAK
        {47.50, -122.32, 3000.0, 160.0, 155.0},  // At ZETAK
        {47.48, -122.31, 2800.0, 160.0, 150.0},  // After ZETAK
        {47.46, -122.305, 2600.0, 160.0, 145.0}, // Approaching NEWPS (FAF)
        {47.44, -122.295, 2300.0, 160.0, 140.0}, // After FAF, on final
        {47.42, -122.285, 1800.0, 160.0, 135.0}, // Final approach
        {47.41, -122.28, 1200.0, 160.0, 130.0},  // Short final
        {47.405, -122.28, 800.0, 160.0, 125.0},  // Decision altitude
        {47.401, -122.28, 600.0, 160.0, 120.0},  // Below DA
        {47.400, -122.28, 450.0, 160.0, 115.0}   // Approaching runway
    };
    
    int sim_step = 0;
    
    std::cout << "\n--- Starting approach simulation ---" << std::endl;
    
    while (sim_step < approach_path.size() && 
           rnp_system->getCurrentPhase() != RNPApproachPhase::COMPLETE) {
        
        const auto& pos = approach_path[sim_step];
        
        // Create aircraft state
        AircraftState state;
        state.position.latitude = pos.lat;
        state.position.longitude = pos.lon;
        state.altitude = pos.alt;
        state.track = pos.track;
        state.ground_speed = pos.speed;
        state.airspeed = pos.speed + 5.0; // Headwind
        state.attitude.pitch = -3.0; // Descending
        state.attitude.roll = 0.0;
        state.attitude.yaw = pos.track;
        
        // Update RNP guidance
        rnp_system->updateGuidance(state);
        
        // Process autopilot integration
        integration.processIntegration(state);
        
        // Print status every few steps
        if (sim_step % 3 == 0) {
            std::cout << "\n--- Simulation Step " << sim_step + 1 << " ---" << std::endl;
            std::cout << "Position: " << std::fixed << std::setprecision(3)
                      << pos.lat << "°N, " << pos.lon << "°W, " 
                      << std::setprecision(0) << pos.alt << " ft" << std::endl;
            
            printApproachStatus(*rnp_system);
            printIntegrationStatus(integration);
        }
        
        // Check for decision altitude
        if (state.altitude <= procedure.decision_altitude && 
            rnp_system->getCurrentPhase() == RNPApproachPhase::FINAL_APPROACH) {
            std::cout << "\n*** DECISION ALTITUDE REACHED ***" << std::endl;
            std::cout << "Continuing approach to landing..." << std::endl;
        }
        
        // Simulate time progression
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        sim_step++;
    }
    
    // Complete the approach
    std::cout << "\n=== Approach Complete ===" << std::endl;
    
    // Get final certification evidence
    auto cert_evidence = rnp_system->getCertificationEvidence();
    auto integration_metrics = integration.getCertificationMetrics();
    
    std::cout << "\n--- Certification Evidence Summary ---" << std::endl;
    if (cert_evidence.find("max_anp_nm") != cert_evidence.end()) {
        std::cout << "Maximum ANP: " << cert_evidence["max_anp_nm"] << " nm" << std::endl;
    }
    if (cert_evidence.find("performance_samples") != cert_evidence.end()) {
        std::cout << "Performance samples: " << cert_evidence["performance_samples"] << std::endl;
    }
    if (integration_metrics.find("total_integration_cycles") != integration_metrics.end()) {
        std::cout << "Integration cycles: " << integration_metrics["total_integration_cycles"] << std::endl;
    }
    
    std::cout << "\nExample complete!" << std::endl;
}

void demonstrateMissedApproach() {
    std::cout << "\n\n=== Missed Approach Demonstration ===" << std::endl;
    
    // Similar setup as before...
    AircraftConfiguration aircraft_config;
    aircraft_config.has_rnp_capability = true;
    
    RNPApproachConfig rnp_config;
    auto nav_database = std::make_shared<NavigationDatabaseManager>(aircraft_config);
    auto fms_interface = std::make_shared<FMSInterface>(aircraft_config);
    autopilot::sensors::GPSINSConfig gps_config;
    auto gps_ins = std::make_shared<autopilot::sensors::GPSINSTightlyCoupledIntegration>(gps_config);
    
    nav_database->initialize();
    fms_interface->initialize();
    
    auto rnp_system = std::make_shared<RNPRNAVApproachSystem>(rnp_config);
    rnp_system->initialize(nav_database, fms_interface, gps_ins);
    
    // Load and activate approach
    auto procedure = createExampleProcedure();
    rnp_system->loadApproachProcedure(procedure);
    rnp_system->armApproach(RNAVApproachType::LNAV_VNAV);
    rnp_system->activateApproach();
    
    // Simulate being on final approach
    AircraftState state;
    state.position.latitude = 47.41;
    state.position.longitude = -122.28;
    state.altitude = 800.0; // At decision altitude
    state.ground_speed = 130.0;
    
    rnp_system->updateGuidance(state);
    
    std::cout << "Aircraft at decision altitude: " << state.altitude << " ft" << std::endl;
    std::cout << "Current phase: FINAL APPROACH" << std::endl;
    
    // Execute missed approach
    std::cout << "\nExecuting missed approach..." << std::endl;
    auto result = rnp_system->executeMissedApproach();
    
    if (result == StatusCode::SUCCESS) {
        std::cout << "Missed approach initiated successfully" << std::endl;
        std::cout << "New phase: MISSED APPROACH" << std::endl;
        
        // Update guidance for missed approach
        rnp_system->updateGuidance(state);
        auto guidance = rnp_system->getGuidance();
        
        std::cout << "Missed approach guidance active" << std::endl;
        std::cout << "Follow published missed approach procedure" << std::endl;
    }
}

void demonstrateRNPMonitoring() {
    std::cout << "\n\n=== RNP Monitoring Demonstration ===" << std::endl;
    
    RNPMonitoringSystem monitor({0.75, 0.9, 1.0, 6.0});
    
    // Simulate different ANP scenarios
    struct Scenario {
        const char* name;
        double anp;
        double rnp;
    };
    
    std::vector<Scenario> scenarios = {
        {"Normal operations", 0.15, 0.3},
        {"Increased ANP", 0.25, 0.3},
        {"Approaching caution", 0.23, 0.3},
        {"Caution level", 0.24, 0.3},
        {"Warning level", 0.28, 0.3},
        {"RNP exceeded", 0.31, 0.3}
    };
    
    for (const auto& scenario : scenarios) {
        NavigationPerformance perf;
        perf.horizontal_anp_nm = scenario.anp;
        perf.required_rnp_nm = scenario.rnp;
        perf.containment_ratio = scenario.anp / scenario.rnp;
        
        auto status = monitor.updateMonitoring(perf);
        
        std::cout << "\nScenario: " << scenario.name << std::endl;
        std::cout << "ANP: " << scenario.anp << " nm, RNP: " << scenario.rnp << " nm" << std::endl;
        std::cout << "Ratio: " << std::fixed << std::setprecision(2) 
                  << perf.containment_ratio << std::endl;
        std::cout << "Status: ";
        
        switch (status) {
            case RNPContainmentStatus::NORMAL: 
                std::cout << "NORMAL - Continue approach" << std::endl; 
                break;
            case RNPContainmentStatus::CAUTION: 
                std::cout << "CAUTION - Monitor closely" << std::endl; 
                break;
            case RNPContainmentStatus::WARNING: 
                std::cout << "WARNING - " << monitor.getAlertMessage() << std::endl; 
                break;
            case RNPContainmentStatus::EXCEEDED: 
                std::cout << "EXCEEDED - " << monitor.getAlertMessage() << std::endl; 
                break;
            default: 
                break;
        }
        
        if (monitor.isAlertRequired()) {
            std::cout << "*** CREW ALERT REQUIRED ***" << std::endl;
        }
    }
}

int main() {
    try {
        // Run main approach simulation
        simulateApproach();
        
        // Demonstrate missed approach
        demonstrateMissedApproach();
        
        // Demonstrate RNP monitoring
        demonstrateRNPMonitoring();
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}