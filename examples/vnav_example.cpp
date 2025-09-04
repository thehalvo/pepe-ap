/**
 * @file vnav_example.cpp
 * @brief Example demonstrating VNAV (Vertical Navigation) path following system
 * 
 * This example shows how to:
 * - Initialize VNAV path following system
 * - Create a flight plan with altitude constraints
 * - Compute vertical navigation paths
 * - Integrate VNAV with autopilot
 * - Monitor VNAV performance
 * 
 * DO-178C Certification Note: This example serves as reference implementation
 * for VNAV system integration testing.
 */

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include "vnav_path_following.h"
#include "vnav_autopilot_integration.h"
#include "vnav_performance_monitor.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"

using namespace ap;

/**
 * @brief Create a sample flight plan for demonstration
 */
FlightPlan createSampleFlightPlan() {
    FlightPlan plan;
    plan.flight_plan_id = "DEMO001";
    plan.departure_airport = "KJFK";
    plan.arrival_airport = "KLAX";
    plan.is_valid = true;
    plan.is_active = true;
    
    // Departure waypoint
    Waypoint dep;
    dep.identifier = "KJFK";
    dep.position.latitude_degrees = 40.6398;
    dep.position.longitude_degrees = -73.7789;
    dep.position.altitude_msl = 13.0;
    dep.target_altitude = 13.0;
    dep.distance_nm = 0.0;
    plan.waypoints.push_back(dep);
    
    // Initial climb waypoint
    Waypoint climb1;
    climb1.identifier = "CLIMB1";
    climb1.position.latitude_degrees = 40.7;
    climb1.position.longitude_degrees = -73.5;
    climb1.position.altitude_msl = 10000.0;
    climb1.target_altitude = 10000.0;
    climb1.altitude_constraint = true;
    climb1.speed_constraint = true;
    climb1.target_speed = 250.0; // 250 KIAS below 10,000ft
    climb1.distance_nm = 20.0;
    plan.waypoints.push_back(climb1);
    
    // Continue climb waypoint
    Waypoint climb2;
    climb2.identifier = "CLIMB2";
    climb2.position.latitude_degrees = 40.9;
    climb2.position.longitude_degrees = -72.8;
    climb2.target_altitude = 25000.0;
    climb2.altitude_constraint = true;
    climb2.distance_nm = 80.0;
    plan.waypoints.push_back(climb2);
    
    // Top of climb / cruise
    Waypoint toc;
    toc.identifier = "TOC";
    toc.position.latitude_degrees = 41.5;
    toc.position.longitude_degrees = -71.0;
    toc.target_altitude = 37000.0;
    toc.altitude_constraint = true;
    toc.target_speed = 480.0; // Cruise speed
    toc.distance_nm = 150.0;
    plan.waypoints.push_back(toc);
    
    // En-route waypoint
    Waypoint enroute;
    enroute.identifier = "NAVID";
    enroute.position.latitude_degrees = 39.0;
    enroute.position.longitude_degrees = -95.0;
    enroute.target_altitude = 37000.0;
    enroute.distance_nm = 1200.0;
    plan.waypoints.push_back(enroute);
    
    // Top of descent
    Waypoint tod;
    tod.identifier = "TOD";
    tod.position.latitude_degrees = 35.5;
    tod.position.longitude_degrees = -115.0;
    tod.target_altitude = 37000.0;
    tod.distance_nm = 2000.0;
    plan.waypoints.push_back(tod);
    
    // Descent constraint
    Waypoint desc1;
    desc1.identifier = "DESC1";
    desc1.position.latitude_degrees = 34.5;
    desc1.position.longitude_degrees = -117.0;
    desc1.target_altitude = 12000.0;
    desc1.altitude_constraint = true;
    desc1.speed_constraint = true;
    desc1.target_speed = 280.0;
    desc1.distance_nm = 2100.0;
    plan.waypoints.push_back(desc1);
    
    // Approach waypoint
    Waypoint app;
    app.identifier = "KLAX25L";
    app.position.latitude_degrees = 33.9425;
    app.position.longitude_degrees = -118.4081;
    app.target_altitude = 3000.0;
    app.altitude_constraint = true;
    app.speed_constraint = true;
    app.target_speed = 180.0;
    app.distance_nm = 2180.0;
    plan.waypoints.push_back(app);
    
    plan.total_distance_nm = 2180.0;
    plan.active_waypoint_index = 0;
    
    return plan;
}

/**
 * @brief Simulate aircraft state updates
 */
void updateAircraftState(AircraftState& state, double elapsed_seconds) {
    // Simple simulation of aircraft movement
    if (state.vertical_speed != 0) {
        state.altitude += (state.vertical_speed / 60.0) * elapsed_seconds;
    }
    
    // Update ground speed based on altitude (simplified)
    if (state.altitude < 10000) {
        state.ground_speed = std::min(250.0, state.airspeed);
    } else if (state.altitude < 28000) {
        state.ground_speed = 350.0;
    } else {
        state.ground_speed = 450.0;
    }
    
    // Update position (simplified - straight line)
    double distance_nm = (state.ground_speed / 3600.0) * elapsed_seconds;
    state.position.latitude += distance_nm / 60.0; // Rough approximation
}

int main() {
    std::cout << "=== VNAV Path Following System Example ===" << std::endl;
    std::cout << "DO-178C Compliant Vertical Navigation Implementation" << std::endl;
    std::cout << std::endl;
    
    // Step 1: Create aircraft configuration
    AircraftConfiguration config;
    config.max_altitude = 41000.0;
    config.max_climb_rate = 3000.0;
    config.max_descent_rate = 4000.0;
    config.cruise_altitude = 37000.0;
    config.cruise_speed = 480.0;
    config.climb_speed = 300.0;
    config.descent_speed = 280.0;
    
    std::cout << "Aircraft Configuration:" << std::endl;
    std::cout << "  Max Altitude: " << config.max_altitude << " ft" << std::endl;
    std::cout << "  Cruise Altitude: " << config.cruise_altitude << " ft" << std::endl;
    std::cout << "  Max Climb Rate: " << config.max_climb_rate << " fpm" << std::endl;
    std::cout << std::endl;
    
    // Step 2: Initialize VNAV system
    auto vnav_system = std::make_shared<VNAVPathFollowing>(config);
    if (vnav_system->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize VNAV system" << std::endl;
        return 1;
    }
    
    std::cout << "VNAV System initialized successfully" << std::endl;
    
    // Step 3: Create FCC and autopilot integration
    auto fcc = std::make_shared<FlightControlComputer>(50.0); // 50Hz update rate
    fcc->setAircraftConfiguration(config);
    fcc->initialize();
    
    auto vnav_integration = std::make_shared<VNAVAutopilotIntegration>(vnav_system, fcc);
    vnav_integration->initialize();
    
    // Step 4: Create performance monitor
    auto performance_monitor = std::make_shared<VNAVPerformanceMonitor>(
        vnav_system, vnav_integration);
    performance_monitor->initialize();
    
    // Step 5: Load flight plan
    FlightPlan flight_plan = createSampleFlightPlan();
    vnav_integration->updateFlightPlan(flight_plan);
    
    std::cout << "\nFlight Plan loaded:" << std::endl;
    std::cout << "  Route: " << flight_plan.departure_airport 
              << " -> " << flight_plan.arrival_airport << std::endl;
    std::cout << "  Total Distance: " << flight_plan.total_distance_nm << " nm" << std::endl;
    std::cout << "  Waypoints: " << flight_plan.waypoints.size() << std::endl;
    
    // Step 6: Initialize aircraft state
    AircraftState state;
    state.altitude = 1000.0;  // Start at 1000ft
    state.airspeed = 200.0;
    state.ground_speed = 200.0;
    state.vertical_speed = 0.0;
    state.attitude.pitch = 5.0;
    state.position.latitude = 40.6398;
    state.position.longitude = -73.7789;
    
    // Step 7: Compute initial VNAV path
    std::cout << "\nComputing VNAV path..." << std::endl;
    auto start_time = std::chrono::steady_clock::now();
    
    if (vnav_system->computeVerticalPath(flight_plan, state) != StatusCode::OK) {
        std::cerr << "Failed to compute VNAV path" << std::endl;
        return 1;
    }
    
    auto compute_time = std::chrono::steady_clock::now() - start_time;
    auto compute_ms = std::chrono::duration_cast<std::chrono::milliseconds>(compute_time).count();
    
    std::cout << "Path computed in " << compute_ms << " ms" << std::endl;
    performance_monitor->recordSample(VNAVMetricType::PATH_COMPUTATION_TIME, 
                                    static_cast<double>(compute_ms));
    
    // Display path information
    auto path = vnav_system->getActivePath();
    std::cout << "\nVertical Path:" << std::endl;
    std::cout << "  Segments: " << path.segments.size() << std::endl;
    std::cout << "  Current Mode: " << static_cast<int>(vnav_system->getCurrentMode()) << std::endl;
    
    // Step 8: Simulate VNAV operation
    std::cout << "\nStarting VNAV simulation..." << std::endl;
    std::cout << std::setw(10) << "Time(s)" 
              << std::setw(12) << "Altitude" 
              << std::setw(12) << "Target Alt"
              << std::setw(12) << "V/S (fpm)"
              << std::setw(12) << "Deviation"
              << std::setw(15) << "Mode" << std::endl;
    std::cout << std::string(80, '-') << std::endl;
    
    double simulation_time = 0.0;
    const double dt = 1.0; // 1 second updates for display
    const int max_iterations = 60; // 60 seconds of simulation
    
    for (int i = 0; i < max_iterations; ++i) {
        // Update VNAV guidance
        auto guidance = vnav_system->updatePathFollowing(state);
        
        if (guidance.guidance_valid) {
            // Apply VNAV guidance
            state.vertical_speed = guidance.target_vertical_speed;
            
            // Record performance
            performance_monitor->recordSample(VNAVMetricType::VERTICAL_TRACKING_ERROR,
                                           std::abs(guidance.vertical_deviation_ft));
        }
        
        // Update aircraft state
        updateAircraftState(state, dt);
        simulation_time += dt;
        
        // Display status
        auto performance = vnav_system->getPerformanceData();
        std::cout << std::fixed << std::setprecision(1)
                  << std::setw(10) << simulation_time
                  << std::setw(12) << state.altitude
                  << std::setw(12) << performance.required_altitude_now
                  << std::setw(12) << state.vertical_speed
                  << std::setw(12) << performance.vertical_deviation_ft
                  << std::setw(15) << static_cast<int>(vnav_system->getCurrentMode()) 
                  << std::endl;
        
        // Check for mode changes
        if (vnav_system->getCurrentMode() == VNAVPathMode::DESCENT_PLANNING &&
            vnav_system->isAtTopOfDescent()) {
            std::cout << "\n*** TOP OF DESCENT REACHED ***\n" << std::endl;
        }
        
        // Small delay for readability
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Step 9: Generate performance report
    std::cout << "\n=== VNAV Performance Summary ===" << std::endl;
    
    auto stats = performance_monitor->getStatistics(VNAVMetricType::PATH_COMPUTATION_TIME);
    std::cout << "Path Computation Time:" << std::endl;
    std::cout << "  Mean: " << stats.mean << " ms" << std::endl;
    std::cout << "  Max: " << stats.max_value << " ms" << std::endl;
    std::cout << "  Compliance: " << (stats.max_value <= 200.0 ? "PASS" : "FAIL") << std::endl;
    
    stats = performance_monitor->getStatistics(VNAVMetricType::VERTICAL_TRACKING_ERROR);
    std::cout << "\nVertical Tracking Error:" << std::endl;
    std::cout << "  Mean: " << stats.mean << " ft" << std::endl;
    std::cout << "  Max: " << stats.max_value << " ft" << std::endl;
    std::cout << "  Compliance: " << (stats.max_value <= 50.0 ? "PASS" : "FAIL") << std::endl;
    
    // Check certification compliance
    auto compliance = performance_monitor->checkCertificationCompliance();
    std::cout << "\nCertification Compliance:" << std::endl;
    for (const auto& [requirement, passed] : compliance) {
        std::cout << "  " << requirement << ": " 
                  << (passed ? "PASS" : "FAIL") << std::endl;
    }
    
    // Generate certification evidence
    std::cout << "\nGenerating certification evidence..." << std::endl;
    auto evidence = vnav_system->generateCertificationEvidence();
    std::cout << "Evidence entries: " << evidence.size() << std::endl;
    
    std::cout << "\nVNAV demonstration completed successfully!" << std::endl;
    
    return 0;
}