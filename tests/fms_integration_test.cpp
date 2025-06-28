#include "fms_interface.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include <iostream>
#include <cassert>
#include <memory>

namespace ap {

/**
 * @brief Basic FMS Integration Test Suite
 * 
 * Tests the integration between FMS interface and Autopilot Flight Director
 * for DO-178C DAL B compliance validation.
 */
class FMSIntegrationTest {
public:
    FMSIntegrationTest() {
        // Initialize aircraft configuration for testing
        aircraft_config_.max_altitude = 45000.0;
        aircraft_config_.max_airspeed = 350.0;
        aircraft_config_.min_airspeed = 60.0;
        aircraft_config_.max_bank_angle = 35.0;
        aircraft_config_.max_pitch_angle = 20.0;
    }
    
    /**
     * @brief Test FMS interface initialization
     */
    bool testFMSInitialization() {
        std::cout << "Testing FMS initialization..." << std::endl;
        
        auto fms = std::make_shared<FMSInterface>(aircraft_config_);
        StatusCode result = fms->initialize();
        
        if (result != StatusCode::OK) {
            std::cout << "ERROR: FMS initialization failed" << std::endl;
            return false;
        }
        
        FMSStatus status = fms->getFMSStatus();
        if (!status.system_operational) {
            std::cout << "ERROR: FMS not operational after initialization" << std::endl;
            return false;
        }
        
        std::cout << "PASS: FMS initialization successful" << std::endl;
        return true;
    }
    
    /**
     * @brief Test flight plan loading and validation
     */
    bool testFlightPlanLoading() {
        std::cout << "Testing flight plan loading..." << std::endl;
        
        auto fms = std::make_shared<FMSInterface>(aircraft_config_);
        fms->initialize();
        
        // Create test flight plan
        FlightPlan test_plan = createTestFlightPlan();
        
        StatusCode result = fms->loadFlightPlan(test_plan);
        if (result != StatusCode::OK) {
            std::cout << "ERROR: Flight plan loading failed" << std::endl;
            return false;
        }
        
        FlightPlan active_plan = fms->getActiveFlightPlan();
        if (!active_plan.is_active || active_plan.waypoints.size() != test_plan.waypoints.size()) {
            std::cout << "ERROR: Flight plan not properly activated" << std::endl;
            return false;
        }
        
        std::cout << "PASS: Flight plan loading successful" << std::endl;
        return true;
    }
    
    /**
     * @brief Test LNAV mode integration
     */
    bool testLNAVIntegration() {
        std::cout << "Testing LNAV mode integration..." << std::endl;
        
        auto fms = std::make_shared<FMSInterface>(aircraft_config_);
        auto integration_manager = std::make_shared<FMSIntegrationManager>(fms);
        
        fms->initialize();
        integration_manager->initialize();
        
        // Load test flight plan
        FlightPlan test_plan = createTestFlightPlan();
        fms->loadFlightPlan(test_plan);
        
        // Set test position
        Position current_pos;
        current_pos.latitude_degrees = 40.0;
        current_pos.longitude_degrees = -74.0;
        current_pos.altitude_msl = 5000.0;
        current_pos.position_valid = true;
        
        fms->updateCurrentPosition(current_pos);
        
        // Activate LNAV mode
        StatusCode result = fms->activateNavigationMode(FMSNavigationMode::LNAV);
        if (result != StatusCode::OK) {
            std::cout << "ERROR: LNAV mode activation failed" << std::endl;
            return false;
        }
        
        // Test lateral guidance computation
        AircraftState test_state = createTestAircraftState();
        LateralGuidanceCommand guidance = fms->computeLateralGuidance(test_state);
        
        if (!guidance.guidance_valid) {
            std::cout << "ERROR: LNAV guidance computation failed" << std::endl;
            return false;
        }
        
        // Test integration with autopilot
        bool guidance_available = integration_manager->isFMSGuidanceAvailable(AutopilotMode::HEADING_HOLD);
        if (!guidance_available) {
            std::cout << "ERROR: FMS guidance not available for heading hold mode" << std::endl;
            return false;
        }
        
        std::cout << "PASS: LNAV integration successful" << std::endl;
        return true;
    }
    
    /**
     * @brief Test VNAV mode integration
     */
    bool testVNAVIntegration() {
        std::cout << "Testing VNAV mode integration..." << std::endl;
        
        auto fms = std::make_shared<FMSInterface>(aircraft_config_);
        auto integration_manager = std::make_shared<FMSIntegrationManager>(fms);
        
        fms->initialize();
        integration_manager->initialize();
        
        // Load test flight plan with altitude constraints
        FlightPlan test_plan = createTestFlightPlanWithAltitudes();
        fms->loadFlightPlan(test_plan);
        
        // Set test position
        Position current_pos;
        current_pos.latitude_degrees = 40.0;
        current_pos.longitude_degrees = -74.0;
        current_pos.altitude_msl = 5000.0;
        current_pos.position_valid = true;
        
        fms->updateCurrentPosition(current_pos);
        
        // Activate VNAV mode
        StatusCode result = fms->activateNavigationMode(FMSNavigationMode::VNAV);
        if (result != StatusCode::OK) {
            std::cout << "ERROR: VNAV mode activation failed" << std::endl;
            return false;
        }
        
        // Test vertical guidance computation
        AircraftState test_state = createTestAircraftState();
        VerticalGuidanceCommand guidance = fms->computeVerticalGuidance(test_state);
        
        if (!guidance.guidance_valid) {
            std::cout << "ERROR: VNAV guidance computation failed" << std::endl;
            return false;
        }
        
        std::cout << "PASS: VNAV integration successful" << std::endl;
        return true;
    }
    
    /**
     * @brief Test autopilot mode logic with LNAV/VNAV modes
     */
    bool testAutopilotModeLogic() {
        std::cout << "Testing autopilot mode logic with FMS modes..." << std::endl;
        
        ModeLogic mode_logic(aircraft_config_);
        mode_logic.initialize();
        
        AircraftState test_state = createTestAircraftState();
        
        // Test LNAV mode command generation
        ControlCommands lnav_commands = mode_logic.generateCommands(test_state, AutopilotMode::LNAV, 180.0);
        
        // Verify LNAV commands are reasonable
        if (std::abs(lnav_commands.aileron) > 1.0 || std::abs(lnav_commands.rudder) > 1.0) {
            std::cout << "ERROR: LNAV commands out of range" << std::endl;
            return false;
        }
        
        // Test VNAV mode command generation
        ControlCommands vnav_commands = mode_logic.generateCommands(test_state, AutopilotMode::VNAV, 10000.0);
        
        // Verify VNAV commands are reasonable
        if (std::abs(vnav_commands.elevator) > 1.0) {
            std::cout << "ERROR: VNAV commands out of range" << std::endl;
            return false;
        }
        
        // Test combined LNAV/VNAV mode
        ControlCommands combined_commands = mode_logic.generateCommands(test_state, AutopilotMode::LNAV_VNAV, 180.0);
        
        // Verify combined commands control both lateral and longitudinal axes
        if (combined_commands.aileron == 0.0 && combined_commands.elevator == 0.0) {
            std::cout << "ERROR: Combined LNAV/VNAV mode not generating control commands" << std::endl;
            return false;
        }
        
        std::cout << "PASS: Autopilot mode logic with FMS modes successful" << std::endl;
        return true;
    }
    
    /**
     * @brief Test FMS timing performance for DO-178C compliance
     */
    bool testTimingPerformance() {
        std::cout << "Testing FMS timing performance..." << std::endl;
        
        auto fms = std::make_shared<FMSInterface>(aircraft_config_);
        fms->initialize();
        
        // Load flight plan and test timing
        FlightPlan test_plan = createTestFlightPlan();
        auto start_time = std::chrono::steady_clock::now();
        
        StatusCode result = fms->loadFlightPlan(test_plan);
        
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        
        if (result != StatusCode::OK) {
            std::cout << "ERROR: Flight plan loading failed" << std::endl;
            return false;
        }
        
        // Check timing requirements (should be well under 1 second for flight plan loading)
        if (duration.count() > 1000) {
            std::cout << "ERROR: Flight plan loading took too long: " << duration.count() << "ms" << std::endl;
            return false;
        }
        
        // Test guidance computation timing
        AircraftState test_state = createTestAircraftState();
        Position current_pos;
        current_pos.latitude_degrees = 40.0;
        current_pos.longitude_degrees = -74.0;
        current_pos.altitude_msl = 5000.0;
        current_pos.position_valid = true;
        
        fms->updateCurrentPosition(current_pos);
        fms->activateNavigationMode(FMSNavigationMode::LNAV);
        
        start_time = std::chrono::steady_clock::now();
        LateralGuidanceCommand guidance = fms->computeLateralGuidance(test_state);
        end_time = std::chrono::steady_clock::now();
        
        duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        
        // Guidance computation should be very fast (under 10ms)
        if (duration.count() > 10000) {
            std::cout << "ERROR: Guidance computation took too long: " << duration.count() << "μs" << std::endl;
            return false;
        }
        
        // Verify timing metrics are available
        std::map<std::string, double> timing_metrics = fms->getTimingMetrics();
        if (timing_metrics.empty()) {
            std::cout << "ERROR: No timing metrics available" << std::endl;
            return false;
        }
        
        std::cout << "PASS: Timing performance within requirements" << std::endl;
        return true;
    }
    
    /**
     * @brief Run all FMS integration tests
     */
    bool runAllTests() {
        std::cout << "=== FMS Integration Test Suite ===" << std::endl;
        
        bool all_passed = true;
        
        all_passed &= testFMSInitialization();
        all_passed &= testFlightPlanLoading();
        all_passed &= testLNAVIntegration();
        all_passed &= testVNAVIntegration();
        all_passed &= testAutopilotModeLogic();
        all_passed &= testTimingPerformance();
        
        std::cout << "\n=== Test Results ===" << std::endl;
        if (all_passed) {
            std::cout << "ALL TESTS PASSED - FMS integration ready for certification" << std::endl;
        } else {
            std::cout << "SOME TESTS FAILED - FMS integration requires fixes" << std::endl;
        }
        
        return all_passed;
    }

private:
    /**
     * @brief Create test flight plan for validation
     */
    FlightPlan createTestFlightPlan() {
        FlightPlan plan;
        plan.flight_plan_id = "TEST001";
        plan.departure_airport = "KJFK";
        plan.arrival_airport = "KLAX";
        plan.is_valid = true;
        plan.creation_time = std::chrono::steady_clock::now();
        
        // Add test waypoints
        Waypoint wp1;
        wp1.identifier = "JFK";
        wp1.position.latitude_degrees = 40.6413;
        wp1.position.longitude_degrees = -73.7781;
        wp1.position.altitude_msl = 1000.0;
        wp1.position.position_valid = true;
        wp1.type = WaypointType::AIRPORT;
        wp1.leg_type = LegType::INITIAL_FIX;
        plan.waypoints.push_back(wp1);
        
        Waypoint wp2;
        wp2.identifier = "HTO";
        wp2.position.latitude_degrees = 41.0;
        wp2.position.longitude_degrees = -74.0;
        wp2.position.altitude_msl = 5000.0;
        wp2.position.position_valid = true;
        wp2.type = WaypointType::GPS;
        wp2.leg_type = LegType::TRACK_TO_FIX;
        plan.waypoints.push_back(wp2);
        
        Waypoint wp3;
        wp3.identifier = "LAX";
        wp3.position.latitude_degrees = 34.0522;
        wp3.position.longitude_degrees = -118.2437;
        wp3.position.altitude_msl = 1000.0;
        wp3.position.position_valid = true;
        wp3.type = WaypointType::AIRPORT;
        wp3.leg_type = LegType::TRACK_TO_FIX;
        plan.waypoints.push_back(wp3);
        
        plan.total_distance_nm = 2445.0;  // Approximate distance JFK to LAX
        
        return plan;
    }
    
    /**
     * @brief Create test flight plan with altitude constraints for VNAV testing
     */
    FlightPlan createTestFlightPlanWithAltitudes() {
        FlightPlan plan = createTestFlightPlan();
        
        // Add altitude constraints to waypoints
        plan.waypoints[0].altitude_constraint = true;
        plan.waypoints[0].target_altitude = 1000.0;
        
        plan.waypoints[1].altitude_constraint = true;
        plan.waypoints[1].target_altitude = 10000.0;
        
        plan.waypoints[2].altitude_constraint = true;
        plan.waypoints[2].target_altitude = 1000.0;
        
        return plan;
    }
    
    /**
     * @brief Create test aircraft state for testing
     */
    AircraftState createTestAircraftState() {
        AircraftState state;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;  // Heading east
        state.airspeed = 200.0;
        state.altitude = 5000.0;
        state.angle_of_attack = 3.0;
        state.sideslip_angle = 0.0;
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        
        return state;
    }
    
    AircraftConfiguration aircraft_config_;
};

} // namespace ap

// Test main function
int main() {
    ap::FMSIntegrationTest test_suite;
    bool success = test_suite.runAllTests();
    
    return success ? 0 : 1;
}