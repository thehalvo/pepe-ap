#pragma once

#include "aircraft_configuration.h"
#include "ap_types.h"
#include <memory>

namespace ap {
namespace test {

class TestUtils {
public:

// Create a standard test aircraft configuration
static inline AircraftConfiguration createTestAircraftConfiguration() {
    AircraftConfiguration config;

    // Basic aircraft parameters
    config.aircraft_id = "TEST-001";
    config.name = "Test Aircraft";
    config.max_altitude = 45000.0;

    // Envelope limits
    config.envelope_limits.max_operating_speed = 350.0;
    config.envelope_limits.vmo_overspeed_margin_knots = 5.0;

    config.envelope_limits.min_speed_knots = {80.0, 70.0};    // soft, hard
    config.envelope_limits.max_speed_knots = {340.0, 350.0};  // soft, hard

    config.envelope_limits.max_aoa_deg = {15.0, 18.0};        // soft, hard
    config.envelope_limits.min_aoa_deg = {-10.0, -15.0};     // soft, hard
    config.envelope_limits.aoa_control_accuracy_deg = 0.5;

    config.envelope_limits.max_bank_angle_deg = {45.0, 60.0}; // soft, hard

    config.envelope_limits.max_pitch_up_deg = {20.0, 25.0};   // soft, hard
    config.envelope_limits.max_pitch_down_deg = {-15.0, -20.0}; // soft, hard

    config.envelope_limits.max_load_factor_g = {2.0, 2.5};    // soft, hard
    config.envelope_limits.min_load_factor_g = {-1.0, -1.5};  // soft, hard

    // Stall protection parameters
    config.stall_params.base_stall_aoa_deg = 14.0;
    config.stall_params.base_stall_speed_kts = 100.0;
    config.stall_params.warning_margin_deg = 3.0;
    config.stall_params.protection_margin_deg = 2.0;
    config.stall_params.max_stick_shaker_intensity = 1.0;
    config.stall_params.max_stick_pusher_force = 1.0;

    // Control law parameters
    config.control_law_params.max_pitch_rate_deg_s = 5.0;
    config.control_law_params.max_roll_rate_deg_s = 10.0;
    config.control_law_params.max_yaw_rate_deg_s = 5.0;

    // Performance requirements
    config.max_climb_rate = 6000.0;
    config.max_descent_rate = 4000.0;
    config.mode_params.default_turn_rate_deg_s = 3.0;

    return config;
}

// Create a standard test aircraft state
static inline AircraftState createTestAircraftState() {
    AircraftState state;
    
    // Basic flight state
    state.attitude.pitch = 2.5;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 45.0;
    
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;
    
    state.nx = 0.0;
    state.ny = 0.0;
    state.nz = 1.0;
    
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 2.0;
    state.sideslip_angle = 0.0;
    
    state.position.latitude = 47.6062;
    state.position.longitude = -122.3321;
    state.position.altitude = 10000.0;
    
    state.radar_altitude = 10000.0;
    state.vertical_speed = 0.0;
    state.ground_speed = 245.0;
    state.track = 45.0;
    
    state.on_ground = false;
    state.gear_down = false;
    state.flaps_configured = false;
    state.flap_position_deg = 0.0;
    state.weight_kg = 65000.0;
    state.mach_number = 0.38;
    
    // Reference speeds
    state.vref_landing = 135.0;
    state.vstall_current = 120.0;
    state.vfe_current = 250.0;
    state.vle = 280.0;
    state.vlo_extend = 270.0;
    state.vlo_retract = 235.0;
    
    // Add vmo for speed protection tests
    state.vmo = 340.0;
    
    return state;
}

}; // class TestUtils

// Certification test macros
#define AP_TEST_REQUIREMENT_TRACE(req_id, description) \
    std::cout << "[REQUIREMENT] " << req_id << ": " << description << std::endl;

} // namespace test
} // namespace ap