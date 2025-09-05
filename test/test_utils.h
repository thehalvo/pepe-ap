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
    config.aircraft_type = "Test Aircraft";
    config.max_operating_altitude = 45000.0;
    config.max_operating_speed = 350.0; // VMO
    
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
    config.stall_protection_params.aoa_margin_deg = 3.0;
    config.stall_protection_params.speed_margin_knots = 5.0;
    config.stall_protection_params.stick_shaker_enabled = true;
    config.stall_protection_params.stick_pusher_enabled = true;
    config.stall_protection_params.warning_time_sec = 3.0;
    config.stall_protection_params.pusher_delay_sec = 1.0;
    
    // Sensor configuration
    config.sensor_config.num_aoa_sensors = 2;
    config.sensor_config.num_pitot_sensors = 3;
    config.sensor_config.num_static_sensors = 3;
    config.sensor_config.num_inertial_sensors = 3;
    config.sensor_config.sensor_update_rate_hz = 50.0;
    config.sensor_config.sensor_fault_threshold_sec = 0.5;
    
    // Control limits
    config.control_limits.max_elevator_deflection_deg = 25.0;
    config.control_limits.max_aileron_deflection_deg = 30.0;
    config.control_limits.max_rudder_deflection_deg = 30.0;
    config.control_limits.max_elevator_rate_deg_per_sec = 60.0;
    config.control_limits.max_aileron_rate_deg_per_sec = 80.0;
    config.control_limits.max_rudder_rate_deg_per_sec = 60.0;
    
    // Performance parameters
    config.performance_params.max_climb_rate_fpm = 6000.0;
    config.performance_params.max_descent_rate_fpm = 4000.0;
    config.performance_params.max_turn_rate_deg_per_sec = 3.0;
    config.performance_params.service_ceiling = 43000.0;
    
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