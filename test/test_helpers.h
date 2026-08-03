/**
 * @file test_helpers.h
 * @brief Test helper functions for stall protection and FEP unit tests
 *
 * Provides factory functions for creating test aircraft configurations
 * and aircraft states with sensible default values for unit testing.
 */

#pragma once

#include "aircraft_configuration.h"
#include "ap_types.h"

namespace ap {
namespace test {

/**
 * @brief Create a standard test aircraft configuration
 * @return AircraftConfiguration with default test values
 */
inline AircraftConfiguration createTestAircraftConfig() {
    AircraftConfiguration config;

    // Basic aircraft parameters
    config.aircraft_id = "TEST-001";
    config.name = "Test Aircraft";
    config.max_altitude = 45000.0;
    config.mass_kg = 70000.0;
    config.mtow_kg = 79000.0;
    config.wing_area_m2 = 122.0;

    // Envelope limits
    config.envelope_limits.max_operating_speed = 350.0;
    config.envelope_limits.vmo_overspeed_margin_knots = 5.0;

    config.envelope_limits.min_speed_knots = {80.0, 70.0};
    config.envelope_limits.max_speed_knots = {340.0, 350.0};

    config.envelope_limits.max_aoa_deg = {15.0, 18.0};
    config.envelope_limits.min_aoa_deg = {-10.0, -15.0};
    config.envelope_limits.aoa_control_accuracy_deg = 0.5;

    config.envelope_limits.max_bank_angle_deg = {45.0, 60.0};

    config.envelope_limits.max_pitch_up_deg = {20.0, 25.0};
    config.envelope_limits.max_pitch_down_deg = {-15.0, -20.0};

    config.envelope_limits.max_load_factor_g = {2.0, 2.5};
    config.envelope_limits.min_load_factor_g = {-1.0, -1.5};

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

/**
 * @brief Create a default aircraft state for testing
 * @return AircraftState with sensible default values for cruise flight
 */
inline AircraftState createDefaultAircraftState() {
    AircraftState state;

    // Attitude
    state.attitude.pitch = 2.5;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 45.0;

    // Rates
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;

    // Load factors
    state.nx = 0.0;
    state.ny = 0.0;
    state.nz = 1.0;

    // Air data
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 2.0;
    state.sideslip_angle = 0.0;
    state.vertical_speed = 0.0;

    // Position
    state.position.latitude = 47.6062;
    state.position.longitude = -122.3321;
    state.position.altitude = 10000.0;

    // Velocities
    state.velocity_x = 250.0;
    state.velocity_y = 0.0;
    state.velocity_z = 0.0;

    // Weight and configuration
    state.weight_kg = 70000.0;
    state.flap_position_deg = 0.0;
    state.gear_extended = false;

    // Sensor status (all sensors valid by default)
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_computed_valid = false;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.airspeed_secondary_valid = true;
    state.sensor_status.airspeed_standby_valid = true;
    state.sensor_status.all_aoa_invalid = false;
    state.sensor_status.any_airspeed_valid = true;

    // SR-SP-05: Triplex AoA sensor values (default to same as angle_of_attack)
    state.sensor_status.aoa_primary_deg = state.angle_of_attack;
    state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
    state.sensor_status.aoa_tertiary_deg = 0.0;  // Tertiary not installed by default
    state.sensor_status.aoa_computed_deg = 0.0;

    // AoA sensor quality factors
    state.sensor_status.aoa_primary_quality = 1.0;
    state.sensor_status.aoa_secondary_quality = 1.0;
    state.sensor_status.aoa_tertiary_quality = 0.0;

    return state;
}

/**
 * @brief Create an aircraft state with approach to stall conditions
 * @return AircraftState configured for stall testing
 */
inline AircraftState createApproachToStallState() {
    AircraftState state = createDefaultAircraftState();

    state.airspeed = 110.0;  // Near stall speed
    state.angle_of_attack = 12.0;  // High AoA
    state.attitude.pitch = 10.0;
    state.pitch_rate = 2.0;  // Slight nose up

    return state;
}

/**
 * @brief Create an aircraft state at stall conditions
 * @return AircraftState configured at stall
 */
inline AircraftState createStalledState() {
    AircraftState state = createDefaultAircraftState();

    state.airspeed = 95.0;  // Below stall speed
    state.angle_of_attack = 16.0;  // Beyond stall AoA
    state.attitude.pitch = 15.0;
    state.pitch_rate = 3.0;  // Nose up increasing

    return state;
}

} // namespace test
} // namespace ap
