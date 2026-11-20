#pragma once

#include "aircraft_configuration.h"
#include "ap_types.h"
#include "physical_channel_separation.h"
#include <memory>

namespace ap {
namespace test {

class TestUtils {
public:

static inline FCCPhysicalChannelConfiguration createPhysicalChannelConfiguration(
    int channel_id) {
    FCCPhysicalChannelConfiguration configuration;
    configuration.channel_id = channel_id;

    const std::string suffix = std::to_string(channel_id);
    configuration.power_supply.supply_id = "TEST_PSU_" + suffix;
    configuration.power_supply.supply_type = "PRIMARY";
    configuration.power_supply.voltage_nominal = 28.0;
    configuration.power_supply.current_max_amps = 20.0;
    configuration.power_supply.power_source = "TEST_POWER_SOURCE_" + suffix;
    configuration.power_supply.has_ups_backup = true;
    configuration.power_supply.holdover_time_ms = 500.0;

    configuration.processor.processor_id = "TEST_CPU_" + suffix;
    configuration.processor.processor_type =
        "TEST_PROCESSOR_TYPE_" + suffix;
    configuration.processor.manufacturer = "TEST_MANUFACTURER_" + suffix;
    configuration.processor.architecture = "TEST_ARCHITECTURE_" + suffix;
    configuration.processor.core_count = 4;
    configuration.processor.clock_speed_mhz = 1000.0;
    configuration.processor.memory_type = "ECC SDRAM";
    configuration.processor.memory_size_mb = 512;
    configuration.processor.has_ecc_memory = true;
    configuration.processor.has_watchdog = true;

    configuration.physical_location.location_id = "TEST_LOCATION_" + suffix;
    configuration.physical_location.avionics_bay =
        "TEST_BAY_" + suffix;
    configuration.physical_location.x_position_m =
        static_cast<double>(channel_id) * 2.0;
    configuration.physical_location.min_separation_m = 1.0;
    configuration.physical_location.cooling_zone =
        "TEST_COOLING_" + suffix;
    configuration.physical_location.fire_suppression = true;

    configuration.io_board.board_id = "TEST_IO_" + suffix;
    configuration.io_board.board_type = "TEST_FLIGHT_CONTROL_IO";
    configuration.io_board.supported_protocols = {"ARINC429", "AFDX"};
    configuration.io_board.input_channels = 16;
    configuration.io_board.output_channels = 8;
    configuration.io_board.galvanic_isolation = true;
    configuration.io_board.isolation_voltage = 500.0;
    return configuration;
}

static inline std::vector<FCCPhysicalChannelConfiguration>
createDualPhysicalChannelConfigurations() {
    return {
        createPhysicalChannelConfiguration(0),
        createPhysicalChannelConfiguration(1)
    };
}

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
