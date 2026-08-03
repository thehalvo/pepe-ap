#include "aircraft_configuration.h"
#include <iostream>
#include <fstream>
#include <stdexcept>

namespace ap {

// AircraftConfiguration constructor based on type
AircraftConfiguration::AircraftConfiguration(AircraftType aircraft_type) : 
    type(aircraft_type) {
    
    // Set default name based on type
    switch (aircraft_type) {
        case AircraftType::GENERIC_NARROW_BODY:
            name = "Generic Narrow Body";
            aircraft_id = "NB-001";
            break;
        case AircraftType::GENERIC_WIDE_BODY:
            name = "Generic Wide Body";
            aircraft_id = "WB-001";
            break;
        case AircraftType::GENERIC_REGIONAL:
            name = "Generic Regional Jet";
            aircraft_id = "RJ-001";
            break;
        case AircraftType::GENERIC_BUSINESS:
            name = "Generic Business Jet";
            aircraft_id = "BJ-001";
            break;
        case AircraftType::GENERIC_COMMUTER:
            name = "Generic Commuter";
            aircraft_id = "CM-001";
            break;
        case AircraftType::CUSTOM:
            name = "Custom Aircraft";
            aircraft_id = "CUSTOM";
            break;
    }
}

// Singleton instance getter
AircraftConfigurationManager& AircraftConfigurationManager::getInstance() {
    static AircraftConfigurationManager instance;
    return instance;
}

// Constructor - initializes default configurations
AircraftConfigurationManager::AircraftConfigurationManager() {
    initializeDefaultConfigurations();
    // Set default configuration
    current_config_ = configurations_[AircraftType::GENERIC_NARROW_BODY];
}

// Initialize default configurations for supported aircraft types
void AircraftConfigurationManager::initializeDefaultConfigurations() {
    // Generic Narrow Body Aircraft (similar to Boeing 737 or Airbus A320)
    AircraftConfiguration narrow_body(AircraftType::GENERIC_NARROW_BODY);
    narrow_body.mass_kg = 65000.0;
    narrow_body.wing_area_m2 = 125.0;
    narrow_body.wing_span_m = 35.8;
    narrow_body.mean_aerodynamic_chord_m = 4.2;
    
    // Set control law parameters
    narrow_body.control_law_params.pitch_attitude = {1.0, 0.1, 0.2};
    narrow_body.control_law_params.roll_attitude = {1.5, 0.1, 0.3};
    narrow_body.control_law_params.yaw_damper = {1.0, 0.0, 0.2};
    narrow_body.control_law_params.altitude_hold = {0.5, 0.05, 0.1};
    narrow_body.control_law_params.heading_hold = {0.8, 0.05, 0.1};
    
    // Set envelope limits
    narrow_body.envelope_limits.min_speed_knots = {1.3 * 120.0, 1.2 * 120.0}; // 1.3Vs, 1.2Vs
    narrow_body.envelope_limits.max_speed_knots = {330.0, 340.0}; // VMO
    narrow_body.envelope_limits.max_operating_speed = 340.0;
    narrow_body.envelope_limits.max_aoa_deg = {8.0, 10.0};
    narrow_body.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
    
    // Set stall protection parameters
    narrow_body.stall_params.base_stall_aoa_deg = 14.5;
    narrow_body.stall_params.base_stall_speed_kts = 135.0;
    narrow_body.stall_params.warning_margin_deg = 3.0;
    narrow_body.stall_params.protection_margin_deg = 2.0;
    
    // Add to configurations map
    configurations_[AircraftType::GENERIC_NARROW_BODY] = narrow_body;
    
    // Generic Wide Body Aircraft (similar to Boeing 777 or Airbus A330)
    AircraftConfiguration wide_body(AircraftType::GENERIC_WIDE_BODY);
    wide_body.mass_kg = 180000.0;
    wide_body.wing_area_m2 = 325.0;
    wide_body.wing_span_m = 60.0;
    wide_body.mean_aerodynamic_chord_m = 6.5;
    
    // Set control law parameters
    wide_body.control_law_params.pitch_attitude = {0.8, 0.08, 0.15};
    wide_body.control_law_params.roll_attitude = {1.2, 0.08, 0.2};
    wide_body.control_law_params.yaw_damper = {0.8, 0.0, 0.15};
    wide_body.control_law_params.altitude_hold = {0.4, 0.04, 0.08};
    wide_body.control_law_params.heading_hold = {0.6, 0.04, 0.08};
    
    // Set envelope limits
    wide_body.envelope_limits.min_speed_knots = {1.3 * 140.0, 1.2 * 140.0}; // 1.3Vs, 1.2Vs
    wide_body.envelope_limits.max_speed_knots = {330.0, 340.0}; // VMO
    wide_body.envelope_limits.max_operating_speed = 340.0;
    wide_body.envelope_limits.max_aoa_deg = {7.5, 9.5};
    wide_body.envelope_limits.max_bank_angle_deg = {25.0, 30.0};
    
    // Set stall protection parameters
    wide_body.stall_params.base_stall_aoa_deg = 15.0;
    wide_body.stall_params.warning_margin_deg = 3.5;
    wide_body.stall_params.protection_margin_deg = 2.5;
    
    // Add to configurations map
    configurations_[AircraftType::GENERIC_WIDE_BODY] = wide_body;
    
    // Generic Regional Jet (similar to Embraer E175 or CRJ-900)
    AircraftConfiguration regional(AircraftType::GENERIC_REGIONAL);
    regional.mass_kg = 35000.0;
    regional.wing_area_m2 = 80.0;
    regional.wing_span_m = 28.0;
    regional.mean_aerodynamic_chord_m = 3.0;
    
    // Set control law parameters
    regional.control_law_params.pitch_attitude = {1.2, 0.15, 0.25};
    regional.control_law_params.roll_attitude = {1.8, 0.15, 0.35};
    regional.control_law_params.yaw_damper = {1.2, 0.0, 0.25};
    regional.control_law_params.altitude_hold = {0.6, 0.06, 0.12};
    regional.control_law_params.heading_hold = {1.0, 0.06, 0.12};
    
    // Set envelope limits
    regional.envelope_limits.min_speed_knots = {1.3 * 110.0, 1.2 * 110.0}; // 1.3Vs, 1.2Vs
    regional.envelope_limits.max_speed_knots = {320.0, 330.0}; // VMO
    regional.envelope_limits.max_operating_speed = 330.0;
    regional.envelope_limits.max_aoa_deg = {9.0, 11.0};
    regional.envelope_limits.max_bank_angle_deg = {35.0, 40.0};
    
    // Set stall protection parameters
    regional.stall_params.base_stall_aoa_deg = 14.0;
    regional.stall_params.warning_margin_deg = 3.0;
    regional.stall_params.protection_margin_deg = 2.0;
    
    // Add to configurations map
    configurations_[AircraftType::GENERIC_REGIONAL] = regional;
    
    // Generic Business Jet (similar to Gulfstream G550 or Bombardier Global)
    AircraftConfiguration business(AircraftType::GENERIC_BUSINESS);
    business.mass_kg = 25000.0;
    business.wing_area_m2 = 60.0;
    business.wing_span_m = 27.0;
    business.mean_aerodynamic_chord_m = 2.5;
    
    // Set control law parameters
    business.control_law_params.pitch_attitude = {1.4, 0.18, 0.3};
    business.control_law_params.roll_attitude = {2.0, 0.18, 0.4};
    business.control_law_params.yaw_damper = {1.4, 0.0, 0.3};
    business.control_law_params.altitude_hold = {0.7, 0.07, 0.14};
    business.control_law_params.heading_hold = {1.2, 0.07, 0.14};
    
    // Set envelope limits
    business.envelope_limits.min_speed_knots = {1.3 * 100.0, 1.2 * 100.0}; // 1.3Vs, 1.2Vs
    business.envelope_limits.max_speed_knots = {340.0, 350.0}; // VMO
    business.envelope_limits.max_operating_speed = 350.0;
    business.envelope_limits.max_aoa_deg = {10.0, 12.0};
    business.envelope_limits.max_bank_angle_deg = {40.0, 45.0};
    
    // Set stall protection parameters
    business.stall_params.base_stall_aoa_deg = 13.5;
    business.stall_params.warning_margin_deg = 3.0;
    business.stall_params.protection_margin_deg = 2.0;
    
    // Add to configurations map
    configurations_[AircraftType::GENERIC_BUSINESS] = business;
    
    // Generic Commuter/Turboprop (similar to ATR-72 or Dash 8)
    AircraftConfiguration commuter(AircraftType::GENERIC_COMMUTER);
    commuter.mass_kg = 20000.0;
    commuter.wing_area_m2 = 65.0;
    commuter.wing_span_m = 27.0;
    commuter.mean_aerodynamic_chord_m = 2.5;
    
    // Set control law parameters
    commuter.control_law_params.pitch_attitude = {1.3, 0.16, 0.28};
    commuter.control_law_params.roll_attitude = {1.9, 0.16, 0.38};
    commuter.control_law_params.yaw_damper = {1.3, 0.0, 0.28};
    commuter.control_law_params.altitude_hold = {0.65, 0.065, 0.13};
    commuter.control_law_params.heading_hold = {1.1, 0.065, 0.13};
    
    // Set envelope limits
    commuter.envelope_limits.min_speed_knots = {1.3 * 90.0, 1.2 * 90.0}; // 1.3Vs, 1.2Vs
    commuter.envelope_limits.max_speed_knots = {270.0, 280.0}; // VMO
    commuter.envelope_limits.max_operating_speed = 280.0;
    commuter.envelope_limits.max_aoa_deg = {11.0, 13.0};
    commuter.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
    
    // Set stall protection parameters
    commuter.stall_params.base_stall_aoa_deg = 13.0;
    commuter.stall_params.warning_margin_deg = 3.0;
    commuter.stall_params.protection_margin_deg = 2.0;
    
    // Add to configurations map
    configurations_[AircraftType::GENERIC_COMMUTER] = commuter;
}

// Load configuration for a specific aircraft type
bool AircraftConfigurationManager::loadConfiguration(AircraftType type) {
    auto it = configurations_.find(type);
    if (it != configurations_.end()) {
        current_config_ = it->second;
        return true;
    }
    return false;
}

// Load configuration from a file (future implementation)
bool AircraftConfigurationManager::loadConfigurationFromFile(const std::string& filename) {
    // TODO: Implement configuration loading from JSON/XML file
    // This is a placeholder for future implementation
    std::cerr << "Loading from file not yet implemented: " << filename << std::endl;
    return false;
}

// Get the current aircraft configuration
const AircraftConfiguration& AircraftConfigurationManager::getConfiguration() const {
    return current_config_;
}

// Set a custom aircraft configuration
void AircraftConfigurationManager::setCustomConfiguration(const AircraftConfiguration& config) {
    // Make a copy and ensure it's marked as custom
    current_config_ = config;
    current_config_.type = AircraftType::CUSTOM;
    current_config_.name = "Custom Aircraft";
    
    // Also store in configurations map
    configurations_[AircraftType::CUSTOM] = current_config_;
}

// Register a new aircraft configuration
void AircraftConfigurationManager::registerConfiguration(AircraftType type, const AircraftConfiguration& config) {
    configurations_[type] = config;
}

} // namespace ap
