#include "sensor_reasonableness_bounds.h"
#include <fstream>
#include <sstream>
#include <cmath>
#include <iostream>

namespace ap {

SensorReasonablenessBounds::SensorReasonablenessBounds() {
    initializeDefaultBounds();
}

void SensorReasonablenessBounds::initializeDefaultBounds() {
    initializeAirspeedBounds();
    initializeAltitudeBounds();
    initializeAttitudeBounds();
    initializeAngularRateBounds();
    initializeAccelerationBounds();
    initializeAoABounds();
    initializeGPSBounds();
}

void SensorReasonablenessBounds::initializeAirspeedBounds() {
    // Default airspeed bounds for transport category aircraft
    ParameterBounds airspeed_bounds;
    airspeed_bounds.min_value = 40.0;              // Min 40 knots (stall warning)
    airspeed_bounds.max_value = 500.0;             // Max 500 knots (overspeed)
    airspeed_bounds.max_rate_of_change = 20.0;     // 20 knots/second max change
    airspeed_bounds.max_acceleration = 5.0;         // 5 knots/s² max acceleration
    airspeed_bounds.rate_limiting_enabled = true;
    airspeed_bounds.acceleration_limiting_enabled = true;
    airspeed_bounds.units = "knots";
    
    default_bounds_["airspeed"] = airspeed_bounds;
    
    // Phase-specific bounds
    ParameterBounds takeoff_bounds = airspeed_bounds;
    takeoff_bounds.min_value = 0.0;  // Allow ground roll
    takeoff_bounds.max_value = 250.0; // Lower max during takeoff
    setPhaseSpecificBounds("airspeed", FlightPhase::TAKEOFF, takeoff_bounds);
    
    ParameterBounds approach_bounds = airspeed_bounds;
    approach_bounds.min_value = 50.0;  // Higher min for approach
    approach_bounds.max_value = 200.0; // Lower max for approach
    approach_bounds.max_rate_of_change = 10.0; // More restrictive rate
    setPhaseSpecificBounds("airspeed", FlightPhase::APPROACH, approach_bounds);
}

void SensorReasonablenessBounds::initializeAltitudeBounds() {
    // Default altitude bounds
    ParameterBounds altitude_bounds;
    altitude_bounds.min_value = -1000.0;           // Below sea level airports
    altitude_bounds.max_value = 50000.0;           // Service ceiling
    altitude_bounds.max_rate_of_change = 6000.0;   // 6000 fpm max climb/descent
    altitude_bounds.max_acceleration = 500.0;       // 500 fpm/s acceleration
    altitude_bounds.rate_limiting_enabled = true;
    altitude_bounds.acceleration_limiting_enabled = true;
    altitude_bounds.units = "feet";
    
    default_bounds_["altitude"] = altitude_bounds;
    
    // Phase-specific bounds
    ParameterBounds cruise_bounds = altitude_bounds;
    cruise_bounds.max_rate_of_change = 2000.0; // More restrictive in cruise
    setPhaseSpecificBounds("altitude", FlightPhase::CRUISE, cruise_bounds);
}

void SensorReasonablenessBounds::initializeAttitudeBounds() {
    // Pitch bounds
    ParameterBounds pitch_bounds;
    pitch_bounds.min_value = -30.0;              // Max pitch down
    pitch_bounds.max_value = 30.0;               // Max pitch up
    pitch_bounds.max_rate_of_change = 10.0;      // 10 deg/s max pitch rate
    pitch_bounds.max_acceleration = 5.0;          // 5 deg/s² max
    pitch_bounds.rate_limiting_enabled = true;
    pitch_bounds.acceleration_limiting_enabled = true;
    pitch_bounds.units = "degrees";
    
    default_bounds_["pitch"] = pitch_bounds;
    
    // Roll bounds
    ParameterBounds roll_bounds;
    roll_bounds.min_value = -60.0;               // Max bank angle
    roll_bounds.max_value = 60.0;                // Max bank angle
    roll_bounds.max_rate_of_change = 20.0;       // 20 deg/s max roll rate
    roll_bounds.max_acceleration = 10.0;         // 10 deg/s² max
    roll_bounds.rate_limiting_enabled = true;
    roll_bounds.acceleration_limiting_enabled = true;
    roll_bounds.units = "degrees";
    
    default_bounds_["roll"] = roll_bounds;
    
    // Heading bounds
    ParameterBounds heading_bounds;
    heading_bounds.min_value = 0.0;
    heading_bounds.max_value = 360.0;
    heading_bounds.max_rate_of_change = 30.0;    // 30 deg/s max turn rate
    heading_bounds.max_acceleration = 10.0;       // 10 deg/s² max
    heading_bounds.rate_limiting_enabled = true;
    heading_bounds.acceleration_limiting_enabled = false; // Heading wraps
    heading_bounds.units = "degrees";
    
    default_bounds_["heading"] = heading_bounds;
}

void SensorReasonablenessBounds::initializeAngularRateBounds() {
    // Pitch rate bounds
    ParameterBounds pitch_rate_bounds;
    pitch_rate_bounds.min_value = -10.0;         // deg/s
    pitch_rate_bounds.max_value = 10.0;          // deg/s
    pitch_rate_bounds.max_rate_of_change = 5.0;  // deg/s²
    pitch_rate_bounds.rate_limiting_enabled = true;
    pitch_rate_bounds.units = "degrees/second";
    
    default_bounds_["pitch_rate"] = pitch_rate_bounds;
    
    // Roll rate bounds
    ParameterBounds roll_rate_bounds;
    roll_rate_bounds.min_value = -20.0;          // deg/s
    roll_rate_bounds.max_value = 20.0;           // deg/s
    roll_rate_bounds.max_rate_of_change = 10.0;  // deg/s²
    roll_rate_bounds.rate_limiting_enabled = true;
    roll_rate_bounds.units = "degrees/second";
    
    default_bounds_["roll_rate"] = roll_rate_bounds;
    
    // Yaw rate bounds
    ParameterBounds yaw_rate_bounds;
    yaw_rate_bounds.min_value = -30.0;           // deg/s
    yaw_rate_bounds.max_value = 30.0;            // deg/s
    yaw_rate_bounds.max_rate_of_change = 10.0;   // deg/s²
    yaw_rate_bounds.rate_limiting_enabled = true;
    yaw_rate_bounds.units = "degrees/second";
    
    default_bounds_["yaw_rate"] = yaw_rate_bounds;
}

void SensorReasonablenessBounds::initializeAccelerationBounds() {
    // Nx (longitudinal) acceleration bounds
    ParameterBounds nx_bounds;
    nx_bounds.min_value = -1.5;                  // g units
    nx_bounds.max_value = 1.5;                   // g units
    nx_bounds.max_rate_of_change = 1.0;          // g/s
    nx_bounds.rate_limiting_enabled = true;
    nx_bounds.units = "g";
    
    default_bounds_["nx"] = nx_bounds;
    
    // Ny (lateral) acceleration bounds
    ParameterBounds ny_bounds;
    ny_bounds.min_value = -1.0;                  // g units
    ny_bounds.max_value = 1.0;                   // g units
    ny_bounds.max_rate_of_change = 0.5;          // g/s
    ny_bounds.rate_limiting_enabled = true;
    ny_bounds.units = "g";
    
    default_bounds_["ny"] = ny_bounds;
    
    // Nz (vertical) acceleration bounds
    ParameterBounds nz_bounds;
    nz_bounds.min_value = -1.0;                  // g units (negative is up)
    nz_bounds.max_value = 2.5;                   // g units
    nz_bounds.max_rate_of_change = 2.0;          // g/s
    nz_bounds.rate_limiting_enabled = true;
    nz_bounds.units = "g";
    
    default_bounds_["nz"] = nz_bounds;
}

void SensorReasonablenessBounds::initializeAoABounds() {
    // Angle of Attack bounds
    ParameterBounds aoa_bounds;
    aoa_bounds.min_value = -10.0;                // degrees
    aoa_bounds.max_value = 25.0;                 // degrees (near stall)
    aoa_bounds.max_rate_of_change = 5.0;         // deg/s
    aoa_bounds.max_acceleration = 2.0;           // deg/s²
    aoa_bounds.rate_limiting_enabled = true;
    aoa_bounds.acceleration_limiting_enabled = true;
    aoa_bounds.units = "degrees";
    
    default_bounds_["angle_of_attack"] = aoa_bounds;
    
    // Phase-specific AoA bounds
    ParameterBounds approach_aoa = aoa_bounds;
    approach_aoa.max_value = 20.0;  // Lower max AoA during approach
    setPhaseSpecificBounds("angle_of_attack", FlightPhase::APPROACH, approach_aoa);
}

void SensorReasonablenessBounds::initializeGPSBounds() {
    // GPS latitude bounds
    ParameterBounds lat_bounds;
    lat_bounds.min_value = -90.0;                // degrees
    lat_bounds.max_value = 90.0;                 // degrees
    lat_bounds.max_rate_of_change = 0.1;         // deg/s (at reasonable speeds)
    lat_bounds.rate_limiting_enabled = true;
    lat_bounds.units = "degrees";
    
    default_bounds_["gps_latitude"] = lat_bounds;
    
    // GPS longitude bounds
    ParameterBounds lon_bounds;
    lon_bounds.min_value = -180.0;               // degrees
    lon_bounds.max_value = 180.0;                // degrees
    lon_bounds.max_rate_of_change = 0.1;         // deg/s (at reasonable speeds)
    lon_bounds.rate_limiting_enabled = true;
    lon_bounds.units = "degrees";
    
    default_bounds_["gps_longitude"] = lon_bounds;
    
    // GPS altitude bounds
    ParameterBounds gps_alt_bounds;
    gps_alt_bounds.min_value = -1000.0;          // meters below sea level
    gps_alt_bounds.max_value = 15000.0;          // meters (50,000 ft)
    gps_alt_bounds.max_rate_of_change = 30.0;    // m/s (6000 fpm)
    gps_alt_bounds.rate_limiting_enabled = true;
    gps_alt_bounds.units = "meters";
    
    default_bounds_["gps_altitude"] = gps_alt_bounds;
}

void SensorReasonablenessBounds::setParameterBounds(const std::string& parameter_name, 
                                                   const ParameterBounds& bounds) {
    std::lock_guard<std::mutex> lock(mutex_);
    default_bounds_[parameter_name] = bounds;
}

void SensorReasonablenessBounds::setPhaseSpecificBounds(const std::string& parameter_name,
                                                        FlightPhase phase,
                                                        const ParameterBounds& bounds) {
    std::lock_guard<std::mutex> lock(mutex_);
    phase_specific_bounds_[phase][parameter_name] = bounds;
}

std::optional<SensorReasonablenessBounds::ParameterBounds> 
SensorReasonablenessBounds::getParameterBounds(const std::string& parameter_name,
                                               FlightPhase phase) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check phase-specific bounds first
    auto phase_it = phase_specific_bounds_.find(phase);
    if (phase_it != phase_specific_bounds_.end()) {
        auto param_it = phase_it->second.find(parameter_name);
        if (param_it != phase_it->second.end()) {
            return param_it->second;
        }
    }
    
    // Fall back to default bounds
    auto default_it = default_bounds_.find(parameter_name);
    if (default_it != default_bounds_.end()) {
        return default_it->second;
    }
    
    return std::nullopt;
}

SensorReasonablenessBounds::ReasonablenessCheckResult 
SensorReasonablenessBounds::checkReasonableness(const std::string& parameter_name,
                                               double current_value,
                                               double previous_value,
                                               double dt,
                                               FlightPhase phase) const {
    ReasonablenessCheckResult result;
    result.actual_value = current_value;
    result.overall_reasonable = true;
    
    auto bounds_opt = getParameterBounds(parameter_name, phase);
    if (!bounds_opt) {
        result.overall_reasonable = false;
        result.failure_reason = "No bounds defined for parameter: " + parameter_name;
        return result;
    }
    
    const auto& bounds = bounds_opt.value();
    
    // Check value bounds
    result.value_in_bounds = isValueInBounds(current_value, bounds);
    if (!result.value_in_bounds) {
        result.overall_reasonable = false;
        result.failure_reason = "Value " + std::to_string(current_value) + 
                               " outside bounds [" + std::to_string(bounds.min_value) + 
                               ", " + std::to_string(bounds.max_value) + "]";
    }
    
    // Check rate of change if enabled
    if (bounds.rate_limiting_enabled && dt > 0.0) {
        const double delta = current_value - previous_value;
        const double change = parameter_name == "heading" ? std::remainder(delta, 360.0) : delta;
        result.actual_rate = change / dt;
        const double measurement_tolerance = bounds.units == "knots" ? 1.0 : 0.0;
        result.rate_in_bounds = std::abs(result.actual_rate) <= bounds.max_rate_of_change ||
                                std::abs(change) <= measurement_tolerance;

        if (!result.rate_in_bounds) {
            result.overall_reasonable = false;
            if (result.failure_reason.empty()) {
                result.failure_reason = "Rate of change " + std::to_string(result.actual_rate) + 
                                      " exceeds limit " + std::to_string(bounds.max_rate_of_change);
            }
        }
    } else {
        result.rate_in_bounds = true;
        result.actual_rate = 0.0;
    }
    
    // Check acceleration if enabled (would need previous rate for this)
    result.acceleration_in_bounds = true;  // Simplified for now
    result.actual_acceleration = 0.0;
    
    return result;
}

std::map<std::string, SensorReasonablenessBounds::ReasonablenessCheckResult> 
SensorReasonablenessBounds::checkAllSensorData(const SensorData& sensor_data,
                                              const SensorData& previous_data,
                                              double dt,
                                              FlightPhase phase) const {
    std::map<std::string, ReasonablenessCheckResult> results;
    
    // Check airspeed
    if (sensor_data.airspeed_valid) {
        results["airspeed"] = checkReasonableness(
            "airspeed",
            sensor_data.airspeed_knots,
            previous_data.airspeed_valid ? previous_data.airspeed_knots : sensor_data.airspeed_knots,
            previous_data.airspeed_valid ? dt : 0.0,
            phase);
    }
    
    // Check altitude
    if (sensor_data.altitude_valid) {
        results["altitude"] = checkReasonableness(
            "altitude",
            sensor_data.altitude_ft,
            previous_data.altitude_valid ? previous_data.altitude_ft : sensor_data.altitude_ft,
            previous_data.altitude_valid ? dt : 0.0,
            phase);
    }
    
    // Check attitude
    if (sensor_data.attitude_valid) {
        results["pitch"] = checkReasonableness(
            "pitch",
            sensor_data.attitude.pitch,
            previous_data.attitude_valid ? previous_data.attitude.pitch : sensor_data.attitude.pitch,
            previous_data.attitude_valid ? dt : 0.0,
            phase);

        results["roll"] = checkReasonableness(
            "roll",
            sensor_data.attitude.roll,
            previous_data.attitude_valid ? previous_data.attitude.roll : sensor_data.attitude.roll,
            previous_data.attitude_valid ? dt : 0.0,
            phase);

        results["heading"] = checkReasonableness(
            "heading",
            sensor_data.attitude.yaw,
            previous_data.attitude_valid ? previous_data.attitude.yaw : sensor_data.attitude.yaw,
            previous_data.attitude_valid ? dt : 0.0,
            phase);
    }

    // Check angle of attack
    if (sensor_data.aoa_valid) {
        results["angle_of_attack"] = checkReasonableness(
            "angle_of_attack",
            sensor_data.aoa_deg,
            previous_data.aoa_valid ? previous_data.aoa_deg : sensor_data.aoa_deg,
            previous_data.aoa_valid ? dt : 0.0,
            phase);
    }

    // Check angular rates
    if (sensor_data.rates_valid) {
        results["pitch_rate"] = checkReasonableness(
            "pitch_rate",
            sensor_data.state.pitch_rate,
            previous_data.rates_valid ? previous_data.state.pitch_rate : sensor_data.state.pitch_rate,
            previous_data.rates_valid ? dt : 0.0,
            phase);

        results["roll_rate"] = checkReasonableness(
            "roll_rate",
            sensor_data.state.roll_rate,
            previous_data.rates_valid ? previous_data.state.roll_rate : sensor_data.state.roll_rate,
            previous_data.rates_valid ? dt : 0.0,
            phase);

        results["yaw_rate"] = checkReasonableness(
            "yaw_rate",
            sensor_data.state.yaw_rate,
            previous_data.rates_valid ? previous_data.state.yaw_rate : sensor_data.state.yaw_rate,
            previous_data.rates_valid ? dt : 0.0,
            phase);
    }
    
    return results;
}

SensorReasonablenessBounds::ValidationDecision
SensorReasonablenessBounds::evaluateSensorData(
    const SensorData& sensor_data,
    const SensorData& previous_data,
    double dt,
    const SensorData& flight_phase_context) const {
    ValidationDecision decision;
    decision.checks = checkAllSensorData(
        sensor_data, previous_data, dt,
        determineFlightPhase(flight_phase_context));
    for (const auto& [parameter, check] : decision.checks) {
        if (!check.overall_reasonable) {
            decision.accepted = false;
        }
    }

    const auto applySafetyLimit = [&decision](const std::string& parameter,
                                               double value,
                                               double minimum,
                                               double maximum,
                                               bool enabled) {
        if (!enabled) return;
        const bool in_bounds = std::isfinite(value) && value >= minimum && value <= maximum;
        auto result = decision.checks.find(parameter);
        if (result == decision.checks.end()) {
            ReasonablenessCheckResult check{};
            check.value_in_bounds = in_bounds;
            check.rate_in_bounds = true;
            check.acceleration_in_bounds = true;
            check.overall_reasonable = in_bounds;
            check.actual_value = value;
            result = decision.checks.emplace(parameter, std::move(check)).first;
        } else if (!in_bounds) {
            result->second.value_in_bounds = false;
            result->second.overall_reasonable = false;
            result->second.actual_value = value;
        }

        if (!in_bounds) {
            result->second.failure_reason =
                "Value outside the configured sensor safety range";
            decision.accepted = false;
        }
    };

    applySafetyLimit("airspeed", sensor_data.state.airspeed, 40.0, 500.0,
                     sensor_data.airspeed_valid);
    applySafetyLimit("altitude", sensor_data.state.altitude, 0.0, 50000.0,
                     sensor_data.altitude_valid);
    applySafetyLimit("pitch", sensor_data.state.attitude.pitch, -60.0, 60.0,
                     sensor_data.attitude_valid);
    applySafetyLimit("roll", sensor_data.state.attitude.roll, -90.0, 90.0,
                     sensor_data.attitude_valid);
    applySafetyLimit("angle_of_attack", sensor_data.state.angle_of_attack,
                     -20.0, 30.0, sensor_data.aoa_valid);
    applySafetyLimit("pitch_rate", sensor_data.state.pitch_rate, -50.0, 50.0,
                     sensor_data.rates_valid);
    applySafetyLimit("roll_rate", sensor_data.state.roll_rate, -50.0, 50.0,
                     sensor_data.rates_valid);
    applySafetyLimit("yaw_rate", sensor_data.state.yaw_rate, -50.0, 50.0,
                     sensor_data.rates_valid);
    applySafetyLimit("nx", sensor_data.state.nx, -3.0, 6.0,
                     sensor_data.rates_valid);
    applySafetyLimit("ny", sensor_data.state.ny, -3.0, 3.0,
                     sensor_data.rates_valid);
    applySafetyLimit("nz", sensor_data.state.nz, -3.0, 6.0,
                     sensor_data.rates_valid);
    applySafetyLimit("sideslip", sensor_data.state.sideslip_angle, -30.0, 30.0,
                     sensor_data.sideslip_valid);
    applySafetyLimit("gps_latitude", sensor_data.gps_latitude_deg, -90.0, 90.0,
                     sensor_data.gps_valid);
    applySafetyLimit("gps_longitude", sensor_data.gps_longitude_deg, -180.0, 180.0,
                     sensor_data.gps_valid);
    return decision;
}

bool SensorReasonablenessBounds::loadConfiguration(const std::string& config_file) {
    // Implementation would parse JSON/XML configuration file
    // For now, return false as not implemented
    return false;
}

bool SensorReasonablenessBounds::saveConfiguration(const std::string& config_file) const {
    // Implementation would save current configuration to JSON/XML file
    // For now, return false as not implemented
    return false;
}

SensorReasonablenessBounds::FlightPhase 
SensorReasonablenessBounds::determineFlightPhase(const SensorData& sensor_data) {
    // Simple flight phase determination logic
    // In a real system, this would be more sophisticated
    
    if (!sensor_data.altitude_valid || !sensor_data.airspeed_valid) {
        return FlightPhase::GROUND;
    }
    
    double altitude_agl = sensor_data.altitude_ft;  // Simplified - would use radio altimeter
    double airspeed = sensor_data.airspeed_knots;
    double vertical_speed = 0.0;  // Would calculate from altitude history
    
    // Ground phase
    if (altitude_agl < 50.0 && airspeed < 50.0) {
        return FlightPhase::GROUND;
    }
    
    // Takeoff phase
    if (altitude_agl < 1000.0 && airspeed > 50.0 && vertical_speed > 100.0) {
        return FlightPhase::TAKEOFF;
    }
    
    // Landing phase
    if (altitude_agl < 1000.0 && vertical_speed < -100.0) {
        return FlightPhase::LANDING;
    }
    
    // Approach phase
    if (altitude_agl < 3000.0 && vertical_speed < -300.0) {
        return FlightPhase::APPROACH;
    }
    
    // Climb phase
    if (vertical_speed > 500.0) {
        return FlightPhase::CLIMB;
    }
    
    // Descent phase
    if (vertical_speed < -500.0) {
        return FlightPhase::DESCENT;
    }
    
    // Default to cruise
    return FlightPhase::CRUISE;
}

bool SensorReasonablenessBounds::isValueInBounds(double value, const ParameterBounds& bounds) const {
    return value >= bounds.min_value && value <= bounds.max_value;
}

} // namespace ap
