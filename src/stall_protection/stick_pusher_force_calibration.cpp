#include "stick_pusher_force_calibration.h"
#include "certification.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <sstream>

namespace ap {

StickPusherForceCalibration::StickPusherForceCalibration(const AircraftConfiguration& config)
    : aircraft_config_(config) {
    initializeDefaultTables();
}

StatusCode StickPusherForceCalibration::initialize() {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Initialize stick pusher force calibration for different flight conditions");
    calibration_violation_logged_ = false;

    // Validate aircraft configuration parameters
    if (aircraft_config_.mtow_lbs <= 0 || aircraft_config_.mean_aerodynamic_chord_m <= 0) {
        std::cerr << "Invalid aircraft configuration for force calibration" << std::endl;
        return StatusCode::INVALID_PARAMETER;
    }

    // Initialize phase-specific schedules if not already loaded
    if (calibration_tables_.phase_schedules.empty()) {
        initializeDefaultTables();
    }

    // Validate all calibration points against safety limits
    for (const auto& [phase, calibration] : calibration_tables_.phase_schedules) {
        if (!validatePhaseSchedule(calibration)) {
            std::cerr << "Invalid calibration for flight phase: "
                      << static_cast<int>(phase) << std::endl;
            return StatusCode::INVALID_CONFIGURATION;
        }
    }

    return StatusCode::OK;
}

ForceCalibrationPoint StickPusherForceCalibration::calculateCalibratedForce(
    double aoa_margin_deg,
    const FlightConditionParameters& conditions,
    double flap_position_deg,
    bool gear_extended,
    ForceSchedulePhase flight_phase) const {

    AP_REQUIREMENT_TRACE("STALL-2.2", "Calculate calibrated stick pusher force for current flight conditions");

    // Get base calibration for configuration
    std::pair<double, bool> config_key{flap_position_deg, gear_extended};
    ForceCalibrationPoint base_calibration;

    // Find closest configuration match
    auto config_it = calibration_tables_.config_forces.find(config_key);
    if (config_it != calibration_tables_.config_forces.end()) {
        base_calibration = config_it->second;
    } else {
        // Find nearest configuration and interpolate
        double min_diff = std::numeric_limits<double>::max();
        for (const auto& [key, cal] : calibration_tables_.config_forces) {
            if (key.second == gear_extended) {
                double diff = std::abs(key.first - flap_position_deg);
                if (diff < min_diff) {
                    min_diff = diff;
                    base_calibration = cal;
                }
            }
        }
    }

    // Apply phase-specific schedule
    auto phase_it = calibration_tables_.phase_schedules.find(flight_phase);
    if (phase_it != calibration_tables_.phase_schedules.end()) {
        const auto& phase_cal = phase_it->second;
        base_calibration.base_force *= phase_cal.base_force;
        base_calibration.initial_force_ratio *= phase_cal.initial_force_ratio;
        base_calibration.ramp_time_sec = std::min(base_calibration.ramp_time_sec,
                                                  phase_cal.ramp_time_sec);
    }

    // Calculate adjustment factors
    double altitude_factor = getAltitudeAdjustmentFactor(conditions.altitude_ft,
                                                         conditions.temperature_c);
    double weight_cg_factor = getWeightCGAdjustmentFactor(conditions.weight_lbs,
                                                          conditions.cg_position_mac);
    double asymmetric_factor = getAsymmetricAdjustmentFactor(conditions.engine_failure,
                                                             conditions.crosswind_component_kt,
                                                             conditions.bank_angle_deg);
    double aoa_margin_factor = calculateAoAMarginFactor(aoa_margin_deg,
                                                        aircraft_config_.stall_params.protection_margin_deg);

    // Apply all adjustments
    ForceCalibrationPoint calibrated = applyAdjustments(base_calibration,
                                                        altitude_factor,
                                                        weight_cg_factor,
                                                        asymmetric_factor,
                                                        aoa_margin_factor);

    // Apply ice contamination if present
    if (conditions.ice_accretion_factor > 0.0) {
        calibrated = applyIceAdjustments(calibrated, conditions.ice_accretion_factor);
    }

    if (conditions.engine_failure) {
        calibrated.modulation_amplitude *= asymmetric_factor;
    }

    // Apply load factor adjustment for maneuvering
    if (conditions.load_factor_g > 1.1) {
        double load_factor_mult = 1.0 + 0.2 * (conditions.load_factor_g - 1.0);
        calibrated.base_force *= load_factor_mult;
        calibrated.ramp_time_sec /= std::sqrt(load_factor_mult); // Faster response in maneuver
    }

    // Validate final calibration
    if (!validateCalibration(calibrated)) {
        if (!calibration_violation_logged_) {
            std::cerr << "Force calibration exceeded safety limits, clamping values" << std::endl;
            calibration_violation_logged_ = true;
        }

        // Clamp to safety limits
        calibrated.base_force = std::clamp(calibrated.base_force,
                                           calibration_tables_.safety_limits.min_force,
                                           calibration_tables_.safety_limits.max_force);
        calibrated.force_gradient = std::min(calibrated.force_gradient,
                                            calibration_tables_.safety_limits.max_force_gradient);
        calibrated.initial_force_ratio = std::min(calibrated.initial_force_ratio,
                                                  calibration_tables_.safety_limits.max_initial_force);
        calibrated.ramp_time_sec = std::max(calibrated.ramp_time_sec,
                                           calibration_tables_.safety_limits.min_ramp_time);
    } else {
        calibration_violation_logged_ = false;
    }

    return calibrated;
}

double StickPusherForceCalibration::getAltitudeAdjustmentFactor(
    double altitude_ft, double temperature_c) const {

    // Calculate density altitude effect
    double std_temp_c = 15.0 - 0.0019812 * altitude_ft; // Standard temperature
    double temp_deviation = temperature_c - std_temp_c;
    double density_altitude = altitude_ft + 118.8 * temp_deviation;

    // Force reduction at high altitude (reduced control effectiveness)
    double altitude_factor = 1.0;
    if (density_altitude > 5000.0) {
        // Increase force by 2% per 1000ft above 5000ft density altitude
        altitude_factor = 1.0 + 0.02 * (density_altitude - 5000.0) / 1000.0;
        altitude_factor = std::min(altitude_factor, 1.5); // Max 50% increase
    }

    // Use table lookup if available
    if (!calibration_tables_.altitude_temp_factors.empty()) {
        altitude_factor *= interpolateTableValue(calibration_tables_.altitude_temp_factors,
                                                altitude_ft, temperature_c);
    }

    return altitude_factor;
}

double StickPusherForceCalibration::getWeightCGAdjustmentFactor(
    double weight_lbs, double cg_position_mac) const {

    // Normalize weight to MTOW ratio
    double weight_ratio = weight_lbs / aircraft_config_.mtow_lbs;
    weight_ratio = std::clamp(weight_ratio, 0.5, 1.1); // Reasonable bounds

    // CG effects on stick force
    double cg_factor = 1.0;
    double cg_neutral = 0.25; // 25% MAC typical neutral point

    if (cg_position_mac < cg_neutral) {
        // Forward CG - higher stick forces needed
        cg_factor = 1.0 + 3.5 * (cg_neutral - cg_position_mac);
    } else {
        // Aft CG - lower stick forces (but maintain minimum)
        cg_factor = 1.0 - 0.5 * (cg_position_mac - cg_neutral);
        cg_factor = std::max(cg_factor, 0.7); // Minimum 70% force
    }

    // Combined weight and CG effect
    double combined_factor = weight_ratio * cg_factor;

    // Use table lookup if available
    if (!calibration_tables_.weight_cg_factors.empty()) {
        combined_factor *= interpolateTableValue(calibration_tables_.weight_cg_factors,
                                                weight_lbs, cg_position_mac);
    }

    return combined_factor;
}

double StickPusherForceCalibration::getAsymmetricAdjustmentFactor(
    bool engine_failure,
    double crosswind_kt,
    double bank_angle_deg) const {

    double factor = 1.0;

    // Engine failure adjustment
    if (engine_failure) {
        factor *= calibration_tables_.asymmetric_factors.engine_failure_mult;
    }

    // Crosswind adjustment (increase force to maintain control)
    if (std::abs(crosswind_kt) > 5.0) {
        factor *= 1.0 + calibration_tables_.asymmetric_factors.crosswind_gradient *
                  (std::abs(crosswind_kt) - 5.0);
    }

    // Bank angle adjustment (coordinated turn effects)
    if (std::abs(bank_angle_deg) > 15.0) {
        factor *= 1.0 + calibration_tables_.asymmetric_factors.bank_angle_gradient *
                  (std::abs(bank_angle_deg) - 15.0);
    }

    return std::min(factor, 1.8); // Maximum 80% increase
}

ForceCalibrationPoint StickPusherForceCalibration::getPhaseSchedule(
    ForceSchedulePhase phase) const {

    auto it = calibration_tables_.phase_schedules.find(phase);
    if (it != calibration_tables_.phase_schedules.end()) {
        return it->second;
    }

    // Default to cruise phase if not found
    return calibration_tables_.phase_schedules.at(ForceSchedulePhase::CRUISE);
}

ForceCalibrationPoint StickPusherForceCalibration::applyIceAdjustments(
    const ForceCalibrationPoint& base_calibration,
    double ice_factor) const {

    ForceCalibrationPoint adjusted = base_calibration;

    // Increase base force with ice contamination
    adjusted.base_force *= 1.0 + calibration_tables_.ice_factors.force_increase_gradient * ice_factor;
    adjusted.base_force += calibration_tables_.ice_factors.initial_force_increase * ice_factor;

    // Increase buffet simulation with ice
    adjusted.modulation_amplitude += calibration_tables_.ice_factors.modulation_amp_increase * ice_factor;
    adjusted.modulation_frequency = 12.0 + 4.0 * ice_factor; // 12-16 Hz with ice

    // Faster activation with ice (reduced margin)
    adjusted.ramp_time_sec *= 1.0 - calibration_tables_.ice_factors.ramp_time_reduction * ice_factor;
    adjusted.ramp_time_sec = std::max(adjusted.ramp_time_sec, 0.5); // Min 0.5 seconds

    // Increase initial force ratio for immediate response
    adjusted.initial_force_ratio = std::min(0.5 + 0.3 * ice_factor, 0.8);

    return adjusted;
}

bool StickPusherForceCalibration::validateCalibration(
    const ForceCalibrationPoint& calibration) const {

    return calibration.base_force >= calibration_tables_.safety_limits.min_force &&
           calibration.base_force <= calibration_tables_.safety_limits.max_force &&
           calibration.force_gradient <= calibration_tables_.safety_limits.max_force_gradient &&
           calibration.initial_force_ratio <= calibration_tables_.safety_limits.max_initial_force &&
           calibration.ramp_time_sec >= calibration_tables_.safety_limits.min_ramp_time &&
           calibration.max_force_limit <= calibration_tables_.safety_limits.max_force;
}

bool StickPusherForceCalibration::validatePhaseSchedule(
    const ForceCalibrationPoint& calibration) const {
    const double schedule_max_force = calibration.max_force_limit * 1.5;
    return calibration.base_force > 0.0 &&
           calibration.base_force <= schedule_max_force &&
           calibration.force_gradient >= 0.0 &&
           calibration.force_gradient <= calibration_tables_.safety_limits.max_force_gradient &&
           calibration.initial_force_ratio >= 0.0 &&
           calibration.initial_force_ratio <= calibration_tables_.safety_limits.max_initial_force &&
           calibration.ramp_time_sec >= calibration_tables_.safety_limits.min_ramp_time &&
           calibration.max_force_limit >= calibration_tables_.safety_limits.min_force &&
           calibration.max_force_limit <= calibration_tables_.safety_limits.max_force;
}

double StickPusherForceCalibration::getMinimumEffectiveForce(
    const FlightConditionParameters& conditions) const {

    // Base minimum force
    double min_force = calibration_tables_.safety_limits.min_force;

    // Increase minimum for critical conditions
    if (conditions.engine_failure) {
        min_force *= 1.2;
    }

    if (conditions.ice_accretion_factor > 0.2) {
        min_force *= 1.0 + 0.5 * conditions.ice_accretion_factor;
    }

    if (conditions.altitude_ft > 20000.0) {
        min_force *= 1.0 + 0.1 * (conditions.altitude_ft - 20000.0) / 10000.0;
    }

    return std::min(min_force, 0.5); // Cap at 50% force
}

StatusCode StickPusherForceCalibration::loadCalibrationTables(const std::string& filename) {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Load calibration tables from configuration file");

    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open calibration file: " << filename << std::endl;
        return StatusCode::FILE_NOT_FOUND;
    }

    std::string format = detectFileFormat(filename);
    StatusCode result = StatusCode::FILE_PARSE_ERROR;

    if (format == "csv") {
        result = parseCSVCalibration(file);
    } else if (format == "xml") {
        result = parseXMLCalibration(file);
    } else {
        std::cerr << "Unknown calibration file format: " << filename << std::endl;
        return StatusCode::FILE_PARSE_ERROR;
    }

    if (result == StatusCode::OK) {
        calibration_loaded_from_file_ = true;
        calibration_source_file_ = filename;

        if (!validateLoadedCalibration()) {
            std::cerr << "Loaded calibration failed validation, reverting to defaults" << std::endl;
            initializeDefaultTables();
            calibration_loaded_from_file_ = false;
            return StatusCode::VALIDATION_FAILED;
        }
    }

    return result;
}

std::string StickPusherForceCalibration::detectFileFormat(const std::string& filename) {
    size_t dot_pos = filename.rfind('.');
    if (dot_pos == std::string::npos) {
        return "unknown";
    }

    std::string ext = filename.substr(dot_pos + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

    if (ext == "csv" || ext == "txt") {
        return "csv";
    } else if (ext == "xml") {
        return "xml";
    }

    return "unknown";
}

std::vector<std::string> StickPusherForceCalibration::splitCSVLine(
    const std::string& line, char delimiter, char quote) {

    std::vector<std::string> fields;
    std::string field;
    bool in_quotes = false;

    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];

        if (c == quote) {
            in_quotes = !in_quotes;
        } else if (c == delimiter && !in_quotes) {
            field.erase(0, field.find_first_not_of(" \t"));
            if (!field.empty()) {
                field.erase(field.find_last_not_of(" \t\r\n") + 1);
            }
            fields.push_back(field);
            field.clear();
        } else {
            field += c;
        }
    }

    field.erase(0, field.find_first_not_of(" \t"));
    if (!field.empty()) {
        field.erase(field.find_last_not_of(" \t\r\n") + 1);
    }
    fields.push_back(field);

    return fields;
}

StatusCode StickPusherForceCalibration::parseCSVCalibration(std::ifstream& file) {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Parse CSV format calibration file");

    std::string line;
    std::string current_section;

    calibration_tables_.config_forces.clear();
    calibration_tables_.phase_schedules.clear();
    calibration_tables_.altitude_temp_factors.clear();
    calibration_tables_.weight_cg_factors.clear();

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }

        line.erase(0, line.find_first_not_of(" \t"));
        if (line.empty()) {
            continue;
        }

        if (line[0] == '[' && line.back() == ']') {
            current_section = line.substr(1, line.size() - 2);
            std::transform(current_section.begin(), current_section.end(),
                          current_section.begin(), ::tolower);
            continue;
        }

        auto fields = splitCSVLine(line);
        if (fields.empty()) {
            continue;
        }

        if (current_section == "config_forces" || current_section == "configuration_forces") {
            if (fields.size() >= 9) {
                try {
                    double flap_pos = std::stod(fields[0]);
                    bool gear_ext = (fields[1] == "true" || fields[1] == "1" ||
                                   fields[1] == "yes" || fields[1] == "down");

                    ForceCalibrationPoint point;
                    if (parseForceCalibrationPoint(fields, 2, point)) {
                        calibration_tables_.config_forces[{flap_pos, gear_ext}] = point;
                    }
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing config_forces line: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "phase_schedules" || current_section == "flight_phase_schedules") {
            if (fields.size() >= 8) {
                try {
                    ForceSchedulePhase phase = parseFlightPhase(fields[0]);
                    ForceCalibrationPoint point;
                    if (parseForceCalibrationPoint(fields, 1, point)) {
                        calibration_tables_.phase_schedules[phase] = point;
                    }
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing phase_schedules line: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "asymmetric_factors") {
            if (fields.size() >= 2) {
                try {
                    std::string key = fields[0];
                    std::transform(key.begin(), key.end(), key.begin(), ::tolower);
                    double value = std::stod(fields[1]);

                    if (key == "engine_failure_mult" || key == "engine_failure") {
                        calibration_tables_.asymmetric_factors.engine_failure_mult = value;
                    } else if (key == "crosswind_gradient" || key == "crosswind") {
                        calibration_tables_.asymmetric_factors.crosswind_gradient = value;
                    } else if (key == "bank_angle_gradient" || key == "bank_angle") {
                        calibration_tables_.asymmetric_factors.bank_angle_gradient = value;
                    }
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing asymmetric_factors: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "ice_factors" || current_section == "ice_contamination") {
            if (fields.size() >= 2) {
                try {
                    std::string key = fields[0];
                    std::transform(key.begin(), key.end(), key.begin(), ::tolower);
                    double value = std::stod(fields[1]);

                    if (key == "force_increase_gradient" || key == "force_increase") {
                        calibration_tables_.ice_factors.force_increase_gradient = value;
                    } else if (key == "initial_force_increase" || key == "initial_increase") {
                        calibration_tables_.ice_factors.initial_force_increase = value;
                    } else if (key == "modulation_amp_increase" || key == "modulation_increase") {
                        calibration_tables_.ice_factors.modulation_amp_increase = value;
                    } else if (key == "ramp_time_reduction") {
                        calibration_tables_.ice_factors.ramp_time_reduction = value;
                    }
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing ice_factors: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "safety_limits" || current_section == "limits") {
            if (fields.size() >= 2) {
                try {
                    std::string key = fields[0];
                    std::transform(key.begin(), key.end(), key.begin(), ::tolower);
                    double value = std::stod(fields[1]);

                    if (key == "min_force") {
                        calibration_tables_.safety_limits.min_force = value;
                    } else if (key == "max_force") {
                        calibration_tables_.safety_limits.max_force = value;
                    } else if (key == "max_force_gradient" || key == "max_gradient") {
                        calibration_tables_.safety_limits.max_force_gradient = value;
                    } else if (key == "max_initial_force" || key == "max_initial") {
                        calibration_tables_.safety_limits.max_initial_force = value;
                    } else if (key == "min_ramp_time") {
                        calibration_tables_.safety_limits.min_ramp_time = value;
                    }
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing safety_limits: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "altitude_temp_factors" || current_section == "altitude_temperature") {
            if (fields.size() >= 3) {
                try {
                    double altitude = std::stod(fields[0]);
                    double temp = std::stod(fields[1]);
                    double factor = std::stod(fields[2]);
                    calibration_tables_.altitude_temp_factors[altitude][temp] = factor;
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing altitude_temp_factors: " << e.what() << std::endl;
                }
            }
        } else if (current_section == "weight_cg_factors" || current_section == "weight_cg") {
            if (fields.size() >= 3) {
                try {
                    double weight = std::stod(fields[0]);
                    double cg = std::stod(fields[1]);
                    double factor = std::stod(fields[2]);
                    calibration_tables_.weight_cg_factors[weight][cg] = factor;
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing weight_cg_factors: " << e.what() << std::endl;
                }
            }
        }
    }

    if (calibration_tables_.config_forces.empty() &&
        calibration_tables_.phase_schedules.empty()) {
        std::cerr << "No calibration data found in CSV file" << std::endl;
        initializeDefaultTables();
        return StatusCode::FILE_PARSE_ERROR;
    }

    if (calibration_tables_.phase_schedules.empty()) {
        ForceCalibrationPoint takeoff_point, climb_point, cruise_point, descent_point;
        ForceCalibrationPoint approach_point, landing_point, go_around_point;

        takeoff_point.base_force = 0.7; takeoff_point.force_gradient = 0.1;
        takeoff_point.initial_force_ratio = 0.25; takeoff_point.ramp_time_sec = 2.0;
        takeoff_point.modulation_amplitude = 0.0; takeoff_point.modulation_frequency = 0.0;
        takeoff_point.max_force_limit = 0.8;

        climb_point.base_force = 0.9; climb_point.force_gradient = 0.12;
        climb_point.initial_force_ratio = 0.3; climb_point.ramp_time_sec = 1.5;
        climb_point.max_force_limit = 1.0;

        cruise_point.base_force = 1.0; cruise_point.force_gradient = 0.1;
        cruise_point.initial_force_ratio = 0.3; cruise_point.ramp_time_sec = 1.5;
        cruise_point.max_force_limit = 1.0;

        descent_point = cruise_point;

        approach_point.base_force = 1.35; approach_point.force_gradient = 0.15;
        approach_point.initial_force_ratio = 0.35; approach_point.ramp_time_sec = 1.2;
        approach_point.modulation_amplitude = 0.05; approach_point.modulation_frequency = 8.0;
        approach_point.max_force_limit = 1.0;

        landing_point.base_force = 1.45; landing_point.force_gradient = 0.15;
        landing_point.initial_force_ratio = 0.4; landing_point.ramp_time_sec = 1.0;
        landing_point.modulation_amplitude = 0.08; landing_point.modulation_frequency = 10.0;
        landing_point.max_force_limit = 1.0;

        go_around_point.base_force = 0.85; go_around_point.force_gradient = 0.12;
        go_around_point.initial_force_ratio = 0.3; go_around_point.ramp_time_sec = 1.3;
        go_around_point.max_force_limit = 0.9;

        calibration_tables_.phase_schedules[ForceSchedulePhase::TAKEOFF] = takeoff_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CLIMB] = climb_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CRUISE] = cruise_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::DESCENT] = descent_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::APPROACH] = approach_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::LANDING] = landing_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::GO_AROUND] = go_around_point;
    }

    return StatusCode::OK;
}

bool StickPusherForceCalibration::parseForceCalibrationPoint(
    const std::vector<std::string>& fields,
    size_t start_index,
    ForceCalibrationPoint& point) {

    if (fields.size() < start_index + 7) {
        return false;
    }

    try {
        point.base_force = std::stod(fields[start_index]);
        point.force_gradient = std::stod(fields[start_index + 1]);
        point.initial_force_ratio = std::stod(fields[start_index + 2]);
        point.ramp_time_sec = std::stod(fields[start_index + 3]);
        point.modulation_amplitude = std::stod(fields[start_index + 4]);
        point.modulation_frequency = std::stod(fields[start_index + 5]);
        point.max_force_limit = std::stod(fields[start_index + 6]);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

ForceSchedulePhase StickPusherForceCalibration::parseFlightPhase(const std::string& phase_str) {
    std::string phase = phase_str;
    std::transform(phase.begin(), phase.end(), phase.begin(), ::tolower);

    if (phase == "takeoff" || phase == "to") {
        return ForceSchedulePhase::TAKEOFF;
    } else if (phase == "climb" || phase == "clb") {
        return ForceSchedulePhase::CLIMB;
    } else if (phase == "cruise" || phase == "crz") {
        return ForceSchedulePhase::CRUISE;
    } else if (phase == "descent" || phase == "des") {
        return ForceSchedulePhase::DESCENT;
    } else if (phase == "approach" || phase == "app") {
        return ForceSchedulePhase::APPROACH;
    } else if (phase == "landing" || phase == "ldg") {
        return ForceSchedulePhase::LANDING;
    } else if (phase == "go_around" || phase == "goaround" || phase == "ga") {
        return ForceSchedulePhase::GO_AROUND;
    }

    return ForceSchedulePhase::CRUISE;
}

std::string StickPusherForceCalibration::extractXMLElement(
    const std::string& xml, const std::string& tag_name) {

    std::string start_tag = "<" + tag_name + ">";
    std::string end_tag = "</" + tag_name + ">";

    size_t start_pos = xml.find(start_tag);
    if (start_pos == std::string::npos) {
        start_tag = "<" + tag_name + " ";
        start_pos = xml.find(start_tag);
        if (start_pos == std::string::npos) {
            return "";
        }
        size_t close_bracket = xml.find(">", start_pos);
        if (close_bracket == std::string::npos) {
            return "";
        }
        start_pos = close_bracket;
    } else {
        start_pos += start_tag.length();
    }

    if (start_pos == std::string::npos) {
        return "";
    }

    size_t end_pos = xml.find(end_tag, start_pos);
    if (end_pos == std::string::npos) {
        return "";
    }

    std::string content = xml.substr(start_pos, end_pos - start_pos);
    content.erase(0, content.find_first_not_of(" \t\r\n"));
    if (!content.empty()) {
        content.erase(content.find_last_not_of(" \t\r\n") + 1);
    }

    return content;
}

std::vector<std::string> StickPusherForceCalibration::extractXMLElements(
    const std::string& xml, const std::string& tag_name) {

    std::vector<std::string> elements;
    std::string start_tag = "<" + tag_name;
    std::string end_tag = "</" + tag_name + ">";

    size_t search_pos = 0;
    while (true) {
        size_t start_pos = xml.find(start_tag, search_pos);
        if (start_pos == std::string::npos) {
            break;
        }

        size_t end_pos = xml.find(end_tag, start_pos);
        if (end_pos == std::string::npos) {
            break;
        }

        end_pos += end_tag.length();
        elements.push_back(xml.substr(start_pos, end_pos - start_pos));
        search_pos = end_pos;
    }

    return elements;
}

std::string StickPusherForceCalibration::extractXMLAttribute(
    const std::string& element, const std::string& attr_name) {

    std::string search = attr_name + "=\"";
    size_t start_pos = element.find(search);
    if (start_pos == std::string::npos) {
        search = attr_name + "='";
        start_pos = element.find(search);
        if (start_pos == std::string::npos) {
            return "";
        }
    }

    start_pos += search.length();
    char quote_char = element[start_pos - 1];
    size_t end_pos = element.find(quote_char, start_pos);
    if (end_pos == std::string::npos) {
        return "";
    }

    return element.substr(start_pos, end_pos - start_pos);
}

StatusCode StickPusherForceCalibration::parseXMLCalibration(std::ifstream& file) {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Parse XML format calibration file");

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string xml_content = buffer.str();

    calibration_tables_.config_forces.clear();
    calibration_tables_.phase_schedules.clear();
    calibration_tables_.altitude_temp_factors.clear();
    calibration_tables_.weight_cg_factors.clear();

    std::string calibration_section = extractXMLElement(xml_content, "StickPusherCalibration");
    if (calibration_section.empty()) {
        calibration_section = extractXMLElement(xml_content, "ForceCalibration");
    }
    if (calibration_section.empty()) {
        calibration_section = xml_content;
    }

    auto config_force_elements = extractXMLElements(calibration_section, "ConfigForce");
    for (const auto& elem : config_force_elements) {
        try {
            double flap_pos = std::stod(extractXMLAttribute(elem, "flap_position"));
            std::string gear_str = extractXMLAttribute(elem, "gear_extended");
            bool gear_ext = (gear_str == "true" || gear_str == "1" || gear_str == "yes");

            ForceCalibrationPoint point;
            point.base_force = std::stod(extractXMLElement(elem, "base_force"));
            point.force_gradient = std::stod(extractXMLElement(elem, "force_gradient"));
            point.initial_force_ratio = std::stod(extractXMLElement(elem, "initial_force_ratio"));
            point.ramp_time_sec = std::stod(extractXMLElement(elem, "ramp_time_sec"));
            point.modulation_amplitude = std::stod(extractXMLElement(elem, "modulation_amplitude"));
            point.modulation_frequency = std::stod(extractXMLElement(elem, "modulation_frequency"));
            point.max_force_limit = std::stod(extractXMLElement(elem, "max_force_limit"));

            calibration_tables_.config_forces[{flap_pos, gear_ext}] = point;
        } catch (const std::exception& e) {
            std::cerr << "Error parsing ConfigForce XML element: " << e.what() << std::endl;
        }
    }

    auto phase_elements = extractXMLElements(calibration_section, "PhaseSchedule");
    for (const auto& elem : phase_elements) {
        try {
            std::string phase_name = extractXMLAttribute(elem, "phase");
            ForceSchedulePhase phase = parseFlightPhase(phase_name);

            ForceCalibrationPoint point;
            point.base_force = std::stod(extractXMLElement(elem, "base_force"));
            point.force_gradient = std::stod(extractXMLElement(elem, "force_gradient"));
            point.initial_force_ratio = std::stod(extractXMLElement(elem, "initial_force_ratio"));
            point.ramp_time_sec = std::stod(extractXMLElement(elem, "ramp_time_sec"));
            point.modulation_amplitude = std::stod(extractXMLElement(elem, "modulation_amplitude"));
            point.modulation_frequency = std::stod(extractXMLElement(elem, "modulation_frequency"));
            point.max_force_limit = std::stod(extractXMLElement(elem, "max_force_limit"));

            calibration_tables_.phase_schedules[phase] = point;
        } catch (const std::exception& e) {
            std::cerr << "Error parsing PhaseSchedule XML element: " << e.what() << std::endl;
        }
    }

    std::string asymmetric_section = extractXMLElement(calibration_section, "AsymmetricFactors");
    if (!asymmetric_section.empty()) {
        try {
            std::string val = extractXMLElement(asymmetric_section, "engine_failure_mult");
            if (!val.empty()) {
                calibration_tables_.asymmetric_factors.engine_failure_mult = std::stod(val);
            }
            val = extractXMLElement(asymmetric_section, "crosswind_gradient");
            if (!val.empty()) {
                calibration_tables_.asymmetric_factors.crosswind_gradient = std::stod(val);
            }
            val = extractXMLElement(asymmetric_section, "bank_angle_gradient");
            if (!val.empty()) {
                calibration_tables_.asymmetric_factors.bank_angle_gradient = std::stod(val);
            }
        } catch (const std::exception& e) {
            std::cerr << "Error parsing AsymmetricFactors: " << e.what() << std::endl;
        }
    }

    std::string ice_section = extractXMLElement(calibration_section, "IceFactors");
    if (!ice_section.empty()) {
        try {
            std::string val = extractXMLElement(ice_section, "force_increase_gradient");
            if (!val.empty()) {
                calibration_tables_.ice_factors.force_increase_gradient = std::stod(val);
            }
            val = extractXMLElement(ice_section, "initial_force_increase");
            if (!val.empty()) {
                calibration_tables_.ice_factors.initial_force_increase = std::stod(val);
            }
            val = extractXMLElement(ice_section, "modulation_amp_increase");
            if (!val.empty()) {
                calibration_tables_.ice_factors.modulation_amp_increase = std::stod(val);
            }
            val = extractXMLElement(ice_section, "ramp_time_reduction");
            if (!val.empty()) {
                calibration_tables_.ice_factors.ramp_time_reduction = std::stod(val);
            }
        } catch (const std::exception& e) {
            std::cerr << "Error parsing IceFactors: " << e.what() << std::endl;
        }
    }

    std::string safety_section = extractXMLElement(calibration_section, "SafetyLimits");
    if (!safety_section.empty()) {
        try {
            std::string val = extractXMLElement(safety_section, "min_force");
            if (!val.empty()) {
                calibration_tables_.safety_limits.min_force = std::stod(val);
            }
            val = extractXMLElement(safety_section, "max_force");
            if (!val.empty()) {
                calibration_tables_.safety_limits.max_force = std::stod(val);
            }
            val = extractXMLElement(safety_section, "max_force_gradient");
            if (!val.empty()) {
                calibration_tables_.safety_limits.max_force_gradient = std::stod(val);
            }
            val = extractXMLElement(safety_section, "max_initial_force");
            if (!val.empty()) {
                calibration_tables_.safety_limits.max_initial_force = std::stod(val);
            }
            val = extractXMLElement(safety_section, "min_ramp_time");
            if (!val.empty()) {
                calibration_tables_.safety_limits.min_ramp_time = std::stod(val);
            }
        } catch (const std::exception& e) {
            std::cerr << "Error parsing SafetyLimits: " << e.what() << std::endl;
        }
    }

    auto alt_temp_elements = extractXMLElements(calibration_section, "AltTempFactor");
    for (const auto& elem : alt_temp_elements) {
        try {
            double altitude = std::stod(extractXMLAttribute(elem, "altitude"));
            double temp = std::stod(extractXMLAttribute(elem, "temperature"));
            double factor = std::stod(extractXMLElement(elem, "factor"));
            calibration_tables_.altitude_temp_factors[altitude][temp] = factor;
        } catch (const std::exception& e) {
            std::cerr << "Error parsing AltTempFactor: " << e.what() << std::endl;
        }
    }

    auto weight_cg_elements = extractXMLElements(calibration_section, "WeightCGFactor");
    for (const auto& elem : weight_cg_elements) {
        try {
            double weight = std::stod(extractXMLAttribute(elem, "weight"));
            double cg = std::stod(extractXMLAttribute(elem, "cg_position"));
            double factor = std::stod(extractXMLElement(elem, "factor"));
            calibration_tables_.weight_cg_factors[weight][cg] = factor;
        } catch (const std::exception& e) {
            std::cerr << "Error parsing WeightCGFactor: " << e.what() << std::endl;
        }
    }

    if (calibration_tables_.config_forces.empty() &&
        calibration_tables_.phase_schedules.empty()) {
        std::cerr << "No calibration data found in XML file" << std::endl;
        initializeDefaultTables();
        return StatusCode::FILE_PARSE_ERROR;
    }

    if (calibration_tables_.phase_schedules.empty()) {
        ForceCalibrationPoint takeoff_point, climb_point, cruise_point, descent_point;
        ForceCalibrationPoint approach_point, landing_point, go_around_point;

        takeoff_point.base_force = 0.7; takeoff_point.force_gradient = 0.1;
        takeoff_point.initial_force_ratio = 0.25; takeoff_point.ramp_time_sec = 2.0;
        takeoff_point.modulation_amplitude = 0.0; takeoff_point.modulation_frequency = 0.0;
        takeoff_point.max_force_limit = 0.8;

        climb_point.base_force = 0.9; climb_point.force_gradient = 0.12;
        climb_point.initial_force_ratio = 0.3; climb_point.ramp_time_sec = 1.5;
        climb_point.max_force_limit = 1.0;

        cruise_point.base_force = 1.0; cruise_point.force_gradient = 0.1;
        cruise_point.initial_force_ratio = 0.3; cruise_point.ramp_time_sec = 1.5;
        cruise_point.max_force_limit = 1.0;

        descent_point = cruise_point;

        approach_point.base_force = 1.35; approach_point.force_gradient = 0.15;
        approach_point.initial_force_ratio = 0.35; approach_point.ramp_time_sec = 1.2;
        approach_point.modulation_amplitude = 0.05; approach_point.modulation_frequency = 8.0;
        approach_point.max_force_limit = 1.0;

        landing_point.base_force = 1.45; landing_point.force_gradient = 0.15;
        landing_point.initial_force_ratio = 0.4; landing_point.ramp_time_sec = 1.0;
        landing_point.modulation_amplitude = 0.08; landing_point.modulation_frequency = 10.0;
        landing_point.max_force_limit = 1.0;

        go_around_point.base_force = 0.85; go_around_point.force_gradient = 0.12;
        go_around_point.initial_force_ratio = 0.3; go_around_point.ramp_time_sec = 1.3;
        go_around_point.max_force_limit = 0.9;

        calibration_tables_.phase_schedules[ForceSchedulePhase::TAKEOFF] = takeoff_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CLIMB] = climb_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CRUISE] = cruise_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::DESCENT] = descent_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::APPROACH] = approach_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::LANDING] = landing_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::GO_AROUND] = go_around_point;
    }

    return StatusCode::OK;
}

bool StickPusherForceCalibration::validateLoadedCalibration() const {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Validate loaded calibration data integrity");

    for (const auto& [key, cal] : calibration_tables_.config_forces) {
        if (!validateCalibration(cal)) {
            std::cerr << "Invalid config force calibration for flap=" << key.first
                      << " gear=" << (key.second ? "down" : "up") << std::endl;
            return false;
        }
    }

    for (const auto& [phase, cal] : calibration_tables_.phase_schedules) {
        if (cal.base_force < 0.0 || cal.base_force > 2.0) {
            std::cerr << "Invalid phase schedule base force for phase "
                      << static_cast<int>(phase) << std::endl;
            return false;
        }
        if (cal.ramp_time_sec < 0.1 || cal.ramp_time_sec > 10.0) {
            std::cerr << "Invalid phase schedule ramp time for phase "
                      << static_cast<int>(phase) << std::endl;
            return false;
        }
    }

    if (calibration_tables_.asymmetric_factors.engine_failure_mult < 1.0 ||
        calibration_tables_.asymmetric_factors.engine_failure_mult > 3.0) {
        std::cerr << "Invalid engine failure multiplier" << std::endl;
        return false;
    }

    if (calibration_tables_.safety_limits.min_force < 0.0 ||
        calibration_tables_.safety_limits.max_force <= calibration_tables_.safety_limits.min_force ||
        calibration_tables_.safety_limits.min_ramp_time <= 0.0) {
        std::cerr << "Invalid safety limits" << std::endl;
        return false;
    }

    return true;
}

StatusCode StickPusherForceCalibration::saveCalibrationTables(
    const std::string& filename, const std::string& format) const {

    AP_REQUIREMENT_TRACE("DR-SP-03", "Save calibration tables to file for post flight analysis");

    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open output file: " << filename << std::endl;
        return StatusCode::FILE_WRITE_ERROR;
    }

    if (format == "csv") {
        file << "# Stick Pusher Force Calibration Data\n";
        file << "# Format: CSV\n";
        file << "# Generated for certification compliance per DR-SP-01\n\n";

        file << "[config_forces]\n";
        file << "# flap_position, gear_extended, base_force, force_gradient, ";
        file << "initial_force_ratio, ramp_time_sec, modulation_amplitude, ";
        file << "modulation_frequency, max_force_limit\n";
        for (const auto& [key, cal] : calibration_tables_.config_forces) {
            file << key.first << ", " << (key.second ? "true" : "false") << ", "
                 << cal.base_force << ", " << cal.force_gradient << ", "
                 << cal.initial_force_ratio << ", " << cal.ramp_time_sec << ", "
                 << cal.modulation_amplitude << ", " << cal.modulation_frequency << ", "
                 << cal.max_force_limit << "\n";
        }

        file << "\n[phase_schedules]\n";
        file << "# phase, base_force, force_gradient, initial_force_ratio, ";
        file << "ramp_time_sec, modulation_amplitude, modulation_frequency, max_force_limit\n";

        auto phase_to_string = [](ForceSchedulePhase phase) -> std::string {
            switch (phase) {
                case ForceSchedulePhase::TAKEOFF: return "takeoff";
                case ForceSchedulePhase::CLIMB: return "climb";
                case ForceSchedulePhase::CRUISE: return "cruise";
                case ForceSchedulePhase::DESCENT: return "descent";
                case ForceSchedulePhase::APPROACH: return "approach";
                case ForceSchedulePhase::LANDING: return "landing";
                case ForceSchedulePhase::GO_AROUND: return "go_around";
                default: return "unknown";
            }
        };

        for (const auto& [phase, cal] : calibration_tables_.phase_schedules) {
            file << phase_to_string(phase) << ", "
                 << cal.base_force << ", " << cal.force_gradient << ", "
                 << cal.initial_force_ratio << ", " << cal.ramp_time_sec << ", "
                 << cal.modulation_amplitude << ", " << cal.modulation_frequency << ", "
                 << cal.max_force_limit << "\n";
        }

        file << "\n[asymmetric_factors]\n";
        file << "engine_failure_mult, " << calibration_tables_.asymmetric_factors.engine_failure_mult << "\n";
        file << "crosswind_gradient, " << calibration_tables_.asymmetric_factors.crosswind_gradient << "\n";
        file << "bank_angle_gradient, " << calibration_tables_.asymmetric_factors.bank_angle_gradient << "\n";

        file << "\n[ice_factors]\n";
        file << "force_increase_gradient, " << calibration_tables_.ice_factors.force_increase_gradient << "\n";
        file << "initial_force_increase, " << calibration_tables_.ice_factors.initial_force_increase << "\n";
        file << "modulation_amp_increase, " << calibration_tables_.ice_factors.modulation_amp_increase << "\n";
        file << "ramp_time_reduction, " << calibration_tables_.ice_factors.ramp_time_reduction << "\n";

        file << "\n[safety_limits]\n";
        file << "min_force, " << calibration_tables_.safety_limits.min_force << "\n";
        file << "max_force, " << calibration_tables_.safety_limits.max_force << "\n";
        file << "max_force_gradient, " << calibration_tables_.safety_limits.max_force_gradient << "\n";
        file << "max_initial_force, " << calibration_tables_.safety_limits.max_initial_force << "\n";
        file << "min_ramp_time, " << calibration_tables_.safety_limits.min_ramp_time << "\n";

        if (!calibration_tables_.altitude_temp_factors.empty()) {
            file << "\n[altitude_temp_factors]\n";
            file << "# altitude_ft, temperature_c, factor\n";
            for (const auto& [alt, temp_map] : calibration_tables_.altitude_temp_factors) {
                for (const auto& [temp, factor] : temp_map) {
                    file << alt << ", " << temp << ", " << factor << "\n";
                }
            }
        }

        if (!calibration_tables_.weight_cg_factors.empty()) {
            file << "\n[weight_cg_factors]\n";
            file << "# weight_lbs, cg_position_mac, factor\n";
            for (const auto& [weight, cg_map] : calibration_tables_.weight_cg_factors) {
                for (const auto& [cg, factor] : cg_map) {
                    file << weight << ", " << cg << ", " << factor << "\n";
                }
            }
        }
    } else if (format == "xml") {
        file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        file << "<StickPusherCalibration>\n";
        file << "  <!-- Generated for certification compliance per DR-SP-01 -->\n\n";

        file << "  <ConfigurationForces>\n";
        for (const auto& [key, cal] : calibration_tables_.config_forces) {
            file << "    <ConfigForce flap_position=\"" << key.first
                 << "\" gear_extended=\"" << (key.second ? "true" : "false") << "\">\n";
            file << "      <base_force>" << cal.base_force << "</base_force>\n";
            file << "      <force_gradient>" << cal.force_gradient << "</force_gradient>\n";
            file << "      <initial_force_ratio>" << cal.initial_force_ratio << "</initial_force_ratio>\n";
            file << "      <ramp_time_sec>" << cal.ramp_time_sec << "</ramp_time_sec>\n";
            file << "      <modulation_amplitude>" << cal.modulation_amplitude << "</modulation_amplitude>\n";
            file << "      <modulation_frequency>" << cal.modulation_frequency << "</modulation_frequency>\n";
            file << "      <max_force_limit>" << cal.max_force_limit << "</max_force_limit>\n";
            file << "    </ConfigForce>\n";
        }
        file << "  </ConfigurationForces>\n\n";

        auto phase_to_string = [](ForceSchedulePhase phase) -> std::string {
            switch (phase) {
                case ForceSchedulePhase::TAKEOFF: return "takeoff";
                case ForceSchedulePhase::CLIMB: return "climb";
                case ForceSchedulePhase::CRUISE: return "cruise";
                case ForceSchedulePhase::DESCENT: return "descent";
                case ForceSchedulePhase::APPROACH: return "approach";
                case ForceSchedulePhase::LANDING: return "landing";
                case ForceSchedulePhase::GO_AROUND: return "go_around";
                default: return "unknown";
            }
        };

        file << "  <PhaseSchedules>\n";
        for (const auto& [phase, cal] : calibration_tables_.phase_schedules) {
            file << "    <PhaseSchedule phase=\"" << phase_to_string(phase) << "\">\n";
            file << "      <base_force>" << cal.base_force << "</base_force>\n";
            file << "      <force_gradient>" << cal.force_gradient << "</force_gradient>\n";
            file << "      <initial_force_ratio>" << cal.initial_force_ratio << "</initial_force_ratio>\n";
            file << "      <ramp_time_sec>" << cal.ramp_time_sec << "</ramp_time_sec>\n";
            file << "      <modulation_amplitude>" << cal.modulation_amplitude << "</modulation_amplitude>\n";
            file << "      <modulation_frequency>" << cal.modulation_frequency << "</modulation_frequency>\n";
            file << "      <max_force_limit>" << cal.max_force_limit << "</max_force_limit>\n";
            file << "    </PhaseSchedule>\n";
        }
        file << "  </PhaseSchedules>\n\n";

        file << "  <AsymmetricFactors>\n";
        file << "    <engine_failure_mult>" << calibration_tables_.asymmetric_factors.engine_failure_mult << "</engine_failure_mult>\n";
        file << "    <crosswind_gradient>" << calibration_tables_.asymmetric_factors.crosswind_gradient << "</crosswind_gradient>\n";
        file << "    <bank_angle_gradient>" << calibration_tables_.asymmetric_factors.bank_angle_gradient << "</bank_angle_gradient>\n";
        file << "  </AsymmetricFactors>\n\n";

        file << "  <IceFactors>\n";
        file << "    <force_increase_gradient>" << calibration_tables_.ice_factors.force_increase_gradient << "</force_increase_gradient>\n";
        file << "    <initial_force_increase>" << calibration_tables_.ice_factors.initial_force_increase << "</initial_force_increase>\n";
        file << "    <modulation_amp_increase>" << calibration_tables_.ice_factors.modulation_amp_increase << "</modulation_amp_increase>\n";
        file << "    <ramp_time_reduction>" << calibration_tables_.ice_factors.ramp_time_reduction << "</ramp_time_reduction>\n";
        file << "  </IceFactors>\n\n";

        file << "  <SafetyLimits>\n";
        file << "    <min_force>" << calibration_tables_.safety_limits.min_force << "</min_force>\n";
        file << "    <max_force>" << calibration_tables_.safety_limits.max_force << "</max_force>\n";
        file << "    <max_force_gradient>" << calibration_tables_.safety_limits.max_force_gradient << "</max_force_gradient>\n";
        file << "    <max_initial_force>" << calibration_tables_.safety_limits.max_initial_force << "</max_initial_force>\n";
        file << "    <min_ramp_time>" << calibration_tables_.safety_limits.min_ramp_time << "</min_ramp_time>\n";
        file << "  </SafetyLimits>\n\n";

        if (!calibration_tables_.altitude_temp_factors.empty()) {
            file << "  <AltTempFactors>\n";
            for (const auto& [alt, temp_map] : calibration_tables_.altitude_temp_factors) {
                for (const auto& [temp, factor] : temp_map) {
                    file << "    <AltTempFactor altitude=\"" << alt
                         << "\" temperature=\"" << temp << "\">\n";
                    file << "      <factor>" << factor << "</factor>\n";
                    file << "    </AltTempFactor>\n";
                }
            }
            file << "  </AltTempFactors>\n\n";
        }

        if (!calibration_tables_.weight_cg_factors.empty()) {
            file << "  <WeightCGFactors>\n";
            for (const auto& [weight, cg_map] : calibration_tables_.weight_cg_factors) {
                for (const auto& [cg, factor] : cg_map) {
                    file << "    <WeightCGFactor weight=\"" << weight
                         << "\" cg_position=\"" << cg << "\">\n";
                    file << "      <factor>" << factor << "</factor>\n";
                    file << "    </WeightCGFactor>\n";
                }
            }
            file << "  </WeightCGFactors>\n\n";
        }

        file << "</StickPusherCalibration>\n";
    } else {
        std::cerr << "Unknown output format: " << format << std::endl;
        return StatusCode::INVALID_PARAMETER;
    }

    return StatusCode::OK;
}

void StickPusherForceCalibration::initializeDefaultTables() {
    // Configuration-specific base forces
    ForceCalibrationPoint clean_config;
    clean_config.base_force = 0.5; clean_config.force_gradient = 0.1;
    clean_config.initial_force_ratio = 0.3; clean_config.ramp_time_sec = 1.5;
    clean_config.max_force_limit = 1.0;

    calibration_tables_.config_forces[{0.0, false}] = clean_config;

    ForceCalibrationPoint approach15;
    approach15.base_force = 0.55; approach15.force_gradient = 0.12;
    approach15.initial_force_ratio = 0.35; approach15.ramp_time_sec = 1.3;
    approach15.modulation_amplitude = 0.0; approach15.modulation_frequency = 0.0;
    approach15.max_force_limit = 1.0;
    calibration_tables_.config_forces[{15.0, false}] = approach15;

    ForceCalibrationPoint approach15_gear;
    approach15_gear.base_force = 0.58; approach15_gear.force_gradient = 0.13;
    approach15_gear.initial_force_ratio = 0.35; approach15_gear.ramp_time_sec = 1.3;
    approach15_gear.modulation_amplitude = 0.0; approach15_gear.modulation_frequency = 0.0;
    approach15_gear.max_force_limit = 1.0;
    calibration_tables_.config_forces[{15.0, true}] = approach15_gear;

    ForceCalibrationPoint landing25;
    landing25.base_force = 0.62; landing25.force_gradient = 0.15;
    landing25.initial_force_ratio = 0.4; landing25.ramp_time_sec = 1.2;
    landing25.modulation_amplitude = 0.08; landing25.modulation_frequency = 10.0;
    landing25.max_force_limit = 1.0;
    calibration_tables_.config_forces[{25.0, true}] = landing25;

    ForceCalibrationPoint landing30;
    landing30.base_force = 0.65; landing30.force_gradient = 0.15;
    landing30.initial_force_ratio = 0.4; landing30.ramp_time_sec = 1.1;
    landing30.modulation_amplitude = 0.1; landing30.modulation_frequency = 10.0;
    landing30.max_force_limit = 1.0;
    calibration_tables_.config_forces[{30.0, true}] = landing30;

    ForceCalibrationPoint landing40;
    landing40.base_force = 0.7; landing40.force_gradient = 0.18;
    landing40.initial_force_ratio = 0.45; landing40.ramp_time_sec = 1.0;
    landing40.modulation_amplitude = 0.12; landing40.modulation_frequency = 12.0;
    landing40.max_force_limit = 1.0;
    calibration_tables_.config_forces[{40.0, true}] = landing40;

    // Phase-specific schedules (already initialized in load function)
    if (calibration_tables_.phase_schedules.empty()) {
        ForceCalibrationPoint takeoff_point, climb_point, cruise_point, descent_point;
        ForceCalibrationPoint approach_point, landing_point, go_around_point;

        takeoff_point.base_force = 0.7; takeoff_point.force_gradient = 0.1;
        takeoff_point.initial_force_ratio = 0.25; takeoff_point.ramp_time_sec = 2.0;
        takeoff_point.modulation_amplitude = 0.0; takeoff_point.modulation_frequency = 0.0;
        takeoff_point.max_force_limit = 0.8;

        climb_point.base_force = 0.9; climb_point.force_gradient = 0.12;
        climb_point.initial_force_ratio = 0.3; climb_point.ramp_time_sec = 1.5;
        climb_point.max_force_limit = 1.0;

        cruise_point.base_force = 1.0; cruise_point.force_gradient = 0.1;
        cruise_point.initial_force_ratio = 0.3; cruise_point.ramp_time_sec = 1.5;
        cruise_point.max_force_limit = 1.0;

        descent_point = cruise_point;

        approach_point.base_force = 1.35; approach_point.force_gradient = 0.15;
        approach_point.initial_force_ratio = 0.35; approach_point.ramp_time_sec = 1.2;
        approach_point.modulation_amplitude = 0.05; approach_point.modulation_frequency = 8.0;
        approach_point.max_force_limit = 1.0;

        landing_point.base_force = 1.45; landing_point.force_gradient = 0.15;
        landing_point.initial_force_ratio = 0.4; landing_point.ramp_time_sec = 1.0;
        landing_point.modulation_amplitude = 0.08; landing_point.modulation_frequency = 10.0;
        landing_point.max_force_limit = 1.0;

        go_around_point.base_force = 0.85; go_around_point.force_gradient = 0.12;
        go_around_point.initial_force_ratio = 0.3; go_around_point.ramp_time_sec = 1.3;
        go_around_point.max_force_limit = 0.9;

        calibration_tables_.phase_schedules[ForceSchedulePhase::TAKEOFF] = takeoff_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CLIMB] = climb_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::CRUISE] = cruise_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::DESCENT] = descent_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::APPROACH] = approach_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::LANDING] = landing_point;
        calibration_tables_.phase_schedules[ForceSchedulePhase::GO_AROUND] = go_around_point;
    }

    // Asymmetric condition factors
    calibration_tables_.asymmetric_factors = {
        1.3,    // engine_failure_mult - 30% increase
        0.015,  // crosswind_gradient - 1.5% per knot
        0.01    // bank_angle_gradient - 1% per degree
    };

    // Ice contamination factors
    calibration_tables_.ice_factors = {
        0.5,    // force_increase_gradient - 50% increase at full ice
        0.1,    // initial_force_increase - 10% base increase
        0.15,   // modulation_amp_increase - Buffet increase
        0.3     // ramp_time_reduction - 30% faster with ice
    };

    // Safety limits
    calibration_tables_.safety_limits = {
        0.2,    // min_force - 20% minimum
        1.0,    // max_force - 100% maximum
        0.3,    // max_force_gradient - 30% per degree AoA
        0.8,    // max_initial_force - 80% initial
        0.5     // min_ramp_time - 0.5 seconds minimum
    };
}

double StickPusherForceCalibration::interpolateTableValue(
    const std::map<double, std::map<double, double>>& table,
    double x, double y) const {

    // Simple bilinear interpolation
    // Find surrounding points
    auto x_lower = table.lower_bound(x);
    auto x_upper = x_lower;

    if (x_lower == table.begin()) {
        x_upper = std::next(x_lower);
    } else if (x_lower == table.end()) {
        x_lower = std::prev(x_lower);
        x_upper = x_lower;
    } else {
        x_upper = x_lower;
        x_lower = std::prev(x_lower);
    }

    // Interpolate in x direction for both bounds
    auto interpolate_y = [](const std::map<double, double>& y_map, double y_val) -> double {
        auto y_lower = y_map.lower_bound(y_val);
        if (y_lower == y_map.begin()) {
            return y_lower->second;
        } else if (y_lower == y_map.end()) {
            return std::prev(y_lower)->second;
        }

        auto y_upper = y_lower;
        y_lower = std::prev(y_lower);

        double y_ratio = (y_val - y_lower->first) / (y_upper->first - y_lower->first);
        return y_lower->second + y_ratio * (y_upper->second - y_lower->second);
    };

    double val_lower = interpolate_y(x_lower->second, y);
    double val_upper = interpolate_y(x_upper->second, y);

    if (x_lower == x_upper) {
        return val_lower;
    }

    double x_ratio = (x - x_lower->first) / (x_upper->first - x_lower->first);
    return val_lower + x_ratio * (val_upper - val_lower);
}

ForceCalibrationPoint StickPusherForceCalibration::applyAdjustments(
    const ForceCalibrationPoint& base,
    double altitude_factor,
    double weight_cg_factor,
    double asymmetric_factor,
    double aoa_margin_factor) const {

    ForceCalibrationPoint adjusted = base;

    // Apply all adjustment factors
    double total_factor = altitude_factor * weight_cg_factor *
                         asymmetric_factor * aoa_margin_factor;

    adjusted.base_force *= total_factor;
    adjusted.force_gradient *= std::sqrt(total_factor); // Less aggressive scaling for gradient

    // Adjust timing based on urgency
    if (total_factor > 1.2) {
        // More urgent conditions - faster response
        adjusted.ramp_time_sec /= std::sqrt(total_factor);
        adjusted.initial_force_ratio = std::min(adjusted.initial_force_ratio * 1.2, 0.8);
    }

    return adjusted;
}

double StickPusherForceCalibration::calculateAoAMarginFactor(
    double aoa_margin_deg, double protection_margin_deg) const {

    if (aoa_margin_deg >= protection_margin_deg) {
        return 1.0;
    }

    // Normalized margin (0 = at stall, 1 = at protection margin)
    double normalized = std::max(0.0, aoa_margin_deg) / protection_margin_deg;

    // Exponential increase as approaching stall
    return 1.0 + 2.0 * std::pow(1.0 - normalized, 2.0);
}

ForceSchedulePhase StickPusherForceCalibration::determineFlightPhase(
    const FlightConditionParameters& conditions,
    double flap_position_deg,
    bool gear_extended) const {

    AP_REQUIREMENT_TRACE("DR-SP-01", "Stall warning thresholds configurable based on aircraft configuration");
    AP_REQUIREMENT_TRACE("FR-SP-01", "Monitor angle of attack to identify approach to stall");
    AP_REQUIREMENT_TRACE("FR-SP-02", "Monitor airspeed trends to identify approach to stall");

    // Phase detection thresholds
    constexpr double TAKEOFF_FLAP_MIN_DEG = 5.0;
    constexpr double TAKEOFF_FLAP_MAX_DEG = 15.0;
    constexpr double APPROACH_FLAP_MIN_DEG = 15.0;
    constexpr double LANDING_FLAP_MIN_DEG = 25.0;
    constexpr double CLIMB_VERTICAL_SPEED_THRESHOLD_FPM = 500.0;
    constexpr double DESCENT_VERTICAL_SPEED_THRESHOLD_FPM = -300.0;
    constexpr double LANDING_VERTICAL_SPEED_THRESHOLD_FPM = -200.0;
    constexpr double GO_AROUND_THRUST_THRESHOLD_PCT = 85.0;
    constexpr double GO_AROUND_PITCH_THRESHOLD_DEG = 10.0;
    constexpr double INITIAL_CLIMB_ALT_FT = 1500.0;
    constexpr double APPROACH_ALT_MAX_FT = 3000.0;
    constexpr double LANDING_ALT_AGL_FT = 500.0;
    constexpr double FINAL_APPROACH_ALT_AGL_FT = 200.0;
    constexpr double CRUISE_ALT_MIN_FT = 5000.0;
    constexpr double VREF_SPEED_MARGIN_FACTOR = 1.3;

    // Ground operations detection
    if (conditions.on_ground) {
        if (conditions.airspeed_kts < 50.0) {
            return ForceSchedulePhase::TAKEOFF;
        }
        if (conditions.vertical_speed_fpm < 50.0 && flap_position_deg > LANDING_FLAP_MIN_DEG) {
            return ForceSchedulePhase::LANDING;
        }
        return ForceSchedulePhase::TAKEOFF;
    }

    // Go around detection: high thrust, positive climb rate, gear/flaps in landing config
    // This takes priority as it represents an immediate transition from approach/landing
    bool high_thrust = conditions.thrust_setting_pct > GO_AROUND_THRUST_THRESHOLD_PCT;
    bool climbing_from_approach = conditions.vertical_speed_fpm > CLIMB_VERTICAL_SPEED_THRESHOLD_FPM;
    bool positive_pitch = conditions.pitch_angle_deg > GO_AROUND_PITCH_THRESHOLD_DEG;
    bool in_landing_config = gear_extended && flap_position_deg > APPROACH_FLAP_MIN_DEG;
    bool low_altitude = conditions.altitude_ft < APPROACH_ALT_MAX_FT;

    if (high_thrust && climbing_from_approach && in_landing_config && low_altitude) {
        return ForceSchedulePhase::GO_AROUND;
    }
    if (high_thrust && positive_pitch && in_landing_config &&
        conditions.altitude_ft < INITIAL_CLIMB_ALT_FT) {
        return ForceSchedulePhase::GO_AROUND;
    }

    // Takeoff phase detection
    // Uses weight, altitude, flap configuration, and climb rate
    double effective_altitude = conditions.radar_altitude_ft > 0 ?
                                conditions.radar_altitude_ft : conditions.altitude_ft;
    bool takeoff_weight = conditions.weight_lbs > aircraft_config_.mtow_lbs * 0.85;
    bool takeoff_flaps = flap_position_deg >= TAKEOFF_FLAP_MIN_DEG &&
                         flap_position_deg <= TAKEOFF_FLAP_MAX_DEG;
    bool initial_climb_alt = effective_altitude < INITIAL_CLIMB_ALT_FT;
    bool positive_climb = conditions.vertical_speed_fpm > 300.0;

    if (takeoff_weight && takeoff_flaps && initial_climb_alt && positive_climb && !gear_extended) {
        return ForceSchedulePhase::TAKEOFF;
    }
    if (effective_altitude < 500.0 && positive_climb &&
        conditions.vertical_speed_fpm > CLIMB_VERTICAL_SPEED_THRESHOLD_FPM) {
        return ForceSchedulePhase::TAKEOFF;
    }

    // Landing phase detection
    // Considers altitude AGL, gear/flaps configuration, descent rate, and approach speed profile
    bool landing_flaps = flap_position_deg >= LANDING_FLAP_MIN_DEG;
    bool descending = conditions.vertical_speed_fpm < LANDING_VERTICAL_SPEED_THRESHOLD_FPM;
    bool very_low_altitude = effective_altitude < LANDING_ALT_AGL_FT;
    bool final_approach_altitude = effective_altitude < FINAL_APPROACH_ALT_AGL_FT;

    // Approach speed profile check: airspeed should be near Vref
    bool on_approach_speed = false;
    if (conditions.vref_kts > 0) {
        double vref_upper = conditions.vref_kts * VREF_SPEED_MARGIN_FACTOR;
        double vref_lower = conditions.vref_kts * 0.95;
        on_approach_speed = conditions.airspeed_kts >= vref_lower &&
                           conditions.airspeed_kts <= vref_upper;
    } else if (conditions.stall_speed_kts > 0) {
        double estimated_vref = conditions.stall_speed_kts * VREF_SPEED_MARGIN_FACTOR;
        double approach_upper = estimated_vref * 1.15;
        double approach_lower = estimated_vref * 0.95;
        on_approach_speed = conditions.airspeed_kts >= approach_lower &&
                           conditions.airspeed_kts <= approach_upper;
    }

    // Landing phase: full landing configuration at low altitude
    if (gear_extended && landing_flaps && final_approach_altitude) {
        return ForceSchedulePhase::LANDING;
    }
    if (gear_extended && landing_flaps && very_low_altitude && descending) {
        return ForceSchedulePhase::LANDING;
    }
    if (gear_extended && landing_flaps && very_low_altitude && on_approach_speed) {
        return ForceSchedulePhase::LANDING;
    }

    // Approach phase detection
    // Gear down with approach/landing flaps at moderate altitude
    bool approach_flaps = flap_position_deg >= APPROACH_FLAP_MIN_DEG;
    bool approach_altitude = conditions.altitude_ft < APPROACH_ALT_MAX_FT;
    bool moderate_descent = conditions.vertical_speed_fpm < -100.0 &&
                            conditions.vertical_speed_fpm > -1500.0;

    if (gear_extended && approach_flaps && approach_altitude) {
        return ForceSchedulePhase::APPROACH;
    }
    if (gear_extended && approach_flaps && moderate_descent && on_approach_speed) {
        return ForceSchedulePhase::APPROACH;
    }
    // Approach without gear but with significant flaps and descent profile
    if (!gear_extended && approach_flaps && approach_altitude && moderate_descent) {
        return ForceSchedulePhase::APPROACH;
    }

    // Climb phase detection
    bool sustained_climb = conditions.vertical_speed_fpm > CLIMB_VERTICAL_SPEED_THRESHOLD_FPM;
    bool clean_config = flap_position_deg < TAKEOFF_FLAP_MIN_DEG && !gear_extended;

    if (sustained_climb && clean_config && conditions.altitude_ft < CRUISE_ALT_MIN_FT) {
        return ForceSchedulePhase::CLIMB;
    }
    if (sustained_climb && conditions.altitude_ft > INITIAL_CLIMB_ALT_FT) {
        return ForceSchedulePhase::CLIMB;
    }

    // Descent phase detection
    bool sustained_descent = conditions.vertical_speed_fpm < DESCENT_VERTICAL_SPEED_THRESHOLD_FPM;
    bool above_approach = conditions.altitude_ft > APPROACH_ALT_MAX_FT;

    if (sustained_descent && clean_config && above_approach) {
        return ForceSchedulePhase::DESCENT;
    }
    if (sustained_descent && conditions.altitude_ft > APPROACH_ALT_MAX_FT) {
        return ForceSchedulePhase::DESCENT;
    }

    // Cruise phase detection
    // Level flight at altitude with clean configuration
    bool level_flight = std::abs(conditions.vertical_speed_fpm) < 200.0;
    bool at_cruise_altitude = conditions.altitude_ft >= CRUISE_ALT_MIN_FT;

    if (at_cruise_altitude && clean_config && level_flight) {
        return ForceSchedulePhase::CRUISE;
    }
    if (at_cruise_altitude && level_flight) {
        return ForceSchedulePhase::CRUISE;
    }

    // Transitional states default to the most conservative applicable phase
    if (conditions.altitude_ft < APPROACH_ALT_MAX_FT && gear_extended) {
        return ForceSchedulePhase::APPROACH;
    }
    if (conditions.altitude_ft < INITIAL_CLIMB_ALT_FT && positive_climb) {
        return ForceSchedulePhase::CLIMB;
    }
    if (sustained_descent) {
        return ForceSchedulePhase::DESCENT;
    }

    return ForceSchedulePhase::CRUISE;
}

ForceSchedulePhase StickPusherForceCalibration::detectFlightPhase(
    const FlightConditionParameters& conditions,
    double flap_position_deg,
    bool gear_extended) const {
    return determineFlightPhase(conditions, flap_position_deg, gear_extended);
}

std::unique_ptr<StickPusherForceCalibration> createForceCalibration(
    const AircraftConfiguration& config) {
    return std::make_unique<StickPusherForceCalibration>(config);
}

} // namespace ap
